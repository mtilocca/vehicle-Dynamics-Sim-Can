# CAN rig: NUCLEO-H753ZI + SN65HVD230 + second node (500 kbps)

Status: documentation of the intended rig. Nothing in this file has been
exercised on hardware by the author of the document; items that must be
confirmed are marked **TO CHECK**.

## 1. What is wired

```
 NUCLEO-H753ZI (FDCAN1)                SN65HVD230 module               bus
 ----------------------                ----------------                ---
 PD1  FDCAN1_TX  CN11 pin 55  ------>  D  (CTX / TXD)
 PD0  FDCAN1_RX  CN11 pin 57  <------  R  (CRX / RXD)
 3V3                          ------>  VCC (3.3 V part, do not use 5 V)
 GND                          ------>  GND
                                       Rs  --------> GND   (high-speed mode)
                                       CANH --------------------------- CANH
                                       CANL --------------------------- CANL
```

* TX/RX pins come from `zephyr/app.overlay` (`fdcan1_tx_pd1`, `fdcan1_rx_pd0`).
  CN9 (ZIO) exposes the same PD0/PD1 signals; CLAUDE.md names CN11 pins 55/57.
* The SN65HVD230 is a 3.3 V transceiver, so no level shifting is needed.
* **Rs to GND** selects high-speed mode (slew-rate unlimited). Left floating or
  pulled up the part is in standby/slope-control and the rig will not work at
  500 kbps reliably. Many breakout boards expose Rs as a pad or a jumper, check
  yours.
* Which Nucleo pins carry 3V3 and GND: take them from the board user manual
  (UM2407) for your board revision; they are not listed here to avoid guessing.

## 2. Termination

A CAN bus needs exactly two 120 ohm terminations, one at each physical end.

* Node 1 end: the SN65HVD230 module. Many modules carry a 120 ohm resistor
  that is either always fitted or selectable by a jumper/solder pad. **TO CHECK**
  on your module.
* Node 2 end: the second node's transceiver or the end of the cable, same check.
* Verification with all power off: measure CANH to CANL. Two terminations in
  parallel read about **60 ohm**; about 120 ohm means one is missing; open
  circuit means none.
* With a short stub-free two-node bus at 500 kbps, no other resistor is needed.
* Connect the grounds of both nodes (common reference), even though the bus is
  differential.

## 3. Firmware configuration

The shipped `zephyr/prj.conf` has `CONFIG_HDV_CAN_LOOPBACK=y`
(internal loopback, no transceiver involved). For the rig set

```
CONFIG_HDV_CAN_LOOPBACK=n
```

in `zephyr/prj.conf` (not changed by this document's author) and rebuild /
OTA-flash. The bit rate is fixed at 500 kbps in `zephyr/app.overlay`
(`bitrate = <500000>`). The firmware never sets the FD mode or the FDF/BRS frame flags (grep of `zephyr/src`), so it speaks classic CAN.

Behaviour to expect without loopback:

* `can_tx.cpp` sends with `K_NO_WAIT`, so a bus with no other node (no ACK)
  does not block the plant thread; frames are dropped and TX error counters
  rise. The state callback in `can_rx.cpp` logs error-warning, error-passive
  and bus-off with a wiring hint.
* The firmware accepts only the 29-bit ID `0x18EFF021` (ACTUATOR_CMD_1).

## 4. Anti-replay sequence number (important for the controller)

`zephyr/src/can/can_rx.cpp` reads a 16-bit sequence number from bytes 6-7 of
ACTUATOR_CMD_1 and **drops any frame whose seq is not greater than the last
accepted one** (counted as a timeout). This field is not described in
`config/can_map.csv`.

From reading the Go controller (`closed_loop_ctrl_sensor_fusion`, `utils/`),
it does not write bytes 6-7 (no counter/sequence handling found), which would
mean every frame after the first is dropped by the board. This is a
code-reading conclusion, not a hardware observation. It must be fixed (on the
controller side, or by making the check optional in firmware) before a
closed-loop run over real CAN can work. `scripts/can_bringup.sh` sets the
sequence number when it builds its test frame.

## 5. Bring-up procedure (Linux host)

```bash
bash scripts/can_bringup.sh            # prints what is missing and the sudo commands
# run the printed sudo commands, then:
bash scripts/can_bringup.sh -t 5 --send   # candump 5 s, then send one ACTUATOR_CMD_1
```

The script runs no privileged command. The sudo commands it prints are

```
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 restart-ms 100
sudo ip link set can0 up
```

Checks on the board side (UART shell, `picocom -b 115200 /dev/ttyACM0`):
`can stats` (RX counter increases when the host sends), `can rx_frame`.

## 6. Second node: Arduino VENTUNO Q   **TO CHECK, UNCONFIRMED**

It is **not known** how the VENTUNO Q exposes its CAN port, and this document
does not assume. The two possibilities need different software:

| Case | What it means | Controller consequence |
|------|---------------|------------------------|
| A. Linux SocketCAN (`can0` on the Linux side) | Go controller runs unchanged with `-iface can0` | none |
| B. CAN on the on-board STM32H5 (microcontroller side) | Not visible to Linux; the Go controller cannot open it | needs firmware on the MCU side (e.g. a bridge) or a USB-CAN adapter on the Linux side |

How to check, in order:

1. Board documentation / pinout from the vendor: look for a CAN header and
   which processor it is wired to; confirm the **classic CAN** and **500 kbps**
   capability (and whether it is CAN FD only).
2. On the board's Linux: `ip -br link show type can` and `ls /sys/class/net`.
   A `can0` entry means case A. `dmesg | grep -i -E "can|mcp|flexcan|fdcan"`
   shows loaded CAN drivers.
3. If nothing appears: check the device tree / overlays for an enabled CAN
   controller, and whether the transceiver is on the carrier or must be added
   externally (it has to be 3.3 V logic compatible, or use the board's own).
4. If the board has no transceiver, a second SN65HVD230 (or equivalent) is
   needed and the wiring of section 1 applies to it as well.

Until these are answered, the only CAN peer validated in this repository is the
Linux host with a vcan/real SocketCAN interface (and the Nucleo's own loopback).
