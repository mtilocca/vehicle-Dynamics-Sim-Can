# Related-work comparison: simulators and HIL tools

Legend: every cell is either sourced with a cite key from `refs.bib`, or reads **NS** = "not stated in sources I opened". NS does NOT mean "no". Sources are the pages/abstracts I actually read on 2026-11-10 (vendor product pages, abstracts, GitHub API/README). For papers I read the abstract only, not the body, unless noted. No prices or licence terms were found on any vendor page I opened; I did not quote any from memory.

Criteria: OS = open source; RT/HIL = real-time / hardware-in-the-loop capability; CAN; HD = heavy-duty / mining support; LC-HW = runs on low-cost hardware; Sensors = sensor models; Cost = cost model or price information.

| Tool | OS | RT / HIL | CAN | HD / mining | LC-HW | Sensors | Cost |
|---|---|---|---|---|---|---|---|
| CarSim | NS (page shows licence tooling: licence server, host-ID pages) [carsim2026] | HIL on "major RT platforms"; RT vehicle model for driving simulators [carsim2026] | NS | Page scopes it to passenger vehicles and light-duty trucks; mining NS [carsim2026] | NS | "Vehicle sensors and interactive traffic" for V2V/ADAS [carsim2026] | No price on page [carsim2026] |
| TruckSim | NS | Same HIL / RT-platform statement [trucksim2026] | NS | "Multi-axle commercial and military vehicles"; mining NS [trucksim2026] | NS | Vehicle sensors and traffic for V2V/ADAS [trucksim2026] | No price on page [trucksim2026] |
| CarMaker | NS | Separate "HIL" real-time variant; "Office Extended" variant is soft real-time; PC/cloud runs not tied to RT hardware [carmaker2026] | "Extended" variant: CAN, CAN-FD, Ethernet via USB interfaces (PEAK, Vector) [carmaker2026] | Page mentions commercial-vehicle dynamics incl. trucks with several trailers; menu lists an off-highway segment; mining NS [carmaker2026] | NS | NS on the parts I read | No price on page [carmaker2026] |
| dSPACE ASM | "Open Simulink models" for inspection/customisation; open-source licence NS [dspaceasm2026] | "Real-time or faster"; HIL, MIL, SIL and cloud [dspaceasm2026] | NS on this page | Page lists off-highway, agriculture, rail etc. and an offering of "realistic truck simulations for your mining application" [dspaceasm2026] | NS | Customer quotes mention generating sensor data for ADAS/AD validation [dspaceasm2026] | No price on page [dspaceasm2026] |
| BeamNG.tech | Simulator: no (licence by enquiry B2B / application for non-commercial); BeamNGpy API is open source, MIT per GitHub API [beamngtech2026] | Faster-than-real-time MIL; HIL NS [beamngtech2026] | NS | NS | NS | Sensors for data acquisition via API [beamngtech2026] | No price on page [beamngtech2026] |
| CARLA | Yes, MIT (GitHub API) [carlarepo2026]; open assets "can be used freely" [carlarepo2026] | NS (abstract: simulator for developing, training and validating driving systems) [dosovitskiy2017carla] | NS | NS | NS | Configurable sensor suites [dosovitskiy2017carla]; LIDAR, cameras, GPS listed on carla.org [carlarepo2026] | Free, open assets [carlarepo2026] |
| SVL / LGSVL | Source on GitHub, licence reported as NOASSERTION by GitHub API; development suspended from 2022-01-01 [lgsvlrepo2026] | NS | NS | NS | NS | Customisable sensors [rong2020lgsvl] | Abstract motivates by real cars/sensors being unaffordable [rong2020lgsvl] |
| AirSim | NS (metadata and arXiv abstract only) | Physics engine "can operate at a high frequency for real-time HITL", MavLink [shah2018airsim, abstract on arXiv 1705.05065] | NS | NS (abstract demonstrates a quadrotor) | NS | NS | NS |
| CommonRoad vehicle models | BSD licence, PyPI [crvehiclemodels2026] | NS | NS | NS | NS | NS | NS |
| F1TENTH (gym + platform) | Gym: MIT [f1tenthgym2026] | NS | NS | No (1/10 scale) [okelly2020f1tenth] | "Low-cost 1/10th-scale hardware" [okelly2020f1tenth] | NS | NS |
| Duckietown | Open materials (title/abstract) [paull2017duckietown] | NS | NS | No (toy-scale) [paull2017duckietown] | Raspberry Pi 2 on board, "low cost" [paull2017duckietown] | Single monocular camera [paull2017duckietown] | Positioned as saving educators money and time [paull2017duckietown] |
| Autoware (software stack) | Apache-2.0 [autowarerepo2026] | Embedded profile evaluated on NVIDIA DRIVE PX2 [kato2018autoware] | NS | NS | ARM-based embedded cores, but a high-end automotive board [kato2018autoware] | Not a simulator | NS |
| CAT Vehicle Testbed | NS | "Straightforward transition to hardware in the loop" [bhadani2018cat] | NS (CAN decoding is the subject of a related paper [elmadani2021can2ros]) | NS | NS | NS | NS |
| Raspberry Pi + Arduino platform | NS | Arduino runs the control law at "hard real-time intervals" [krauss2016raspberry] | NS | No (track-driven robot chassis) [krauss2016raspberry] | Yes, whole system "roughly $215" per abstract [krauss2016raspberry] | NS | Cost stated in abstract [krauss2016raspberry] |
| Signal-HIL model for EVs (dSPACE DS1103) | NS | EV and drive model in real time on DS1103 [voduy2016signal] | NS | NS | No (dSPACE card) [voduy2016signal] | NS | NS |
| Low-cost HIL, Arduino Mega + PC, HEV speed MPC | NS | HIL "real-time environment" via Arduino Mega 2560 + PC [essa2023lowcost] | NS | NS | Yes, "low-cost approach" [essa2023lowcost] | NS | NS |
| Chrono real-time deformable terrain | NS | Real-time or faster capable soil model, aimed at HIL/HITL uses [serban2023realtime] | NS | Off-road / terramechanics; mining NS [serban2023realtime] | NS | NS | NS |
| Lindgren et al. haul-truck drive-cycle simulation | NS | No (offline) | NS | Yes: battery-electric large haul trucks, Aitik mine cycles; model verified vs diesel-electric measurements [lindgren2022drive] | NS | NS | Economic comparison with diesel-electric [lindgren2022drive] |

## What the table supports (and does not)

- Commercial vehicle-dynamics suites (CarSim/TruckSim, CarMaker, dSPACE ASM) have documented HIL/RT paths and some heavy-vehicle or mining content, but on the pages I opened none states a price, and none states running on a microcontroller-class target [carsim2026, trucksim2026, carmaker2026, dspaceasm2026].
- Open tools I found (CARLA, F1TENTH gym, SVL, CommonRoad models) are either perception/planning oriented, scale-model, or vehicle-model libraries; in the pages I read none addresses a hard-timed plant loop on an MCU with real CAN for a mining-class electric truck.
- Low-cost HIL papers exist (RPi/Arduino, Arduino+PC) but target education, power systems, small robots or HEV speed control, not a heavy-duty EV plant [krauss2016raspberry, fan2024lowcost, essa2023lowcost].
- Closest conceptual competitors: SIL-to-HIL testbeds (CAT Vehicle) and RT HIL on commodity hardware (AirSim abstract). Neither abstract mentions mining/heavy-duty or a microcontroller target.

## Row for this project (self-description, README.md, not a literature claim)

3-DOF vehicle + Dugoff tyre + battery + five sensors; same C++ plant as Linux SIL and as a 10 ms Zephyr loop on STM32H753ZI; FDCAN1 CAN (loopback or real transceiver); licence: a LICENSE file exists in the repo (untracked), not read for this table. Verified analytically, not validated against measured data (README "Verification status").
