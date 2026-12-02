#!/usr/bin/env python3
"""Extract the state-log CSV from a terminal capture of `replay dump`.

Reads text (file or stdin), keeps the lines between '#REPLAY_BEGIN' and
'#REPLAY_END', strips shell echo / ANSI escapes, and writes plain CSV.

  picocom -b 115200 --logfile cap.txt /dev/ttyACM0     # then: replay dump
  extract_board_log.py cap.txt board_states.csv
"""
import re
import sys

ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src = sys.stdin if sys.argv[1] == "-" else open(sys.argv[1], errors="replace")
    keep, on, expected = [], False, None
    for ln in src:
        ln = ANSI.sub("", ln).replace("\r", "").strip()
        if "#REPLAY_BEGIN" in ln:
            on, keep = True, []
            m = re.search(r"rows=(\d+)", ln)
            expected = int(m.group(1)) if m else None
            continue
        if "#REPLAY_END" in ln:
            on = False
            continue
        if on and ln and (ln.startswith("step,") or re.match(r"^\d+,", ln)):
            keep.append(ln)
    if len(keep) < 2:
        sys.exit("no replay dump found")
    nrows = len(keep) - 1
    if expected is not None and nrows != expected:
        sys.exit(f"row count mismatch: header says {expected}, found {nrows} (capture truncated or corrupted)")
    ncol = keep[0].count(",")
    bad = [i for i, l in enumerate(keep) if l.count(",") != ncol]
    if bad:
        sys.exit(f"{len(bad)} malformed lines (first at index {bad[0]}); UART corruption?")
    with open(sys.argv[2], "w") as f:
        f.write("\n".join(keep) + "\n")
    print(f"wrote {sys.argv[2]}: {nrows} rows")


if __name__ == "__main__":
    main()
