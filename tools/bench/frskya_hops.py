#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5"]
# ///
"""FrSky ACCESS replies per hop, from the 4-in-1 bench firmware (branch
mpm-bench, "astat"): the protocol started with a bound receiver, the counts
cleared once it runs, read after --time seconds. Each run restarts the
protocol (new calibration, new hop order start).

  frskya_hops.py [-p PORT] [--runs 5] [--settle 0.5] [--time 3] [--rx-num 0]

One line per run: replies decoded of frames sent; then the hops below 80 %
as channel(decoded/frames,b<frames with any byte>). Few bytes on whole
blocks of channels is the receiver swamping the CC2500 path (too close),
bytes without decoded replies are CRC or length failures.
"""

from __future__ import annotations

import argparse
import time

from mpm_bench import Bench, find_port


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port")
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--settle", type=float, default=0.5, help="seconds from the start to clearing the counts")
    ap.add_argument("--time", type=float, default=3, help="seconds counted")
    ap.add_argument("--rx-num", type=int, default=0)
    args = ap.parse_args()
    with Bench(find_port(args.port or "mpm")) as b:
        for i in range(args.runs):
            b.cmd(f"proto 112 0 {args.rx_num} 0")
            time.sleep(args.settle)
            b.cmd("astat 0")
            time.sleep(args.time)
            while not b.events.empty():
                b.events.get_nowait()
            ok = b.cmd("astat")  # "astat skip=... fscal3=..."
            rows = []
            while not b.events.empty():
                ev = b.events.get_nowait()
                if ev.startswith("@astat "):
                    # index channel fscal1 frames decoded with_bytes
                    p = ev.split()[1:]
                    rows.append((int(p[1]), p[2], int(p[3]), int(p[4]), int(p[5])))
            tot = sum(r[2] for r in rows)
            got = sum(r[3] for r in rows)
            print(f"run {i} {ok.split(' ', 1)[1] if ' ' in ok else ''} decoded {got}/{tot} "
                  f"({100.0 * got / max(tot, 1):.0f}%)")
            bad = sorted(r for r in rows if r[3] < r[2] * 0.8)
            if bad:
                print("  below 80%:", " ".join(f"{r[0]}({r[3]}/{r[2]},b{r[4]})" for r in bad))


if __name__ == "__main__":
    main()
