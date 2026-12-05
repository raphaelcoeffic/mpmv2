#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5"]
# ///
"""S.Port from the radio to a FrSky receiver, paced as EdgeTX sends it: at
most one packet per 7 ms MULTI frame, numbered so that a sniff of the
downlink shows lost and broken packets (physical ID 0, prim 0x31, data ID
0x5100, value n | 0x7E00 on odd n: every other packet needs byte stuffing).

  sport_paced.py bench [-p PORT] [--time 1.5] [--flow none|low|sent]
      the 4-in-1 bench firmware (branch mpm-bench, a FrSky X / ACCESS
      protocol running): one "sport" command per frame
  sport_paced.py radio -p PORT [--proto 112] [--time 30] [--flow none|sent] [--wait 3]
      any module with the MULTI firmware (4-in-1, MPM v2) over the serial
      link, radio_sim.py's frames: the packet in the frame's S.Port bytes

--flow: none pushes regardless of the module's state; low holds the packet
while the bench's own buffer low flag is set (optimistic: the module can
clear it without telling the radio); sent holds it while the flag of the
last status frame is set, as EdgeTX does (pulses/multi.cpp). The module
drops a packet that does not fit its buffer, whole.

The downlink is checked by sniffing the receiver's side; for FrSky ACCESS:
doc/access/tools/bench/sport_flow.sh (bench accessrx on another board).
"""

from __future__ import annotations

import argparse
import sys
import time

from mpm_bench import Bench, find_port


def packet(n: int) -> bytes:
    v = (n & 0xFF) | ((0x7E << 8) if n & 1 else 0)
    return bytes([0, 0x31, 0, 0x51]) + v.to_bytes(4, "little")


def kv(resp: str) -> dict[str, str]:
    # "sport used=12 low=0 sent=0"
    return dict(x.split("=", 1) for x in resp.split() if "=" in x)


def run_bench(args):
    n = held = frames = used_max = 0
    low = False
    key = {"low": "low", "sent": "sent"}.get(args.flow)
    with Bench(find_port(args.port or "mpm")) as b:
        t_next = t0 = time.monotonic()
        while time.monotonic() - t0 < args.time:
            frames += 1
            if key and low:
                st = kv(b.cmd("sport"))
                held += 1
            else:
                st = kv(b.cmd("sport " + packet(n).hex()))
                n += 1
            if key and key not in st:
                sys.exit(f"the bench firmware does not report {key}=: update mpm-bench")
            low = key is not None and st.get(key) == "1"
            used_max = max(used_max, int(st.get("used", 0)))
            t_next += 0.007
            while time.monotonic() < t_next:
                pass
    print(f"frames {frames}, packets sent {n} (counters 0..{n - 1}), "
          f"frames held {held}, buffer used max {used_max}")


def run_radio(args):
    from radio_sim import Radio, telem_decode

    if args.flow == "low":
        sys.exit("radio: the module's own flag is not visible, use --flow sent or none")
    r = Radio(find_port(args.port))
    r.set(protocol=args.proto, sub=args.sub, option=0, rx_num=args.rx_num)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15:
        s = r.wait(0x02, 0.5)
        if s and telem_decode(0x02, s[1]):
            break
    else:
        r.close()
        sys.exit("no telemetry link")
    print(f"link up after {time.monotonic() - t0:.1f} s", flush=True)
    time.sleep(args.wait)
    n = held = low_frames = 0
    start = last = r.frames_sent
    t1 = time.monotonic()
    while time.monotonic() - t1 < args.time:
        if r.frames_sent == last:
            time.sleep(0.0005)
            continue
        last = r.frames_sent
        low_frames += r.buf_low
        if r._push:
            continue  # the previous packet not in a frame yet
        if args.flow == "sent":
            if not r.push(packet(n)):  # refused while the status says buffer low
                held += 1
                continue
        else:
            r._push = packet(n)
        n += 1
    frames = r.frames_sent - start
    time.sleep(4)  # the module empties its buffer
    r.close()
    print(f"frames {frames}, packets sent {n} (counters 0..{n - 1}), "
          f"frames held {held}, frames with buffer low {low_frames}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    b = sub.add_parser("bench", help="4-in-1 bench firmware, sport command")
    b.add_argument("-p", "--port")
    b.add_argument("--time", type=float, default=1.5, help="seconds of pushing")
    b.add_argument("--flow", choices=["none", "low", "sent"], default="sent")
    r = sub.add_parser("radio", help="MULTI firmware over the serial link")
    r.add_argument("-p", "--port", required=True)
    r.add_argument("--proto", type=int, default=112, help="112 FrSkyA, 64 FrSkyX2")
    r.add_argument("--sub", type=int, default=0)
    r.add_argument("--rx-num", type=int, default=0)
    r.add_argument("--time", type=float, default=30, help="seconds of pushing")
    r.add_argument("--flow", choices=["none", "sent"], default="sent")
    r.add_argument("--wait", type=float, default=3, help="seconds after the link is up")
    args = ap.parse_args()
    (run_bench if args.mode == "bench" else run_radio)(args)


if __name__ == "__main__":
    main()
