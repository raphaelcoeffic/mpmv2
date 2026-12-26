#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5"]
# ///
"""Hop table loader and runner for the bench's preamble-less 64-chip DSSS
hopper commands (fhtab, fhhop, fhrx, fhtx: src/core/bench_fhss.h; Sanwa /
Airtronics FHSS-1).

A map file is JSON: {"period_ns": 23717500, "frame_bits": 162,
"hops": [[ch, code], ...]} with one entry per hop of the cycle, code a
DSM_pncodes name (R1C0 .. R4C7, R0C0 .. R0C8, as doc/sanwa/tools) or 16 hex
digits (the 8 bytes as the CYRF6936 takes them), null for a hop not known.
A hop with a channel and a null code is searched by fhrx (the 41 codes as
candidates, then the channels next to it): the codes found (@fhcode) are
written to a copy of the map (--save, default MAPFILE with .found.json).

  dsss_hop.py [-p PORT] fake [--hops 51] [--seed 1] MAPFILE   write a made-up map
  dsss_hop.py [-p PORT] rx MAPFILE [SECS] [--start N] [--save F] [--raw]  follow: fhrx
                                  (--raw: codes from raw captures, no search)
  dsss_hop.py [-p PORT] tx MAPFILE [SECS] [--b0 0|1] [--sweep]  transmit: fhtx
                                  (the map's "header": the 31 bits after the
                                  first, 0/1 string; --b0 the first)

The port opens with DTR and RTS low (ZBDongle-P: they drive BOOT and reset).
"""

from __future__ import annotations

import argparse
import json
import random
import re
import statistics
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

ROOT = Path(__file__).resolve().parents[2]
DSM_SRC = ROOT / "src/mpm/upstream/DSM.c"


def dsm_codes() -> dict[str, bytes]:
    """DSM_pncodes rows by name: R1..R4 (5 rows of 8 in MULTI's order, the
    first four), R0C0..R0C8 (the last block)."""
    src = re.sub(r"//[^\n]*", "", DSM_SRC.read_text())  # a comment holds a code too
    rows = [bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", m))
            for m in re.findall(r"\{((?:\s*0x[0-9A-Fa-f]{2}\s*,){7}\s*0x[0-9A-Fa-f]{2})\s*\}", src)][:41]
    if len(rows) < 41:
        sys.exit(f"{DSM_SRC}: {len(rows)} codes found, 41 expected")
    names = [f"R{(i // 8 + 1) % 5}C{i % 8}" if i < 32 else f"R0C{i - 32}" for i in range(41)]
    return dict(zip(names, rows))


def code_bytes(code: str, codes: dict[str, bytes]) -> bytes:
    if code in codes:
        return codes[code]
    if re.fullmatch(r"[0-9A-Fa-f]{16}", code):
        return bytes.fromhex(code)
    sys.exit(f"unknown code {code!r}")


def find_port() -> str:
    for p in list_ports.comports():
        if (p.vid, p.pid) == (0x10C4, 0xEA60):  # CP2102N: ZBDongle-P
            return p.device
    sys.exit("no port: use -p")


class Link:
    def __init__(self, port: str):
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 921600, 0.05
        self.ser.dtr = self.ser.rts = False
        self.ser.open()
        self.buf = b""
        self.ser.write(b"\n")
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def lines(self, timeout: float):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.buf += self.ser.read(4096)
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    yield line

    def cmd(self, line: str, timeout: float = 2.0) -> str:
        self.ser.write(line.encode() + b"\n")
        for resp in self.lines(timeout):
            if resp.startswith("@ok"):
                return resp[4:]
            if resp.startswith("@err"):
                sys.exit(f"'{line}' -> {resp}")
        sys.exit(f"no answer to '{line}'")


def load(link: Link, m: dict, cands: bool = True):
    codes = dsm_codes()
    hops = m["hops"]
    link.cmd(f"fhtab {len(hops)}")
    search = 0
    for i, h in enumerate(hops):
        if h is None or h[0] is None:
            continue
        if h[1] is None:
            link.cmd(f"fhhop {i} {h[0]}")
            search += 1
        else:
            link.cmd(f"fhhop {i} {h[0]} {code_bytes(h[1], codes).hex()}")
    if search and cands:
        for i, c in enumerate(codes.values()):
            link.cmd(f"fhcand {i} {c.hex()}")
    known = sum(1 for h in hops if h and h[0] is not None and h[1])
    print(f"# {known} of {len(hops)} hops loaded, {search} with a code to search", file=sys.stderr)


def code_name(hx: str) -> str:
    for name, c in dsm_codes().items():
        if c.hex() == hx:
            return name
    return hx


def cmd_fake(a):
    rnd = random.Random(a.seed)
    names = list(dsm_codes())
    chans = rnd.sample(range(14, 14 + a.hops), a.hops)
    m = {"period_ns": a.period_ns, "frame_bits": 162,
         "hops": [[c, rnd.choice(names)] for c in chans]}
    Path(a.map).write_text(json.dumps(m) + "\n")
    print(f"{a.map}: {a.hops} hops, seed {a.seed}")


def run(link: Link, start: str, end: str, secs: float, on_line):
    link.ser.write(start.encode() + b"\n")
    for line in link.lines(secs + 5):
        on_line(line)
        if line.startswith(end):
            return
    link.ser.write(b"\n")
    for line in link.lines(2):
        on_line(line)
        if line.startswith(end):
            return


def cmd_rx(a):
    m = json.loads(Path(a.map).read_text())
    link = Link(a.port or find_port())
    load(link, m, not a.raw)
    if a.gap:
        link.cmd(f"fhgap {a.gap}")
    st = {"frames": 0, "d": [], "n": {}, "words": [], "found": 0}

    def on(line):
        if a.verbose or not line.startswith("@fh "):
            print(line if a.verbose or not line.startswith(("@fhraw ", "@fhgraw ")) else line[:160] + " ...")
        if line.startswith("@fhcode "):
            p = line.split()
            m["hops"][int(p[1])] = [int(p[2]), code_name(p[-1])]
            st["found"] += 1
        if line.startswith("@fh "):
            st["frames"] += 1
            f = dict(p.split("=", 1) for p in line.split()[4:] if "=" in p)
            if "d" in f:
                st["d"].append(int(f["d"]))
            n = int(f["n"])
            st["n"][n] = st["n"].get(n, 0) + 1

    run(link, f"fhrx {a.secs} {m['period_ns']} {m.get('frame_bits', 162)} {a.start} {int(a.raw)}", "@end fhrx",
        a.secs, on)
    if st["found"]:
        out = a.save or str(Path(a.map).with_suffix("")) + ".found.json"
        Path(out).write_text(json.dumps(m) + "\n")
        print(f"# {st['found']} codes found -> {out}")
    d = st["d"]
    if d:
        print(f"# {st['frames']} frames, {len(d)} locked; d us median {statistics.median(d):.0f} "
              f"min {min(d)} max {max(d)}; n {sorted(st['n'].items())}")


def cmd_tx(a):
    m = json.loads(Path(a.map).read_text())
    link = Link(a.port or find_port())
    load(link, m)
    if a.bind:
        link.cmd(f"fhbind {a.bind_secs} 1000 4000 {a.bind}")
    hdr = f" {int(str(a.b0) + m['header'], 2):#x} {int(a.sweep)}" if m.get("header") else ""
    run(link, f"fhtx {a.secs} {m['period_ns']}{hdr}", "@end fhtx", a.secs, print)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port")
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fake")
    f.add_argument("map")
    f.add_argument("--hops", type=int, default=51)
    f.add_argument("--seed", type=int, default=1)
    f.add_argument("--period-ns", type=int, default=23717500)
    f.set_defaults(fn=cmd_fake)
    r = sub.add_parser("rx")
    r.add_argument("map")
    r.add_argument("secs", nargs="?", type=int, default=10)
    r.add_argument("--start", type=int, default=0)
    r.add_argument("-v", "--verbose", action="store_true", help="print every @fh line")
    r.add_argument("--save", help="map with the codes found (default MAPFILE.found.json)")
    r.add_argument("--raw", action="store_true",
                   help="codes of the hops without one from raw captures (sniffer 12), no search")
    r.add_argument("--gap", help="fhgap arguments, e.g. '2 2000 85 1' (raws on the bind channel)")
    r.set_defaults(fn=cmd_rx)
    t = sub.add_parser("tx")
    t.add_argument("map")
    t.add_argument("secs", nargs="?", type=int, default=10)
    t.add_argument("--b0", type=int, choices=(0, 1), default=1)
    t.add_argument("--sweep", action="store_true")
    t.add_argument("--bind", metavar="HEX", help="bind packet (11 bytes), sent in 1 s bursts every 4 s (sniffer 14)")
    t.add_argument("--bind-secs", type=int, default=20, help="bursts during the first seconds (default 20)")
    t.set_defaults(fn=cmd_tx)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
