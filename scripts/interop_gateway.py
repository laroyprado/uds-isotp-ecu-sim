#!/usr/bin/env python3
"""Runs a diagnostic session against the simulated ECU, then replays the recorded frames through
cpp-can-gateway and checks that the gateway decodes the ECU's signal frames to the values the ECU
was told to send, and that those match what the same ECU reports over UDS.

usage: interop_gateway.py --cli build/uds_cli --gateway path/to/cangw [--signals contract/signals.cfg]
Needs only Python 3.8+ and the two binaries. Exit status 0 = everything matched.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile

RPM, COOLANT, SPEED = 2500.0, 90.0, 42.0


def run(cmd):
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode != 0:
        sys.exit("command failed (%d): %s\n%s%s" % (p.returncode, " ".join(cmd), p.stdout, p.stderr))
    return p.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cli", required=True, help="path to uds_cli")
    ap.add_argument("--gateway", required=True, help="path to the cangw executable")
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--signals", default=os.path.join(here, "..", "contract", "signals.cfg"))
    args = ap.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        candump = os.path.join(tmp, "session.candump")
        jsonl = os.path.join(tmp, "decoded.jsonl")

        out = run([args.cli, "--bus", "virtual", "--log", candump, "--signals", args.signals,
                   "--set", "engine_rpm=%g" % RPM, "--set", "coolant_temp=%g" % COOLANT,
                   "--set", "vehicle_speed=%g" % SPEED,
                   "-e", "session 03", "-e", "read 0100 0101 0102", "-e", "sleep 450", "-e", "tp"])
        print(out)

        # what the ECU says over UDS: 62 01 00 <rpm raw> 01 01 <coolant raw> 01 02 <speed raw>
        m = re.search(r"<- (62 01 00 [0-9A-F ]+)", out)
        if not m:
            sys.exit("no answer to the ReadDataByIdentifier request in the client output")
        b = [int(x, 16) for x in m.group(1).split()]
        uds_rpm = (b[3] << 8 | b[4]) * 0.25
        uds_coolant = b[7] - 40
        uds_speed = b[10]

        print(run([args.gateway, "--replay", candump, "--signals", args.signals, "--out", jsonl]))

        seen = {"engine_rpm": [], "coolant_temp": [], "vehicle_speed": []}
        uds_frames = 0
        with open(jsonl) as f:
            for line in f:
                ev = json.loads(line)
                if ev["id"] in ("0x7e0", "0x7e8"):
                    uds_frames += 1
                for name, s in ev["signals"].items():
                    seen[name].append(s["value"])

        ok = True

        def check(label, cond):
            nonlocal ok
            print(("ok    " if cond else "FAIL  ") + label)
            ok = ok and cond

        for name, want, via_uds in (("engine_rpm", RPM, uds_rpm), ("coolant_temp", COOLANT, uds_coolant),
                                    ("vehicle_speed", SPEED, uds_speed)):
            vals = seen[name]
            check("%s: gateway decoded %d frames" % (name, len(vals)), len(vals) >= 3)
            check("%s: every decoded value is %g (got %s)" % (name, want, sorted(set(vals))[:3]),
                  bool(vals) and all(abs(v - want) < 1e-6 for v in vals))
            check("%s: UDS read says %g, same value" % (name, via_uds), abs(via_uds - want) < 1e-6)
        check("the UDS frames are in the log too (%d) and pass through the gateway undecoded" % uds_frames,
              uds_frames >= 4)
        sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
