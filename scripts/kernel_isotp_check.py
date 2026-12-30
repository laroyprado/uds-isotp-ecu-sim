#!/usr/bin/env python3
"""Second opinion for the ISO-TP library: the ECU simulator is queried through the ISO-TP implementation of
the Linux kernel (module can-isotp), which was written by somebody else. If both agree on segmentation,
flow control and reassembly, the library is not just consistent with itself.

Needs Linux, a vcan interface and the can-isotp module:
    sudo modprobe vcan can-isotp
    sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
usage: kernel_isotp_check.py --ecu build/ecu_sim [--interface vcan0]
Exit status: 0 all good, 1 mismatch, 77 the kernel has no ISO-TP sockets (nothing was tested).
"""
import argparse
import socket
import subprocess
import sys
import time

TX, RX = 0x7E0, 0x7E8


def open_isotp(ifname):
    s = socket.socket(socket.AF_CAN, socket.SOCK_DGRAM, socket.CAN_ISOTP)
    s.settimeout(3.0)
    s.bind((ifname, RX, TX))  # (interface, id we listen on, id we send on)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ecu", required=True)
    ap.add_argument("--interface", default="vcan0")
    args = ap.parse_args()

    if not hasattr(socket, "CAN_ISOTP"):
        print("this Python has no CAN_ISOTP support")
        return 77
    try:
        probe = open_isotp(args.interface)
        probe.close()
    except OSError as e:
        print("kernel ISO-TP sockets are not available: %s" % e)
        return 77

    ecu = subprocess.Popen([args.ecu, "--bus", args.interface, "--duration", "30", "--quiet"],
                           stdout=subprocess.DEVNULL)
    time.sleep(0.5)
    failures = 0

    def check(label, cond, detail=""):
        nonlocal failures
        print(("ok    " if cond else "FAIL  ") + label + (" " + detail if detail and not cond else ""))
        failures += 0 if cond else 1

    try:
        s = open_isotp(args.interface)

        def ask(req):
            s.send(bytes(req))
            return s.recv(4096)

        r = ask([0x10, 0x03])
        check("DiagnosticSessionControl, single frame both ways", r == bytes([0x50, 0x03, 0x00, 0x32, 0x01, 0xF4]), r.hex())
        r = ask([0x22, 0xF1, 0x90])
        check("ReadDataByIdentifier VIN, 20 bytes answered in a first frame + 2 CFs",
              len(r) == 20 and r[:3] == bytes([0x62, 0xF1, 0x90]) and r[3:] == b"UDSSIM00000000001", r.hex())
        r = ask([0x22, 0x03, 0x00])
        check("603 byte answer (86 consecutive frames)", len(r) == 603 and r[:3] == bytes([0x62, 0x03, 0x00])
              and all(r[3 + i] == (i * 7 + 3) & 0xFF for i in range(600)), "len %d" % len(r))
        dids = [0xF190, 0xF187, 0xF189, 0xF18C, 0xF186, 0x0100, 0x0101, 0x0102, 0x0200, 0xF190]
        req = [0x22]
        for d in dids:
            req += [d >> 8, d & 0xFF]
        r = ask(req)
        check("21 byte request (the kernel segments it, the ECU sends flow control)", r[:1] == b"\x62" and len(r) > 40, r.hex())
        big = [0x22] + [0x03, 0x00] * 8        # the answer would be 4817 bytes: the ECU must refuse
        r = ask(big)
        check("answer too long for ISO-TP: negative response 0x14", r == bytes([0x7F, 0x22, 0x14]), r.hex())
        r = ask([0x3E, 0x00])
        check("TesterPresent after all that", r == bytes([0x7E, 0x00]), r.hex())
        s.close()
    except (OSError, socket.timeout) as e:
        print("FAIL  exception: %r" % (e,))
        failures += 1
    finally:
        ecu.terminate()
        ecu.wait()
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
