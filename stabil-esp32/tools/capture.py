#!/usr/bin/env python3
"""Kirim perintah ke Stabil lewat USB dan simpan semua balasan.

  python3 tools/capture.py [-p /dev/ttyUSB0] [-o out.txt] [--boot 8] perintah... (sleep:N = tunggu N detik)
Contoh: python3 tools/capture.py -o hold.txt "hold 30" sleep:35 "log dump" sleep:30
Membuka port me-restart ESP32 (tunggu --boot detik untuk kalibrasi gyro). RTS/DTR dibiarkan rendah.
"""
import argparse
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0")
    ap.add_argument("-o", "--out")
    ap.add_argument("--boot", type=float, default=8)
    ap.add_argument("cmds", nargs="*")
    a = ap.parse_args()
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = a.port, 115200, 0.05
    s.dtr = s.rts = False  # RTS/DTR high holds the ESP32 in reset
    s.open()
    log = open(a.out, "w") if a.out else None  # written as it arrives: an interrupted run keeps its log

    def drain(secs):
        end = time.time() + secs
        while time.time() < end:
            d = s.read(4096)
            if d:
                t = d.decode(errors="replace")
                if log:
                    log.write(t)
                    log.flush()
                sys.stdout.write(t)
                sys.stdout.flush()
                if "BBX END" in t:  # a dump just finished: nothing more to wait for
                    end = min(end, time.time() + 0.5)

    drain(a.boot)
    for c in a.cmds:
        if c.startswith("sleep:"):
            drain(float(c[6:]))
            continue
        print(f"\n>>> {c}")
        if log:
            log.write(f"\n>>> {c}\n")
        s.write((c + "\n").encode())
        drain(1.0)
    if log:
        log.close()
    s.close()


if __name__ == "__main__":
    main()
