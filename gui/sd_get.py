# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Pull a file off the car's SD card, with every block CRC-checked.

Telemetry is suppressed by the firmware for the duration of a transfer, so the
stream is raw block data rather than the usual frame/text mix - which is the
only reason reading fixed-length blocks works at all.
"""
import os
import re
import sys
import time

import serial

import serialport

PORT, BAUD = "COM11", 115200
NAME = sys.argv[1] if len(sys.argv) > 1 else "TLM002.CSV"
OUT = sys.argv[2] if len(sys.argv) > 2 else NAME


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def read_until(ser, pat, secs):
    buf = b""
    t0 = time.time()
    while time.time() - t0 < secs:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            m = re.search(pat, buf)
            if m:
                return buf, m
        else:
            time.sleep(0.005)
    return buf, None


ser = serialport.open_port(PORT, BAUD, timeout=0.2)
try:
    time.sleep(0.4)
    ser.reset_input_buffer()
    ser.write(("GET %s\n" % NAME).encode())
    ser.flush()
    buf, m = read_until(ser, rb"!BEGIN,([^,]+),(\d+),(\d+)\r?\n", 10.0)
    if not m:
        sys.exit("no !BEGIN - got %r" % buf[-120:])
    size, blk = int(m.group(2)), int(m.group(3))
    nblk = (size + blk - 1) // blk
    print("%s: %d bytes, %d blocks of %d" % (NAME, size, nblk, blk), flush=True)

    out = bytearray()
    t0 = time.time()
    bad = 0
    for i in range(nblk):
        for attempt in range(4):
            ser.reset_input_buffer()
            ser.write(("BLK %d\n" % i).encode())
            ser.flush()
            got, hm = read_until(ser, rb"!BLK,(\d+),(\d+),(\d+)\r?\n", 6.0)
            if not hm:
                continue
            want_len = int(hm.group(2))
            want_crc = int(hm.group(3))
            payload = got[hm.end():]
            t1 = time.time()
            while len(payload) < want_len and time.time() - t1 < 6.0:
                chunk = ser.read(want_len - len(payload))
                if chunk:
                    payload += chunk
                else:
                    time.sleep(0.005)
            payload = payload[:want_len]
            if len(payload) == want_len and crc16(payload) == want_crc:
                out += payload
                break
            bad += 1
        else:
            print("block %d failed after 4 tries - aborting" % i, flush=True)
            break
        if i % 100 == 0 or i == nblk - 1:
            el = time.time() - t0
            rate = len(out) / el if el > 0 else 0
            print("  %5d/%d  %8d bytes  %.2f kB/s  %.0f s left  (%d retries)"
                  % (i + 1, nblk, len(out), rate / 1000.0,
                     (size - len(out)) / rate if rate > 0 else 0, bad), flush=True)
    with open(OUT, "wb") as fh:
        fh.write(out)
    print("wrote %s: %d of %d bytes, %d block retries"
          % (OUT, len(out), size, bad), flush=True)
finally:
    try:
        ser.write(b"DONE\n")      # ends the transfer; the car has no ABORT
        time.sleep(0.2)
    except Exception:
        pass
    ser.close()
    print("COM11 closed", flush=True)
