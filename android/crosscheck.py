# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Write a synthetic radio stream, and what the GUI's own decoder makes of it.

    python crosscheck.py <output folder>

The Kotlin decoder then has to agree on every value (decoder/, "crosscheck").
All data is random: never put a recording of the real car here, it carries
coordinates.
"""

import pathlib
import random
import re
import struct
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "gui"))
import telemetry_gui as tg                                     # noqa: E402

FMT = {0: "<B", 1: "<h", 2: "<H", 3: "<i", 4: "<I"}
RANGE = {0: (0, 255), 1: (-32768, 32767), 2: (0, 65535),
         3: (-2**31, 2**31 - 1), 4: (0, 2**32 - 1)}


def firmware_channels():
    """(name, type code, scale, unit) from the sketch, so the list is the real one."""
    src = (ROOT / "tsl_daq_tlm_hud.ino").read_text(encoding="utf-8")
    table = re.search(r"BIN_CHANNELS\[\] = \{(.*?)\n\};", src, re.S)[1]
    codes = {"U8": 0, "I16": 1, "U16": 2, "I32": 3, "U32": 4}
    return [(n, codes[t], float(s), u) for n, t, s, u in re.findall(
        r'\{"(\w+)",\s*CT_(\w+),\s*([\d.]+)f,\s*"([^"]*)"\}', table)]


def frame(flags, seq, uptime, channels, ids, rnd):
    bitmap = sum(1 << i for i in ids)
    p = struct.pack("<BIIQ", flags, seq, uptime, bitmap)
    for i in sorted(ids):
        t = channels[i][1]
        p += struct.pack(FMT[t], rnd.choice(RANGE[t] + (rnd.randint(*RANGE[t]),) * 4))
    body = bytes([len(p)]) + p
    return b"\xA5\x5A" + body + struct.pack("<H", tg.crc16(body))


def make_stream(rnd, count=2000):
    ch = firmware_channels()
    assert len(ch) >= 47, "channel table not read from the sketch"
    text = "!SCHEMA,%d\n" % len(ch)
    for i, (n, t, s, u) in enumerate(ch):
        text += "!CH,%d,%s,%d,%.4f,%s\n" % (i, n, t, s, u)
    # A line follows the schema because the Python reader holds back one byte.
    out = bytearray((text + "!RADIOMASK,00007FFF807C006C\n!ENDSCHEMA\n!HELLO\n").encode())
    every = range(len(ch))
    seq, stride = 1000, 4
    for k in range(count):
        if rnd.random() < 0.01:
            stride = rnd.choice((1, 2, 4, 8))
        if rnd.random() < 0.003:
            seq = 0                                            # car restarted
        seq = (seq // stride + (rnd.randint(2, 30) if rnd.random() < 0.03 else 1)) * stride
        key = k % 10 == 0
        ids = every if key else rnd.sample(every, rnd.randint(0, 25))
        f = frame((stride - 1) << 4 | (2 if key else 0), seq, seq * 25, ch, ids, rnd)
        r = rnd.random()
        if r < 0.03:                                           # damaged byte
            f = bytearray(f)
            f[rnd.randrange(len(f))] ^= 1 << rnd.randrange(8)
        elif r < 0.05:                                         # lost bytes
            a = rnd.randrange(len(f))
            f = f[:a] + f[a + rnd.randint(1, 20):]
        out += f
        r = rnd.random()
        if r < 0.05:
            out += b"!ACK,G\n"
        elif r < 0.07:
            out += b"!X\xA5\x5A\n"                             # false sync in text
        elif r < 0.10:                                         # backfill
            out += frame((stride - 1) << 4 | 3, max(0, seq - 400), 5, ch,
                         rnd.sample(every, 25), rnd)
    # Enough text to flush any false sync still waiting for its "frame".
    return bytes(out + b"!PAD\n" * 80)


def python_decode(stream, rnd):
    lines = []

    def add(row, replay):
        row = dict(row)
        seq, up = int(row.pop("seq")), round(row.pop("uptime") * 1000)
        lines.append("F %d %d %d %s" % (seq, up, replay, " ".join(
            "%s=%s" % (n, struct.pack(">d", v).hex()) for n, v in sorted(row.items()))))

    r = tg.SerialReader("none", 0)
    r.row_ready.connect(lambda row: add(row, 0))
    r.backfill_row.connect(lambda row: add(row, 1))
    # The GUI zeroes its missed count at a restart and lowers it as backfill
    # lands. The phone has no backfill and keeps a plain total, so total it here.
    before = []
    r.status.connect(lambda s: before.append(r.frames_missed)
                     if s.startswith("car restarted") else None)
    r._resolve_gap = lambda row: None
    # The schema arrives first, alone, as run() would handle it.
    head = stream.index(b"!HELLO\n") + 7
    r._consume_frames(stream[:head])
    for line in r._text.split(b"\n"):
        r._schema_line(line.decode("ascii"))
    assert r.decoder.have_schema
    buf, i = b"", head
    while i < len(stream):
        n = rnd.randint(1, 400)
        buf = r._consume_frames(buf + stream[i:i + n])
        i += n
    lines.append("END crc=%d missed=%d" % (r.crc_failures, r.frames_missed + sum(before)))
    return lines


def main():
    out = pathlib.Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rnd = random.Random(20261222)
    stream = make_stream(rnd)
    lines = python_decode(stream, rnd)
    (out / "stream.bin").write_bytes(stream)
    (out / "expected.txt").write_text("\n".join(lines) + "\n", encoding="ascii")
    print("python: %d bytes, %d frames, %s" % (len(stream), len(lines) - 1, lines[-1]))


if __name__ == "__main__":
    main()
