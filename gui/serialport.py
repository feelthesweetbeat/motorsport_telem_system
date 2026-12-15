# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Opening a serial port so that every byte arrives exactly as it was sent.

The telemetry on this wire is BINARY - sync `0xA5 0x5A`, a length byte, the
body, then a CRC16 - so any byte the port rewrites, drops or duplicates
destroys a frame. The failure mode is the nasty one: nothing errors, the frame
simply fails its CRC, and a stream of CRC rejects reads exactly like a weak RF
link. You would go looking at antennas.

The classic cause is a tty left in canonical mode. On Linux - a Raspberry Pi
being the case that matters here - a terminal device opened without configuring
it carries `ICRNL`, which rewrites every incoming `0x0D` as `0x0A`, plus
`OPOST`/`ONLCR` on the way out and `ICANON` buffering by line. A binary frame
containing `0x0D` is then silently altered. Windows has no such translation,
but it has its own ways to eat a byte: `fNull` discards NULs and `fErrorChar`
substitutes on a parity error.

**pyserial already prevents all of this**, and that was checked against the
installed source rather than assumed:

- `serialposix.py` clears `INLCR | IGNCR | ICRNL` and `OPOST | ONLCR | OCRNL`,
  drops `ICANON`, and clears `INPCK | ISTRIP` and `PARMRK`.
- `serialwin32.py` sets `fBinary = 1`, `fNull = 0` and `fErrorChar = 0`.

So the risk is not pyserial's defaults. It is twofold: a caller that **asks**
for software flow control, and a port that something else has reconfigured.

**`xonxoff=True` is the real hazard and it is the one thing a caller controls.**
With it on, a `0x11` or `0x13` inside a frame body is consumed as XON/XOFF and
never reaches the application - a silent, data-dependent corruption that only
appears on frames whose payload happens to contain those values. Which is to
say: intermittently, and worse under load. Every port in this project is opened
through `open_port()` below, which sets it `False` explicitly rather than
relying on the default.

Everything here is deliberately redundant with pyserial. That is the point - it
is a guard against a future pyserial, a hand-configured port, or a platform
nobody tried yet, and it costs one `tcgetattr` per open.
"""
import serial

BAUD = 115200

# Flags that would rewrite, drop, duplicate or re-order a byte. Named rather
# than written inline so the check and the reasoning cannot drift apart.
#
# Input side: ICRNL/INLCR/IGNCR translate or swallow CR and NL. ISTRIP clears
# the 8th bit, which mangles every byte over 0x7F. INPCK/PARMRK alter the
# stream on a parity error. IXON/IXOFF/IXANY consume 0x11 and 0x13. IUCLC
# (where it exists) lowercases.
_INPUT_HAZARDS = ("ICRNL", "INLCR", "IGNCR", "ISTRIP", "INPCK", "PARMRK",
                  "IXON", "IXOFF", "IXANY", "IUCLC")

# Output side: OPOST enables all of it; ONLCR/OCRNL/ONOCR/ONLRET translate
# line endings on the way out; OLCUC uppercases.
_OUTPUT_HAZARDS = ("OPOST", "ONLCR", "OCRNL", "ONOCR", "ONLRET", "OLCUC")

# Local side: ICANON buffers by line and gives the kernel edit characters -
# ERASE and KILL then eat payload bytes. ECHO sends received bytes back out,
# which on a half-duplex radio link corrupts the other direction. ISIG makes
# 0x03 a signal rather than data.
_LOCAL_HAZARDS = ("ICANON", "ECHO", "ECHOE", "ECHOK", "ECHONL", "ISIG",
                  "IEXTEN")


class SerialNotTransparent(serial.SerialException):
    """The port would alter the byte stream.

    Deliberately a SerialException: every caller here already reports those to
    the user, so an unusable port is surfaced the same way as a missing one
    instead of becoming an unhandled traceback.
    """

    def __init__(self, port, flags):
        self.port = port
        self.flags = list(flags)
        serial.SerialException.__init__(
            self,
            "%s would not pass bytes through unaltered: %s set. The telemetry "
            "frames are binary and CRC-checked, so this corrupts them "
            "silently - the frames just fail their CRC and it looks like a "
            "weak radio link. On Linux this is a tty left in canonical mode; "
            "stty raw -echo on the device, and make sure no serial console or "
            "getty is attached to it."
            % (port, ", ".join(flags)))


def tty_hazards(ser, termios_mod=None):
    """Flags set on an open port that would corrupt a binary stream.

    Returns [] on Windows, which has no tty line discipline - pyserial sets
    `fBinary` there and Windows requires it. `termios_mod` is for testing the
    POSIX decision from a machine that has no termios.
    """
    if termios_mod is None:
        try:
            import termios as termios_mod
        except ImportError:
            return []
    try:
        attrs = termios_mod.tcgetattr(ser.fileno())
    except Exception:
        # Not a tty, or a platform that will not say. Nothing to report: this
        # is a guard, and a guard that raises on the unknown is worse than the
        # thing it guards against.
        return []
    iflag, oflag, _cflag, lflag = attrs[0], attrs[1], attrs[2], attrs[3]
    found = []
    for names, value in ((_INPUT_HAZARDS, iflag),
                         (_OUTPUT_HAZARDS, oflag),
                         (_LOCAL_HAZARDS, lflag)):
        for name in names:
            bit = getattr(termios_mod, name, 0)
            if bit and (value & bit):
                found.append(name)
    return found


def open_port(port, baud=BAUD, timeout=0.2, **kw):
    """Open `port` 8N1 with every byte-altering feature off, and verify it.

    The explicit arguments are all at pyserial's own defaults. They are passed
    anyway so that the requirement is stated in the code rather than inherited:
    `xonxoff=False` in particular is load-bearing and invisible if omitted.
    """
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        timeout=timeout,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        xonxoff=False,     # 0x11/0x13 in a frame body must stay data
        rtscts=False,      # harmless to the bytes, but state it
        dsrdtr=False,      # NB: never assert DTR on the Due's own port - it
                           # resets the board. False is also the default.
        **kw)
    bad = tty_hazards(ser)
    if bad:
        try:
            ser.close()
        except Exception:
            pass
        raise SerialNotTransparent(port, bad)
    return ser
