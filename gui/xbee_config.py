# Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
# Developed with the help of Claude Code.
# SPDX-License-Identifier: GPL-3.0-or-later

"""Reading and configuring the two XBee LPX 900 radios from the pit PC.

The pit radio is on the PC's serial port; the car radio is reached OVER THE AIR
with remote AT commands, so neither module ever has to come out of its socket.
No Qt here: everything takes an open serial port (gui/serialport.open_port) and
blocks, so it runs on the Device tab's SdWorker thread.

How a session works, and why:

- Both radios run in TRANSPARENT mode (AP=0) normally, because the firmware and
  the GUI speak raw bytes. Remote AT needs API frames, so for the length of one
  session the pit radio is switched to API mode (AP=1) with `+++` / ATAP1 /
  ATCN, and switched back with an API frame on the way out. AP=1 is NEVER
  written (no WR in between), so a crash or a pulled cable mid-session is
  undone by power-cycling the pit radio.
- Every reply in API mode is a checksummed frame matched by frame id, so the
  car's telemetry streaming underneath (0x90 frames at 40 Hz) cannot be
  mistaken for an answer. That is the reason for not doing the local queries in
  AT command mode: there a reply is just printable text ending in CR, and a
  binary telemetry frame can contain exactly that.
- The car's 64-bit address comes from the pit's DH/DL when the pair is in
  unicast, otherwise from the source address of the car's own telemetry.
- Writes go to the CAR FIRST, queued without applying, then WR, then AC: the
  settings that must match on both ends (ID, HP, BR) break the link the moment
  they apply, so the car is told everything before anything takes effect. Then
  the pit follows locally, which cannot fail for radio reasons.
- WR wears flash (10,000 cycles per Digi), so only changed values are written.
- WR saves every current value, AP included, so a pit write queues AP=0 before
  its WR. Before 2026-12-20 it did not, and saving a pit setting left the pit
  radio booting in API mode. As a backstop the live reader checks what the pit
  radio sends on connect and, if it is API frames, puts it back in transparent
  mode and saves that (`looks_like_api`, `force_transparent`).

Measured on the bench, 2026-12-15: remote AT to the car FAILED (status 4,
transmission failure) while the car radio was broadcasting a continuous
garbage stream - its UART at 9600 against the Due's 115200 - and worked at once
when that stopped. With the pair in unicast at 115200 the normal 40 Hz stream
leaves plenty of air; if a car reply goes missing, it is retried.
"""
import time

# AT parameters read for each radio. Order is the display order.
# (Not AP: it is read inside the API session, so it would always say 1.)
READ_CMDS = ("VR", "HV", "SH", "SL", "NI", "BD", "BR", "ID", "HP", "CM",
             "MF", "AF", "PL", "RR", "MT", "DH", "DL", "DB", "%V", "TP", "GD",
             "TR", "EA")

# The parameters this module will write, with their legal ranges. Anything not
# here (BD especially) is display-only: the car's BD must match the firmware's
# TLM_BAUD and the pit's must match the GUI, so changing either from here would
# cut the very link being used to change it.
SHARED = ("BR", "ID", "HP", "CM")       # must be equal on both radios
PER_SIDE = ("NI", "PL", "RR", "MT")     # may differ
LIMITS = {"BR": (0, 1), "ID": (0, 0x7FFF), "HP": (0, 7), "PL": (0, 4),
          "RR": (0, 0xF), "MT": (0, 0xF), "CM": (0, (1 << 64) - 1)}
NI_MAX = 20

# Channel plan, US/Canada at BR 0/1 (LPX 900 guide, AF and CM): bit n of CM is
# 902.4 + 0.4 n MHz, n = 0..63. The radio hops on the FIRST MF channels the mask
# enables and refuses a mask with fewer. MF reads 0x19 = 25 here (measured
# 2026-12-15, and the guide's US figure), so the factory mask - everything but
# channel 19 (910.0 MHz, off for 900HP compatibility) - hops on channels 0-18
# and 20-25 only: 902.4 to 912.4 MHz, the bottom 10 MHz of a 26 MHz band.
# Channels past the 25th enabled one are never used, so a "spare" enabled
# channel is not a spare. ED measures only the 25 the radio is hopping on.
CH_BASE_MHZ, CH_STEP_MHZ, CH_COUNT = 902.4, 0.4, 64
CM_DEFAULT = 0xFFFFFFFFFFF7FFFF
MF_US = 25
ALL_CHANNELS = (1 << CH_COUNT) - 1


def ch_mhz(n):
    return CH_BASE_MHZ + CH_STEP_MHZ * n


def mask_channels(mask):
    return [n for n in range(CH_COUNT) if mask >> n & 1]


def mask_of(channels):
    m = 0
    for n in channels:
        m |= 1 << n
    return m


def hop_channels(mask, mf=MF_US, af=ALL_CHANNELS):
    """The channels the radio actually hops on: the first `mf` enabled."""
    return mask_channels(mask & af)[:mf]


def check_mask(mask, mf=MF_US, af=None):
    """None if the mask is usable, else the reason it is not."""
    if af is not None and mask & ~af:
        return "the mask enables channels this region does not allow"
    n = bin(mask & (af if af is not None else mask)).count("1")
    if n < mf:
        return "%d channels enabled; the radio needs at least %d" % (n, mf)
    return None


def quietest_mask(noise, mf=MF_US, af=ALL_CHANNELS):
    """A mask of exactly the `mf` quietest usable channels.

    `noise` maps channel -> worst dBm seen (higher is noisier, e.g. -60 is
    noisier than -100); a channel never measured ranks as noisiest. Exactly
    `mf`, because the radio uses only the first `mf` enabled and would ignore
    any more.
    """
    usable = [n for n in range(CH_COUNT) if af >> n & 1]
    ranked = sorted(usable, key=lambda n: (noise.get(n) is None,
                                           noise.get(n) or 0, n))
    return mask_of(ranked[:mf])


def scan_windows(mf=MF_US, af=ALL_CHANNELS):
    """Masks of exactly `mf` channels that together cover every usable one.

    ED measures only the hop set, so a full-band scan moves both radios
    through these in turn. 64 channels at MF 25: 0-24, 25-49, 39-63.
    """
    usable = [n for n in range(CH_COUNT) if af >> n & 1]
    if len(usable) <= mf:
        return [usable]
    out = []
    for i in range(0, len(usable), mf):
        win = usable[i:i + mf]
        out.append(win if len(win) == mf else usable[-mf:])
    return out

# US/Canada conducted power per PL setting (LPX 900 user guide, PL command).
PL_DBM = {0: 0, 1: 10, 2: 13, 3: 16, 4: 19}
# RF data rate per BR setting, bit/s. 10 kb/s cannot carry the 40 Hz stream:
# the 1 Hz keyframe alone needs 107 ms of air (architecture.md, section 6).
BR_BPS = {0: 10000, 1: 200000}

BROADCAST = (0x00000000, 0x0000FFFF)
STATUS_TEXT = {0: "OK", 1: "error", 2: "invalid command", 3: "invalid parameter",
               4: "no reply over the air"}


class XBeeError(Exception):
    pass


def _frame(payload):
    return (bytes([0x7E, len(payload) >> 8, len(payload) & 0xFF]) + payload
            + bytes([0xFF - (sum(payload) & 0xFF)]))


def looks_like_api(data, need=3):
    """True if `data` holds `need` back-to-back, checksum-valid API receive
    frames (0x90): the pit radio is in API mode, not transparent.

    Back to back means each frame starts exactly where the previous one ended.
    Car telemetry in transparent mode can contain a 0x7E and even pass one
    checksum by chance, but three consecutive frames that chain exactly do not
    happen by chance.
    """
    i = data.find(b"\x7e")
    while 0 <= i:
        j, run = i, 0
        while j + 3 <= len(data) and data[j] == 0x7E:
            n = (data[j + 1] << 8) | data[j + 2]
            if n == 0 or j + 4 + n > len(data):
                break
            p = data[j + 3:j + 3 + n]
            if p[0] != 0x90 or (sum(p) + data[j + 3 + n]) & 0xFF != 0xFF:
                break
            run += 1
            if run >= need:
                return True
            j += 4 + n
        i = data.find(b"\x7e", i + 1)
    return False


def force_transparent(ser):
    """Put the radio on `ser` into transparent mode and SAVE it: +++, ATAP0,
    ATWR, ATCN. Each step must answer OK. True on success.

    One flash write; only called when the radio was seen in API mode.
    """
    def at(cmd, secs=1.5):
        ser.write(cmd)
        ser.flush()
        buf, t0 = b"", time.time()
        while time.time() - t0 < secs:
            buf += ser.read(ser.in_waiting or 1)
            if b"OK\r" in buf:
                return True
        return False
    time.sleep(1.1)                       # GT: silence before +++
    if not at(b"+++", 2.5):
        return False
    return at(b"ATAP0\r") and at(b"ATWR\r") and at(b"ATCN\r")


class ApiSession:
    """The pit radio in API mode for the length of a `with` block."""

    def __init__(self, ser, log=None):
        self.ser = ser
        self._buf = b""
        self._fid = 0
        self._log = log or (lambda _msg: None)
        self.car_addr = None        # bytes(8) once known

    # ---- raw IO
    def _pump(self, secs):
        """Read for up to `secs`, appending to the frame buffer."""
        t0 = time.time()
        while time.time() - t0 < secs:
            n = self.ser.in_waiting
            chunk = self.ser.read(n or 1)
            if chunk:
                self._buf += chunk
                return
        return

    def _frames(self):
        """Pop every complete, checksum-valid frame from the buffer."""
        out, buf, i = [], self._buf, 0
        while True:
            i = buf.find(b"\x7e", i)
            if i < 0:
                buf = b""
                break
            if i + 3 > len(buf):
                buf = buf[i:]
                break
            n = (buf[i + 1] << 8) | buf[i + 2]
            if i + 4 + n > len(buf):
                buf = buf[i:]
                break
            p = buf[i + 3:i + 3 + n]
            if (sum(p) + buf[i + 3 + n]) & 0xFF == 0xFF:
                out.append(p)
                i += 4 + n
            else:
                i += 1
        self._buf = buf
        return out

    def _next_fid(self):
        self._fid = self._fid % 0xFF + 1      # 1..255; 0 would suppress replies
        return self._fid

    def _await(self, ftype, fid, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            self._pump(0.05)
            for p in self._frames():
                if p[0] == 0x90 and self.car_addr is None:
                    self.car_addr = bytes(p[1:9])
                if p[0] == ftype and len(p) > 1 and p[1] == fid:
                    return p
        return None

    # ---- mode switching
    def _at_text(self, cmd, secs=1.5):
        """AT command mode: send, and look for OK anywhere in what comes back."""
        self.ser.write(cmd)
        buf, t0 = b"", time.time()
        while time.time() - t0 < secs:
            buf += self.ser.read(self.ser.in_waiting or 1)
            if b"OK\r" in buf:
                return True
        return False

    def __enter__(self):
        self.ser.reset_input_buffer()
        time.sleep(1.1)                      # GT: silence before +++
        if not self._at_text(b"+++", 2.5):
            raise XBeeError("the pit radio did not answer +++ - is it on this "
                            "port, at this baud, and is nothing else using it?")
        if not (self._at_text(b"ATAP1\r") and self._at_text(b"ATCN\r")):
            raise XBeeError("the pit radio would not enter API mode")
        self._buf = b""
        st, val = self.local("AP")
        if st != 0 or val != b"\x01":
            raise XBeeError("API mode did not take (AP reads %r)" % val)
        return self

    def __exit__(self, *exc):
        # Back to transparent. AP=1 was never written, so if this fails a power
        # cycle restores it; try the frame first, then the +++ route.
        st, _ = self.local("AP", b"\x00")
        if st == 0:
            return False
        time.sleep(1.1)
        if self._at_text(b"+++", 2.5):
            self._at_text(b"ATAP0\r")
            self._at_text(b"ATCN\r")
            return False
        self._log("could not return the pit radio to transparent mode - "
                  "power-cycle it")
        return False

    # ---- AT over API
    def local(self, cmd, param=b"", apply=True, secs=1.5):
        """(status, value bytes) from the pit radio, or (None, None)."""
        fid = self._next_fid()
        ftype = 0x08 if apply else 0x09
        self.ser.write(_frame(bytes([ftype, fid]) + cmd.encode() + param))
        p = self._await(0x88, fid, secs)
        if p is None:
            return None, None
        return p[4], bytes(p[5:])

    def remote(self, cmd, param=b"", apply=False, tries=3, secs=2.5):
        """(status, value bytes) from the car radio, or (None, None).

        apply=False queues the change (option 0x00); send AC to apply.
        """
        if self.car_addr is None:
            raise XBeeError("car address not known")
        for _ in range(tries):
            fid = self._next_fid()
            self.ser.write(_frame(bytes([0x17, fid]) + self.car_addr
                                  + b"\xff\xfe" + bytes([0x02 if apply else 0])
                                  + cmd.encode() + param))
            p = self._await(0x97, fid, secs)
            if p is not None and p[14] != 4:
                return p[14], bytes(p[15:])
        return (4, b"") if p is not None else (None, None)

    def find_car(self, pit_dh, pit_dl, listen=2.5):
        """Set car_addr from the pit's unicast target, else from car traffic."""
        if (pit_dh, pit_dl) != BROADCAST and pit_dl is not None:
            self.car_addr = pit_dh.to_bytes(4, "big") + pit_dl.to_bytes(4, "big")
            return self.car_addr
        t0 = time.time()
        while self.car_addr is None and time.time() - t0 < listen:
            self._pump(0.05)
            for p in self._frames():
                if p[0] == 0x90:
                    self.car_addr = bytes(p[1:9])
        return self.car_addr


# ------------------------------------------------------------- read / write ---
def _decode(cmd, val):
    if val is None:
        return None
    if cmd == "NI":
        return val.decode("ascii", "replace").strip()
    return int.from_bytes(val, "big") if val else 0


def _read_all(fn):
    out = {}
    for c in READ_CMDS:
        st, val = fn(c)
        out[c] = _decode(c, val) if st == 0 else None
    return out


def read_radios(ser, log=None):
    """{'pit': {...}, 'car': {...} or None, 'car_addr': 'hex' or None}."""
    with ApiSession(ser, log) as s:
        pit = _read_all(lambda c: s.local(c))
        car = None
        if s.find_car(pit.get("DH"), pit.get("DL")):
            car = _read_all(lambda c: s.remote(c))
            if car.get("SL") is None:
                car = None              # addressed, but nothing answered
        return {"pit": pit, "car": car,
                "car_addr": s.car_addr.hex().upper() if s.car_addr else None}


def _param(cmd, value):
    if cmd == "NI":
        text = str(value)
        if len(text) > NI_MAX or not all(32 <= ord(ch) < 127 for ch in text):
            raise XBeeError("name must be up to %d printable ASCII characters"
                            % NI_MAX)
        return text.encode() or b" "
    lo, hi = LIMITS[cmd]
    v = int(value)
    if not lo <= v <= hi:
        raise XBeeError("%s must be %X..%X, got %X" % (cmd, lo, hi, v))
    return v.to_bytes(max(1, (v.bit_length() + 7) // 8), "big")


def plan(current, wanted):
    """The writes needed: {'pit': [(cmd, param)], 'car': [...]}.

    `current` is read_radios() output. `wanted` is
    {'shared': {BR/ID/HP}, 'pit': {NI/PL/RR/MT}, 'car': {...},
     'addressing': 'unicast' | 'broadcast' | None}.
    Only values that differ from what was read are included.
    """
    pit, car = current["pit"], current["car"]
    out = {"pit": [], "car": []}
    for cmd, v in (wanted.get("shared") or {}).items():
        if cmd not in SHARED:
            raise XBeeError("%s is not a shared setting" % cmd)
        if cmd == "CM":
            for regs in (pit, car):
                if regs is None:
                    continue
                why = check_mask(int(v), regs.get("MF") or MF_US,
                                 regs.get("AF"))
                if why:
                    raise XBeeError("channel mask: " + why)
        for side, regs in (("pit", pit), ("car", car)):
            if regs is not None and regs.get(cmd) != int(v):
                out[side].append((cmd, _param(cmd, v)))
    for side, regs in (("pit", pit), ("car", car)):
        for cmd, v in (wanted.get(side) or {}).items():
            if cmd not in PER_SIDE:
                raise XBeeError("%s is not a per-radio setting" % cmd)
            if regs is None:
                continue
            same = (regs.get(cmd) == v) if cmd == "NI" else \
                   (regs.get(cmd) == int(v))
            if not same:
                out[side].append((cmd, _param(cmd, v)))
    mode = wanted.get("addressing")
    if mode and car is not None:
        if mode == "unicast":
            targets = {"pit": (car["SH"], car["SL"]),
                       "car": (pit["SH"], pit["SL"])}
        else:
            targets = {"pit": BROADCAST, "car": BROADCAST}
        for side, regs in (("pit", pit), ("car", car)):
            dh, dl = targets[side]
            if regs.get("DH") != dh:
                out[side].append(("DH", dh.to_bytes(4, "big")))
            if regs.get("DL") != dl:
                out[side].append(("DL", dl.to_bytes(4, "big")))
    return out


def write_radios(ser, current, wanted, log=None):
    """Apply `wanted` (see plan()). Returns a list of human-readable lines.

    Refuses a shared-setting or addressing change when the car was not read:
    changing the pit alone would split the pair and leave nothing to change
    the car back with.
    """
    todo = plan(current, wanted)
    if current["car"] is None and any(c in SHARED or c in ("DH", "DL")
                                      for c, _ in todo["pit"]):
        raise XBeeError("the car radio was not reachable, and this change "
                        "has to be made on both radios together")
    if not todo["pit"] and not todo["car"]:
        return ["nothing changed"]
    lines = []
    with ApiSession(ser, log) as s:
        if todo["car"]:
            s.car_addr = bytes.fromhex(current["car_addr"])
            for cmd, p in todo["car"]:
                st, _ = s.remote(cmd, p)
                if st != 0:
                    raise XBeeError("car %s: %s - nothing applied on either "
                                    "radio" % (cmd, STATUS_TEXT.get(st, st)))
            for cmd in ("WR", "AC"):
                st, _ = s.remote(cmd)
                if st != 0:
                    raise XBeeError("car %s: %s - the car's new settings may "
                                    "not be saved; read again before anything "
                                    "else" % (cmd, STATUS_TEXT.get(st, st)))
            lines.append("car: " + ", ".join(c for c, _ in todo["car"])
                         + " saved")
        if todo["pit"]:
            for cmd, p in todo["pit"]:
                st, _ = s.local(cmd, p, apply=False)
                if st != 0:
                    raise XBeeError("pit %s: %s%s" % (
                        cmd, STATUS_TEXT.get(st, st),
                        " - the car has ALREADY changed; fix the pit to match"
                        if todo["car"] else ""))
            # WR saves EVERY current value, and inside this session AP is 1:
            # without this queued AP=0 the pit radio saved API mode and booted
            # in it from then on (found 2026-12-20). Queued, so the session
            # keeps working; the AP=0 frame on the way out applies it.
            st, _ = s.local("AP", b"\x00", apply=False)
            if st != 0:
                raise XBeeError("pit AP=0 could not be queued - nothing saved")
            st, _ = s.local("WR")
            if st != 0:
                raise XBeeError("pit WR failed")
            # AC is implied: AP=0 on the way out is an applying 0x08 frame,
            # and it applies the queued changes with it.
            lines.append("pit: " + ", ".join(c for c, _ in todo["pit"])
                         + " saved")
    return lines


# --------------------------------------------------------------- noise scan ---
def _parse_ed(val):
    """ED reply -> [dBm per channel]. The guide says "the maximal energy on
    each channel, a comma follows each value" in -dBm: accept that as ASCII hex
    text, and fall back to one magnitude byte per channel."""
    if not val:
        return []
    text = val.decode("ascii", "replace").strip().strip(",")
    if text and all(ch in "0123456789ABCDEFabcdef, \r\n" for ch in text):
        return [-int(tok, 16) for tok in text.replace("\r", ",").split(",")
                if tok.strip()]
    return [-b for b in val]


def _quiet(ser, ms):
    """Ask the car to stop its live stream for `ms`; True if it agreed."""
    ser.reset_input_buffer()
    ser.write(b"QUIET %d\n" % ms)
    ser.flush()
    buf, t0 = b"", time.time()
    while time.time() - t0 < 2.0:
        buf += ser.read(ser.in_waiting or 1)
        if b"!QUIET," in buf:
            return True
    return False


def _mask_param(mask):
    return mask.to_bytes(8, "big")


def _car_mask(s, tries=2):
    """The car's CM as it answers now, or None if it does not answer."""
    st, val = s.remote("CM", tries=tries, secs=1.5)
    return int.from_bytes(val, "big") if st == 0 and val else None


def _move_both(s, new):
    """Car then pit to channel set `new` (applied, NOT written).

    The car's reply may be lost - it can switch before the answer gets out -
    so the pit follows regardless and then asks the car where it is.
    True when both are on `new` and talking.
    """
    s.remote("CM", _mask_param(new), apply=True, tries=2, secs=1.5)
    s.local("CM", _mask_param(new))
    return _car_mask(s, tries=3) == new


def _home(s, home, candidates):
    """Put both radios back on `home`. Tries the pit on each mask the car may
    be on until the car answers. Raises if the car cannot be found: it is then
    on a temporary set, which a power cycle of the car clears (nothing was
    written)."""
    for guess in candidates:
        s.local("CM", _mask_param(guess))
        now = _car_mask(s)
        if now is None:
            continue
        if now != home and not _move_both(s, home):
            continue
        s.local("CM", _mask_param(home))
        return
    s.local("CM", _mask_param(home))
    raise XBeeError("the car radio did not come back to its saved channels. "
                    "Nothing was written, so power-cycling the car restores "
                    "it.")


def scan_noise(ser, car_addr=None, passes=3, dwell_ms=0xFF, log=None):
    """Energy-detect scan of the whole band at both ends.

    Returns {'pit': [dBm or None] x 64, 'car': [...] or None, 'quiet': bool,
    'mf': int}. Each value is the WORST (highest) energy seen on that channel
    over `passes` scans of `dwell_ms` each; None means not measured.

    ED measures only the channels the radio is hopping on (25 of 64), so the
    two radios are moved together through scan_windows() with CM applied but
    never written, measured in each, and put back. If the car stops answering
    part-way, the pit finishes the band alone and the car's gaps stay None.
    The car is asked to go quiet first (firmware QUIET command) so the scan
    measures the band rather than our own telemetry; 'quiet' says whether it
    agreed.
    """
    log = log or (lambda _m: None)
    quiet = _quiet(ser, 15000)
    res = {"pit": [None] * CH_COUNT, "car": None, "quiet": quiet, "mf": None}
    try:
        with ApiSession(ser, log) as s:
            def regs(cmd):
                st, v = s.local(cmd)
                return int.from_bytes(v, "big") if st == 0 and v else None
            home = regs("CM")
            mf = regs("MF") or MF_US
            af = regs("AF") or ALL_CHANNELS
            res["mf"] = mf
            if home is None:
                raise XBeeError("the pit radio did not report its channel mask")
            car = False
            if car_addr:
                s.car_addr = bytes.fromhex(car_addr)
                car = _car_mask(s) == home
                if car:
                    res["car"] = [None] * CH_COUNT
                else:
                    log("car not answering on the pit's channels; pit only")

            def worst(fn, out, chans):
                for _ in range(passes):
                    st, val = fn()
                    vals = _parse_ed(val) if st == 0 else []
                    if len(vals) != len(chans):
                        continue        # unreadable, or not the set we asked
                    for n, v in zip(chans, vals):
                        out[n] = v if out[n] is None else max(out[n], v)

            visited = [home]
            try:
                for win in scan_windows(mf, af):
                    m = mask_of(win)
                    if car:
                        visited.append(m)
                        car = _move_both(s, m)
                        if not car:
                            log("lost the car moving to channels %d-%d; "
                                "finishing with the pit alone"
                                % (win[0], win[-1]))
                    if not car:
                        s.local("CM", _mask_param(m))
                    worst(lambda: s.local("ED", bytes([dwell_ms]),
                                          secs=1.5 + dwell_ms / 1000.0),
                          res["pit"], win)
                    if car:
                        worst(lambda: s.remote("ED", bytes([dwell_ms]),
                                               tries=2,
                                               secs=2.0 + dwell_ms / 1000.0),
                              res["car"], win)
            finally:
                if res["car"] is not None:
                    # Most likely where the car is first: the last set it
                    # answered on, then home, then the rest.
                    _home(s, home, list(dict.fromkeys(
                        visited[::-1] + [home])))
                else:
                    s.local("CM", _mask_param(home))
    finally:
        if quiet:
            try:
                _quiet(ser, 0)          # telemetry back now, not at expiry
            except Exception:
                pass
    return res


def rssi_dbm(db):
    """DB is the magnitude of the last packet's RSSI; 0 means none received."""
    return None if not db else -int(db)
