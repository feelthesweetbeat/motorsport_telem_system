# Hardware reference

Inventory of every physical part in the tsl_daq rig: what is fitted, what is on
order, and what has been ruled out. Measured performance figures live in
`architecture.md`; this file is the parts list plus the wiring and bench
gotchas that are easy to get wrong.

Last updated 2026-12-22.

---

## Fitted

### Compute — Arduino Due

SAM3X8E, 84 MHz Cortex-M3, 96 kB SRAM, 512 kB flash, **3.3 V logic
throughout**. Convenient consequence: every peripheral below is also 3.3 V, so
there is not a single level shifter in the build.

| | |
|---|---|
| Programming port | **COM10** — USB VID `2A03` / PID `003D`, via the on-board 16U2. The sketch's `Serial` object. Diagnostics only. |
| Telemetry port | **COM11** — FTDI VID `0403` / PID `6015`, carries `Serial1`. This is where telemetry actually appears. |

**Flashing.** The programming port needs a 1200-baud open/close "touch" first,
which makes the 16U2 assert ERASE+RESET. That wipes flash *and* clears the
GPNVM boot fuse, so bossac must re-set it (`--boot=1`) every time. The `flash`
CMake target does both. BOSSA 1.9.1 wants attached option values
(`--usb-port=false`, `--boot=1`), not separated ones.

> **NEVER pass `-R` to bossac on this board.** A/B tested twice (2026-09-30),
> flash otherwise identical. Without `-R` it boots and streams normally. With
> `-R` the chip is neither running the sketch nor sitting in ROM SAM-BA — it is
> wedged, and only a 1200-baud touch recovers it.

> **A flash is confirmed by the boot banner on COM10, never by the flash log.**
> Verified 2026-12-09: the banner and the `[hb]` heartbeat go to `Serial`, so
> they appear on the **programming port**. COM11 carries no ASCII at boot at
> all - only binary frames, starting about 2 s in. (An earlier revision of this
> file said COM11; that was wrong.) The other reliable tells of a fresh boot are
> `tlmSeq` restarting near 1 and a new `/LOGS/TLMnnn.CSV`.

> **Due SPI is ONLY on the 6-pin ICSP header** (pins 74 = MISO, 75 = MOSI,
> 76 = SCK) — *not* 11/12/13 as on the Uno. Mis-wiring the SD card to 11/12/13
> presents as a boot hang with no error message.

### IMU — InvenSense MPU-9150

6-axis gyro + accelerometer with an AK8975 magnetometer in the same package.

| | |
|---|---|
| Bus | pin 20 (SDA) / 21 (SCL), 100 kHz: **run-time reads by software I2C**, `Wire` for configuration only |
| Addresses | MPU `0x68`; AK8975 strapped at **`0x0C`** on this part (WHO_AM_I reads `0x48`) |
| Interrupt | D5 |
| Filter | `setDLPFMode(3)` → 44 Hz accel / 42 Hz gyro bandwidth |
| Internal rate | `setRate(4)` → 200 Hz |
| Range config | `GYRO_FS_500`, `ACCEL_FS_4` — **the DMP path ignores both** |

**Do not use datasheet scales on the DMP path.** `dmpGetGyro` / `dmpGetAccel`
read the *high 16 bits* of 32-bit DMP packet fields, so the effective scale is
unrelated to the configured range. Measured instead:

- `ACCEL_LSB_PER_G = 4421` — validated twice: gravity reads 1.005 g at rest,
  and the lateral-accel cross-check returns unity slope
- `GYRO_LSB_PER_DPS = 3.4` — the datasheet value of **131 was wrong by 38.5x**

**Two standing cautions.** This part is **obsolete / EOL with no second
source**, which makes it the highest supply-risk component in the build. And
the 20/21 bus has a history of wedging (SDA held low after a soft reset,
recoverable only by a power cycle) — which is why the HUD was deliberately put
on `Wire1` instead of sharing this bus.

**The run-time reads are bit-banged on purpose (since 2026-12-21).** Read
through `Wire` and the SAM3X TWI controller, the MPU was left holding SDA low
mid-byte 5–11 times an hour, each time freezing the main loop; bit-banged at
the same 100 kHz it did not happen (`architecture.md`, "IMU bus lock-ups").
What in `Wire` or the controller causes it is not traced. Consequences:

- After `setup()` the pins belong to `softI2cTake()`. Any `Wire` use on 20/21
  must call `Wire.begin()` first and `softI2cTake()` after, as `imuRecover()`
  and `mpuShutdown()` do.
- **The HUD no longer works on 20/21**, only on `Wire1`; the boot log says so
  if it finds one there.
- The MPU still refuses (NACKs) about 20 transfers an hour, cause unknown. Each is
  retried at once and counted in the heartbeat's `imuRetry`.

### GPS receiver

| | |
|---|---|
| Data | NMEA on `Serial2` @ **115200**; `$GPRMC` is the sentence used |
| 1PPS | D22 (PB26) |
| Fix rate | **20 Hz** (measured) |

**SparkFun Venus GPS, SMA connector variant** (SparkFun GPS-11058, retired from
SparkFun's catalogue; repo archived 2019, CC BY-SA 4.0), identified by the
project owner. Board design:
https://github.com/sparkfun/Venus_GPS_SMA_Connector. It carries a SkyTraq
**Venus638FLPx-L** (internal 1.2 V LDO version; the schematic part is
`VENUS638FLPX-L`). Datasheet: https://cdn.sparkfun.com/datasheets/Sensors/GPS/Venus638FLPx.pdf
(SkyTraq, v0.7). The board label has not been checked against this.

**Datasheet performance** (page 3; open sky, as specified by SkyTraq):

| | |
|---|---|
| Receiver | GPS L1 C/A, SBAS (WAAS/EGNOS); 65 channels; no GLONASS/Galileo/BeiDou |
| Position accuracy | 2.5 m CEP |
| Velocity accuracy | 0.1 m/s |
| Timing accuracy | 60 ns (1PPS) |
| TTFF | 29 s cold, 3.5 s with AGPS, 1 s hot; reacquisition < 1 s |
| Sensitivity | −165 dBm tracking, −148 dBm cold start |
| Update rate | 1 / 2 / 4 / 5 / 8 / 10 / **20 Hz** (default 1 Hz) |
| Dynamics | 4 g; altitude < 18 000 m or velocity < 515 m/s (COCOM: either, not both) |
| Interface | UART, 3.3 V LVTTL; 4800 / 9600 / 38400 / 115200 baud (breakout default 9600) |
| Protocol | NMEA-0183 v3.01 (GGA GLL GSA GSV RMC VTG; default GGA GSA GSV RMC VTG) and SkyTraq binary |
| Supply | 2.8–3.6 V; VBAT backup 1.5–6 V |
| Current (-L, 3.3 V) | 68 mA enhanced acquisition, 50 mA low-power acquisition, **29 mA tracking** |
| Logging | on-chip, about 75 000 points; external SPI flash optional |
| Temperature | −40 to +85 °C operating |
| Package | LGA69, 10 x 10 x 1.3 mm |
| Antenna | RF input matched to 50 Ω; passive, or active with 10–30 dB gain and NF < 2 dB (bias is external) |

The 20 Hz fix rate used here is the module's maximum, so it has been
reconfigured from the 1 Hz / 9600 baud default (NMEA output is at 115200 on
`Serial2`). The reconfiguration command is not recorded in the tree; see the
note below. Datasheet accuracy is absolute (2.5 m); `architecture.md` has what
this car measures.

**Breakout pinout** (from the board's Eagle schematic; pin order within each
header is the schematic's and has not been checked against the silkscreen):

| Header | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| JP1 MAIN | GND | 3.3 V | TX0 | RX0 (10 kΩ series) |
| JP2 MISC | VBAT | GND | NAV (LED / GPIO0) | PPS |
| JP3 SPI | CS | CLK | MISO | MOSI |
| JP4 AUX | RX1 | TX1 | SCL | SDA |

Antenna: SMA edge connector with a 33 nH inductor and 22 pF capacitor from
3.3 V for an optional active-antenna bias. Solder jumpers: **SJ1 BTS**
(BOOT_SEL), **SJ2 PSE** (search-engine mode: low-power vs enhanced
acquisition), **SJ3 BAT** (a VBAT path from 3.3 V through a BAS16 diode and
330 Ω; closed by default). PPS goes **straight from the chip to JP2 pin 4**, with
no pull-down or buffer. Reset is a plain RC, 33 kΩ and 1 µF (33 ms); the
datasheet accepts that only for a fast-rising supply and wants a reset IC for a
slow one (note 1, p. 11). Red status
LED on NAV, active low until a fix. VBAT (JP2 pin 1) is the pin to feed from a
coin cell for hot starts.

Wiring to the Due (see the pin map below): JP1 TX0 → Due RX2 (D17), JP2 PPS
→ D22. The Due's TX2 (D16) to JP1 RX0 is only needed to send configuration,
and is **disconnected since 2026-12-23**. Since then 3.3 V and GND come from the
ESP32 relay board, not the Due, so the ESP32-to-Due ground wire is the GPS's
signal ground. **Power the GPS after the Due is running** (see below).

Gotchas from the datasheet:
- **The 1PPS pin must not be pulled high during power-on reset**, or the module
  enters debug mode and freezes (note 7, p. 11). D22 is a plain `INPUT`; do
  not add `INPUT_PULLUP`. That only holds once the sketch runs: from reset
  until then the Due's pins have their pull-ups on.
- Without a VBAT supply the receiver **cold-starts every power-up** (29 s
  instead of about 1 s).
- Logic is 3.3 V: not 5 V tolerant.

> **It can go silent (2026-12-22).** From 2026-12-20 at the latest the Due got no
> sentences and the 1PPS pulsed every 4.1 s; replugging the car's USB cured it.
> **Most likely cause: a poor GND contact at the GPS** (2026-12-23). It was
> silent again from a restart, its red LED very dim. Reseating the 3.3 V wire
> changed nothing; reseating GND brought it back. Without a good ground the
> module is probably half-powered through its signal wires. Check GND first;
> the contact still needs a permanent fix. A board reset does not power-cycle
> the module. The sign is
> `date=(none)` in the heartbeat: without a fix the module still sends a date.
> Since then the car reports 3 s of silence on COM10 and to the pit (`!GPS,0`),
> withdraws the last fix, and the GUI shows "NO DATA". The `!GPS,0` report and
> the withdrawn fix were seen on the car during the 2026-12-23 fault.
> The 1PPS started only about 20 s after the fourth satellite (seen once).
>
> The card logs of 2026-12-23 show it **failing at power-up, not while
> driving**: four of thirteen began with no sentence at all (106 s and 9650 s
> before the first; never in the 70 s and 237 s logs). It then starts from its
> factory clock (`date=280606`), as it does after every power-up. Once running
> it held a fix through both drives (12.5 and 15.6 min, 6 or more satellites).
>
> **It fails to boot when powered up with the Due** (power-cycle counts,
> 2026-12-23). Powered with or just before the Due: silent 13 of 16, on the
> Due's 3.3 V or the ESP32's, PPS wire on or off. Powered with the Due already
> running: silent about 2 of 24, and 0 of 16 on the ESP32's 3.3 V. So the GND
> contact blamed above was probably not the cause: reseating it re-powered the
> module with the Due up. Likely mechanism, not proven: the Due's pins disturb
> the module's boot through the signal wires. While silent, 3.3 V read correct
> and the 1PPS pulsed about every 4.1 s. **Workaround: plug the Due in first,
> the ESP32 (which feeds the GPS) 5 s later.**
>
> Narrowed down by the project owner the same night: GPS on the ESP32's 3.3 V
> with the **Due off** started 5 of 5 on power alone, 5 of 5 with TX0 to D17
> added, 5 of 5 with D16 added, and **0 of 5 with PPS on D22**. That matches the
> datasheet's note 7. Untested fix: 10 kΩ from PPS to GND at the GPS (JP2 pins
> 4 and 2). The failures on the Due's 3.3 V with PPS off (4 of 6) need another
> cause, perhaps a slow supply rise, so keep the GPS on the ESP32's 3.3 V.
> PPS only feeds `imuSampleUtc`; the car runs without it.

> **Open items.** The module's configuration (20 Hz, 115200 baud, sentence
> list) is stored in its own flash, and the command that set it is not in the
> tree; if the module is ever replaced, it will come up at 1 Hz / 9600 baud.
> Record the SkyTraq binary configuration sequence when it is next done.

### Storage — Adafruit microSD breakout

SPI via the ICSP header, CS → **D4**, clocked at **12 MHz** (since 2026-12-17;
4 to 21 MHz all bench-tested clean on this wiring, `architecture.md` has the
sweep). The log is synced to the card every 10 s.

> **The card holds busy for 120–135 ms after a write about once a minute**
> (measured 2026-12-20 on the SanDisk card fitted; the SD spec allows 250 ms).
> Waiting for it blocked the firmware's loop, so log lines go through a RAM
> queue and the SD library is patched to not wait (`architecture.md`, "SD
> write stalls").
Card layout is `/TRACKS`, `/CONFIG`, `/LOGS`; reads fall back to the card root,
writes never do.

### Driver HUD — SparkFun Qwiic Transparent OLED, LCD-15079 (disconnected 2026-12-23)

**Unplugged, and compiled out of the firmware** (`HUD_ENABLED` 0); the phone app
replaces it. The rest of this section applies if it is refitted.

I2C at `0x30`, on **`Wire1`** (SDA1 = pin 70, SCL1 = pin 71) — deliberately not
the MPU's bus, for the reason above. Refreshed at 10 Hz.

Its bus stopped answering on 2026-12-22 and 2026-12-23. That no longer holds up
the car (`architecture.md`, "HUD freezes"), but the connection is suspect: check
its 3.3 V and GND first, as both signal lines read low.

### Encoder, motor and indicators

| signal | pin | note |
|---|---|---|
| Quadrature CHA | D2 | SAM3X hardware QDEC — **only option on this chip** |
| Quadrature CHB | D13 | likewise |
| Rev index | D3 | |
| Motor control PWM | D7 | |
| Motor direction | D6 | |
| Motor command analog in | A0 | `MOTOR_CMD_IN 0` |
| TX LED | D39 | |

### Replaced radio — Digi XBee-PRO 900 (XBP09-DP), legacy DigiMesh

Replaced by the LPX 900 below on 2026-12-15. It was on `Serial1` @ 115200, with
the pit side on COM11 through the FTDI adapter. Kept for the history and the
measurements taken against it.

| | |
|---|---|
| RF data rate | **156.25 kbps, fixed — this module has no `BR` parameter** |
| TX power | +17 dBm (50 mW) |
| Sensitivity | −100 dBm |
| Range (Digi) | 450 ft indoor/urban, 1.8 mi outdoor LOS |
| Flow control | **none on this wiring** |

Do not apply XBee-PRO **900HP** figures to this part. The 900HP is a newer,
different module with selectable 10/200 kbps and −101/−110 dBm sensitivity.
Mixing the two datasheets has already caused real errors in this project.

The missing flow control is why SD download is a block-request protocol rather
than a stream, and why `XFER_BLOCK` is pinned at 1024 (measured on this radio).

### Radio — Digi XBee LPX 900 (`XB-LPX-DMST-001`) x2, DigiMesh

Fitted 2026-12-15, replacing the XBP09-DP **in place on `Serial1`**: same
transparent-serial role, no new port, no firmware restructuring. Pit side on
COM11 through a SparkFun XBee USB explorer made for the XBee-PRO 900; it works
with the LPX (the core serial pins are the same).

**As configured** (both radios, saved with `WR`; read and changed from the
GUI's Device tab, Radios panel, which reaches the car over the air):

| | pit | car |
|---|---|---|
| Name (`NI`) | PIT | CAR |
| Address | `0013A200 428BBB1F` | `0013A200 4289CCA3` |
| Serial (`BD`) | 7 = 115200 | 7 = 115200 |
| RF rate (`BR`) | 1 = 200 kb/s | 1 = 200 kb/s |
| Network ID / preamble | `ID` 2A7C, `HP` 0 | same |
| Destination (`DH`/`DL`) | the car (unicast) | the pit (unicast) |
| TX power (`PL`) | 4 = +19 dBm (maximum) | same |
| Channel mask (`CM`) | `FFFFFFFFFFF7FFFF` (factory) | same |
| Firmware / hardware | VR 8000 / HV 5A41 | same |

Both ends must match on `BR`, `ID`, `HP` and `CM` or they stop hearing each
other. **Both must be in transparent mode, `AP` = 0, saved**: a pit radio that
saved `AP` = 1 boots wrapping everything in API frames, and the GUI decodes
nothing. Until 2026-12-20 saving a pit setting from the Radios panel did
exactly that (its `WR` ran inside the API session); it now queues `AP` = 0
first, and the live view, if it sees API frames on connect, switches the pit
radio back to transparent and saves it. `BD` on the car must equal the firmware's `Serial1` rate, and on the pit
the GUI's. Flash life of `WR` is about 10 000 cycles, so settings are written
only when changed. Firmware has a `QUIET <ms>` command (at most 15 s) that
mutes the live radio stream for a noise scan; SD logging is unaffected.

| | |
|---|---|
| Band | 902–928 MHz; DigiMesh, point-to-point / point-to-multipoint |
| **RF data rate** | **`BR` 0 = 10 kb/s, `BR` 1 = 200 kb/s** (default 1). Digi's spec table still lists the old 10/110/250 kb/s with −113/−108/−104 dBm; the sensitivity at 200 kb/s is not stated for the new rates |
| Channels | 64 numbered (902.4 + 0.4 n MHz, US); the radio hops on the first `MF` = **25** enabled in `CM`. With the factory mask (channel 19 off) that is channels 0-18 and 20-25, 902.4-912.4 MHz |
| TX power | up to 19 dBm ERP |
| UART | up to 921.6 kbps; SPI to 5 Mbps |
| Supply | 2.1–3.6 V (3.3 V typ); 110 mA TX / 28 mA RX / 1.2 µA sleep |
| Transceiver | EFR32FG13P231F512 @ 40 MHz |
| Form factor | through-hole, RPSMA, 24.4 x 27.6 mm, 3.1 g |
| Range (Digi) | up to 17 km rural / 3 km urban LOS; 140 m indoor |
| Security | 256-bit AES |
| Temp range | −40 to 85 C |

**Keep `BR` at 1 (200 kb/s).** The 10 kb/s setting **cannot** carry 40 Hz
telemetry: the 1 Hz keyframe alone needs 107 ms of airtime against a 100 ms
window at 10 Hz. (An earlier revision of this file said to set 110 kb/s; that
rate does not exist on this module.) Link-budget arithmetic is in
`architecture.md`.

**Antennas:** the module's connector is RP-SMA and the L-com antennas below are
RP-SMA, so they connect directly.

**Pinout** (source: *Digi XBee LPX 900 Module User Guide*, "Pin signals for the
through-hole XBee LPX 900 Module", p. 58; PDF kept in
`Z:\Equipment\Electronic Components\serial_rf`). 20 pins; the table is
identical to the XBee XR 900's.

| Pin | Name | Pin | Name |
|---|---|---|---|
| 1 | VCC | 11 | DIO4 / SPI_MOSI |
| 2 | **DOUT** / DIO13 | 12 | CTS / DIO7 |
| 3 | **DIN** / CONFIG / DIO14 | 13 | ON/SLEEP / DIO9 |
| 4 | DIO12 / SPI_MISO | 14 | [reserved] - leave open or ground |
| 5 | RESET (input) | 15 | ASSOCIATE / DIO5 |
| 6 | RSSI PWM / DIO10 | 16 | RTS / DIO6 |
| 7 | PWM1 / DIO11 / I2C SDA | 17 | AD3 / DIO3 / SPI_SSEL |
| 8 | [reserved] - do not connect | 18 | AD2 / DIO2 / SPI_CLK |
| 9 | DTR / SLEEP_RQ / DIO8 | 19 | AD1 / DIO1 / SPI_ATTN / I2C SCL |
| 10 | GND | 20 | AD0 / DIO0 / commissioning button |

- **Minimum for two-way serial: VCC, GND, DOUT, DIN.** For serial firmware
  update/recovery also connect RTS and DTR.
- Wire to the Due crossed: module DOUT -> Due RX1, module DIN -> Due TX1. Module
  UART is DCE (CTS is an output; RTS and DTR are inputs).
- **Logic is VCC-referenced and not 5 V tolerant:** input pins are rated
  -0.3 V to VCC, so run the module and its adapter at 3.3 V.
- **No USB on the module** - UART and SPI only. A PC connection needs a USB-UART
  carrier. Digi's guide documents the **XBIB-C** development board (USB-C,
  sold separately, built-in USB-UART, RESET and commissioning buttons, UART
  dip switch). Its guide section is titled "Micro Mount"; whether it also takes
  the through-hole module is not confirmed.
- Still not stated in text: pin pitch and the mechanical dimensions (they are
  in the drawings, p. 65 on). Pull those before ordering a carrier.

Still open:

1. **`XFER_BLOCK` must be re-tested.** The 1024 figure was measured against the
   XBee-PRO's 156.25 kbps drain. The LPX is a different radio (200 kb/s,
   unicast with MAC retries) and 1024 may behave differently. Re-run the
   512/1024/2048 sweep.
2. **Footprint pitch** is still unconfirmed from the mechanical drawing. The
   USB explorer works, so it is compatible in practice, but check before
   designing a carrier board.
3. **Range.** Only bench-tested so far (RSSI about −8 dBm at arm's length).
   Measure RSSI and the `GD`/`TR`/`EA` counters at the track, with a scan.

### Antennas — L-com RE905U-TM, x2 (car roof and pit)

5 dBi omnidirectional, vertically polarised, **magnetic mount**, 180 mm whip,
30 mm base diameter, 824–960 MHz, VSWR ≤ 2.0. **Connector: RP-SMA** (checked on
the parts, 2026-12-15), which mates directly with the LPX's RP-SMA jack. This
file used to say "straight TNC male, from the `-TM` suffix"; that was wrong, so
the part number above is suspect too - read it off the antenna before
re-ordering. Correct antenna type for this application on both
ends — omni is required because the car circles the pit continuously.

> **Open question: what is the car's roof made of?** A magnetic mount uses the
> roof as its ground plane and needs at least ~8 cm of conductive radius at
> 915 MHz. On carbon fibre, fibreglass or composite it will neither stick nor
> work properly — the antenna detunes and the pattern distorts, costing an easy
> 3–6 dB.

---

### Due pin map — every connection in one table

Built from the `#define`s in `tsl_daq_tlm_hud.ino` and the sections above, not
from a trace of the wiring. Device-side pin names for the GPS, encoder and
motor controller are not recorded anywhere, so those rows are labelled by
function.

| Due pin | Function | Connects to (device pin) | Note |
|---|---|---|---|
| D14 (TX3) | Serial3 TX, 115200 | ESP32 GPIO16 (UART2 RX) | Bluetooth relay to a phone |
| D15 (RX3) | Serial3 RX | ESP32 GPIO17 (UART2 TX) | Bluetooth relay |
| D18 (TX1) | Serial1 TX, 115200 | XBee pin 3, DIN | Radio link to the pit |
| D19 (RX1) | Serial1 RX | XBee pin 2, DOUT | Radio link to the pit |
| D16 (TX2) | Serial2 TX | GPS RX | Disconnected 2026-12-23; only needed to configure the GPS |
| D17 (RX2) | Serial2 RX, 115200 | GPS TX | NMEA `$GPRMC` |
| D22 | 1PPS interrupt | GPS 1PPS | |
| D20 (SDA) | I2C, software reads (`Wire` for setup) | MPU-9150 SDA | `0x68`; mag at `0x0C` |
| D21 (SCL) | I2C, software reads (`Wire` for setup) | MPU-9150 SCL | |
| D5 | Interrupt | MPU-9150 INT | |
| D70 (SDA1) | I2C `Wire1` | HUD SDA | `0x30` |
| D71 (SCL1) | I2C `Wire1` | HUD SCL | Kept off the MPU's bus on purpose |
| D74 (ICSP MISO) | SPI | SD card MISO | ICSP header only |
| D75 (ICSP MOSI) | SPI | SD card MOSI | ICSP header only |
| D76 (ICSP SCK) | SPI | SD card SCK | ICSP header only |
| D4 | SD chip select | SD card CS | |
| D2 | Quadrature CHA | Encoder A | Hardware decoder, only option on this chip |
| D13 | Quadrature CHB | Encoder B | |
| D3 | Rev index | Encoder index | |
| D7 | Motor PWM | Motor controller PWM input | |
| D6 | Motor direction | Motor controller direction input | |
| A0 | Motor command in | Motor command analog source | `MOTOR_CMD_IN 0` |
| D39 | TX LED | LED | |
| USB (programming) | `Serial` to COM10 | PC | Diagnostics and flashing |

Not covered: 3.3 V / 5 V / GND distribution to each device, which the code does
not say.

---

## Bluetooth relay (fitted on the bench)

### SparkFun Thing Plus ESP32-WROOM (USB-C) — `WRL-20168` x1

Bluetooth serial bridge to an Android phone, on **`Serial3`** (D14 = TX3,
D15 = RX3). Wired and running on the bench (December 2026): a byte-transparent
relay (UART2 on GPIO16/17 at 115200 to Bluetooth SPP) whose code lives in its
own repository. A soak through it found the once-a-minute SD stall above.

- ESP32-WROOM: Bluetooth Classic (SPP) + BLE + WiFi. 3.3 V logic, so it wires
  straight to the Due.
- **Android supports SPP**, so `BluetoothSerial.h` gives a transparent pipe with
  no protocol work. **iOS does not** — BLE only. An iPad would need the link
  rewritten as a BLE characteristic.
- SPP practical throughput is ~100–700 kb/s against a ~21 kb/s stream, so the
  link is nowhere near a constraint.
- Feather footprint, USB-C, LiPo charger, Qwiic connector. ~$25 at DigiKey.
- The hardware is trivial. The actual work is that an Android client needs a
  reimplementation of the `0xA5 0x5A` framing, the 64-bit change bitmap and the
  `!SCHEMA` handshake — all of which exist only in `gui/` today.

---

## Ruled out

| part | why |
|---|---|
| **RaceCapture** | Dead project. Never use. The 9600-baud / 13-channel / 5 Hz limits died with it. |
| **Yagi for the pit end** | Directional in **both** planes (~40–65° beamwidth each way), not just elevation. With the car circling a pit inside the track it would sit in the main lobe for ~15% of a lap. |
| **High-gain (9 dBd+) omni** | ~9° vertical beamwidth cannot absorb track elevation change or close passes, and it creates a cone of silence overhead. 6 dBd is the practical ceiling here. |
| **XBee-PRO HPX 900** (`XBP-HPX-ST-001`) | Not rejected on merit — it is the stronger part (250 mW, −112/−104 dBm) and the right answer if range ever genuinely binds. Recorded here because the LPX was already ordered. |
