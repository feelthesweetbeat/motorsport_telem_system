# Hardware reference

Inventory of every physical part in the tsl_daq rig: what is fitted, what is on
order, and what has been ruled out. Measured performance figures live in
`architecture.md`; this file is the parts list plus the wiring and bench
gotchas that are easy to get wrong.

Last updated 2026-11-29.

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
| Bus | `Wire` — pin 20 (SDA) / 21 (SCL) |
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

### GPS receiver

| | |
|---|---|
| Data | NMEA on `Serial2` @ **115200**; `$GPRMC` is the sentence used |
| 1PPS | D22 (PB26) |
| Fix rate | **20 Hz** (measured) |

> **The model and part number appear nowhere in the tree.** This is a real
> documentation hole: the measured performance (see `architecture.md`) says this
> is a precision unit, and as things stand nobody can re-order it. Read the
> label and fill this in.

### Storage — Adafruit microSD breakout

SPI via the ICSP header, CS → **D4**. Write buffer force-synced every 1000 ms.
Card layout is `/TRACKS`, `/CONFIG`, `/LOGS`; reads fall back to the card root,
writes never do.

### Driver HUD — SparkFun Qwiic Transparent OLED, LCD-15079

I2C at `0x30`, on **`Wire1`** (SDA1 = pin 70, SCL1 = pin 71) — deliberately not
the MPU's bus, for the reason above. Refreshed at 10 Hz.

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

### Radio — Digi XBee-PRO 900 (XBP09-DP), legacy DigiMesh

On `Serial1` @ 115200. The pit side reaches the PC through the FTDI adapter on
COM11.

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
than a stream, and why `XFER_BLOCK` is pinned at 1024.

### Antennas — L-com RE905U-TM, x2 (car roof and pit)

5 dBi omnidirectional, vertically polarised, **magnetic mount**, 180 mm whip,
30 mm base diameter, 824–960 MHz, VSWR ≤ 2.0, straight TNC male (that is what
the `-TM` suffix denotes). Correct antenna type for this application on both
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
| D14 (TX3) | Serial3 TX, 115200 | ESP32 GPIO16 (RX1) | Planned, nothing attached yet |
| D15 (RX3) | Serial3 RX | ESP32 GPIO17 (TX1) | Planned |
| D18 (TX1) | Serial1 TX, 115200 | XBee pin 3, DIN | Radio link to the pit |
| D19 (RX1) | Serial1 RX | XBee pin 2, DOUT | Radio link to the pit |
| D16 (TX2) | Serial2 TX | GPS RX | Not confirmed in the code (only reads seen) |
| D17 (RX2) | Serial2 RX, 115200 | GPS TX | NMEA `$GPRMC` |
| D22 | 1PPS interrupt | GPS 1PPS | |
| D20 (SDA) | I2C `Wire` | MPU-9150 SDA | `0x68`; mag at `0x0C` |
| D21 (SCL) | I2C `Wire` | MPU-9150 SCL | |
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

## On order

### Digi XBee LPX 900 — `XB-LPX-DMST-001` x2

Replaces the XBP09-DP **in place on `Serial1`**. Same transparent-serial role,
no new port, no firmware restructuring.

| | |
|---|---|
| Band | 902–928 MHz; DigiMesh, point-to-point / point-to-multipoint |
| **RF data rate** | **10 / 110 / 250 kbps, selectable via `BR`** |
| Sensitivity | −113 / −108 / −104 dBm respectively |
| Channels | 101 (low, mid) / 50 (high) |
| TX power | up to 19 dBm ERP |
| UART | up to 921.6 kbps; SPI to 5 Mbps |
| Supply | 2.1–3.6 V (3.3 V typ); 110 mA TX / 28 mA RX / 1.2 µA sleep |
| Transceiver | EFR32FG13P231F512 @ 40 MHz |
| Form factor | through-hole, RPSMA, 24.4 x 27.6 mm, 3.1 g |
| Range (Digi) | up to 17 km rural / 3 km urban LOS; 140 m indoor |
| Security | 256-bit AES |
| Temp range | −40 to 85 C |

**Set `BR` to 110 kbps on both ends.** It is the only rate that both carries the
live 40 Hz stream and improves link budget; the arithmetic is in
`architecture.md`. The 10 kbps rate **cannot** carry 40 Hz telemetry — the 1 Hz
keyframe alone needs 107 ms of airtime against a 100 ms window at 10 Hz.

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

Things to verify on arrival:

1. **Footprint pitch.** The pin count (20) and order now match the XBee
   through-hole layout; confirm the pitch (expected 2 mm) from the guide's
   mechanical drawing before committing to a carrier board.
2. **`XFER_BLOCK` must be re-tested.** The 1024 figure was measured against a
   156.25 kbps drain. At 110 kbps the drain is lower and 1024 may start
   behaving the way 2048 did. Re-run the 512/1024/2048 sweep.
3. **Lead time.** DigiKey listed 17 weeks; Digi's own model page showed
   "Coming soon."

### SparkFun Thing Plus ESP32-WROOM (USB-C) — `WRL-20168` x1

Bluetooth serial bridge to an Android phone. Goes on **`Serial3`** (D14 = TX3,
D15 = RX3), which is currently entirely unused — `grep -c Serial3` on the
firmware returns 0.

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
