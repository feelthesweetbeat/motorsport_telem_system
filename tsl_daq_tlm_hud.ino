// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

// Driver HUD (WiseChip OLED on Wire1): 1 = built in, 0 = left out. Off since
// 2026-12-23: disconnected, the phone app shows the same information.
#define HUD_ENABLED 0
#if HUD_ENABLED
#include <WiseChipHUD.h>
#endif
#include <ctype.h>
#include <string.h>
#include <stdlib.h>
#include <SPI.h>
#include <SD.h>
#include <I2Cdev.h>
#include <MPU9150.h>
#include <DueTimer.h>

//#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"

/* ----= Serial Rings Serviced Every Millisecond =--- */
// The core's serial rings are 128 bytes each way: 11 ms at 115200. That is
// shorter than many things loop() does, and it cost data both ways:
//   GPS in   - bytes arriving while loop() was busy were lost, a sentence
//              every 2-5 s on the bench (nmeaBad, 2026-12-22).
//   USB out  - a print longer than the ring waits for the wire. The heartbeat
//              is ~560 characters, so every 2 s it held loop() for ~40 ms.
// sysTickHook(), called by the core's 1 ms interrupt, now moves both between
// the core's rings and these larger ones. Each ring has one writer and one
// reader (loop() and the hook), so neither needs interrupts turned off.
#define GPS_RX_BYTES 1024              // power of two; ~0.3 s of sentences
static uint8_t gpsRx[GPS_RX_BYTES];
static volatile uint16_t gpsRxHead = 0, gpsRxTail = 0;
static volatile uint32_t gpsRxDropped = 0;     // bytes lost to a full ring
static inline uint16_t gpsRxCount() {
  return (uint16_t)(gpsRxHead - gpsRxTail) & (GPS_RX_BYTES - 1);
}

#define USB_TX_BYTES 1024              // power of two; holds one heartbeat
class UsbLog : public Print {
 public:
  void begin(uint32_t baud) { Serial.begin(baud); }
  // Waits only when the ring is full, which boot text can manage and loop()
  // should not. Never call it with interrupts off or from an interrupt.
  size_t write(uint8_t c) override {
    const uint16_t next = (head_ + 1) & (USB_TX_BYTES - 1);
    while (next == tail_) {}
    buf_[head_] = c;
    head_ = next;
    return 1;
  }
  using Print::write;
  void service() {                     // from sysTickHook() only
    while (tail_ != head_ && Serial.availableForWrite() > 0) {
      Serial.write(buf_[tail_]);
      tail_ = (tail_ + 1) & (USB_TX_BYTES - 1);
    }
  }
 private:
  uint8_t buf_[USB_TX_BYTES];
  volatile uint16_t head_ = 0, tail_ = 0;
};
static UsbLog usbLog;

extern "C" int sysTickHook(void) {
  while (Serial2.available() > 0) {
    const uint8_t c = (uint8_t)Serial2.read();
    const uint16_t next = (gpsRxHead + 1) & (GPS_RX_BYTES - 1);
    if (next == gpsRxTail) { gpsRxDropped++; continue; }
    gpsRx[gpsRxHead] = c;
    gpsRxHead = next;
  }
  usbLog.service();
  return 0;                            // 0: the core's own tick runs as usual
}
// Everything below prints through the ring. Writing to the real Serial from
// loop() as well would give its ring two writers.
#define Serial usbLog
//#endif



/* ----= Define and Assign Globals =--- */
// Definitions/Globals for Loops
#define MAIN_LOOP_PERIOD  10000 // microseconds 100hz
#define TLM_LOOP_PERIOD   25000 // microseconds 40hz
#define HUD_LOOP_PERIOD  100000 // microseconds 10hz
volatile bool execute_main = false;         // indicates due Timer says its time to execute main
volatile bool execute_tlm = false;          // indicates due Timer says its time to execute telemetry
volatile bool execute_hud = false;          // indicates due Timer says its time to execute hud update

// The speed below which this receiver is indistinguishable from stationary.
// MEASURED, not assumed: parked with a 9-satellite fix, 90 s of ground speed
// ran mean 0.66, p99 2.18 and max 2.87 mph, with nothing above 3.0. It gates
// the lap crossing test, the lap distance integrator, and the fusion filter's
// no-motion calibration window - all three of which are wrong if they believe
// a parked car is creeping.
#define LAP_MIN_SPEED_MPH   3.0f

// Definitions/Globals for Serial Out, display, and Telemetry
#define TX_LED_PIN           39
#define TLM_BAUD         115200

// Send binary telemetry on Serial3 too (D14 = TX3, D15 = RX3), for the ESP32
// that bridges it to Bluetooth SPP on a phone. Same framing, CRC and schema as
// the XBee gets, but its own stream: PHONE_MASK's channels, always 10 Hz, and
// not stopped by a download or QUIET. Set to 0 to compile it out entirely.
//
// Deliberately NOT sent there:
//   - the gap-backfill replay (fillPump() emits '#' ASCII CSV, which exists to
//     repair RF loss - a Bluetooth link does not drop frames, and replaying old
//     sequences at a live decoder only confuses it)
//   - SD download blocks and command responses (each port's 128 B ring is
//     drained serially here, so mirroring 1 kB blocks would roughly halve
//     download throughput, which is already the slow path)
#define TLM_MIRROR3            1
#define TLM_MIRROR3_BAUD  115200  // must match Serial1 in the ESP32 sketch

#define TLM_MSG_LEN      TLM_BAUD/8*TLM_LOOP_PERIOD/1000000
char msg[TLM_MSG_LEN];
// Monotonic frame counter and a CRC on every telemetry line. Without these the
// ground station cannot tell a dropped frame from a slow one, nor a corrupted
// line from a valid one - the last unfixed item from the original review. The
// sequence is what makes gap detection and backfill possible at all; it is
// never reset except at boot, and the SD log carries it too so a frame can be
// found again later.
uint32_t tlmSeq = 0;
bool transmitState = false;
// Driver-facing HUD: SparkFun Qwiic Transparent OLED HUD (LCD-15079), I2C.
// On Wire1 (SDA1 = pin 70, SCL1 = pin 71), deliberately NOT the MPU's bus on
// 20/21 - that one has a history of wedging (SDA held low after a soft reset,
// recoverable only by a power cycle), and a second device there is a second way
// to take the IMU down with it. The HUD answers on 0x30 and 0x31.
#if HUD_ENABLED
WiseChipHUD myHUD;
bool hudReady = false;          // set up; myHUD.fault says if it is answering
#endif  // HUD_ENABLED
#define HUD_ADDR_PRIMARY 0x30
// How long the boot self-test holds every segment lit.
// The boot segment test is no longer a fixed duration: the display stays lit
// until the gyro-bias calibration finishes, which needs five seconds of
// stillness. HUD_CAL_MIN_MS and HUD_CAL_MAX_MS bound it instead.
// Below this the speedometer reads zero. Doppler speed never settles to exactly
// zero: parked with a 9-satellite fix this receiver ranges to 2.87 mph. Same
// threshold as LAP_MIN_SPEED_MPH, for the same reason.
#define HUD_SPEED_FLOOR_MPH 3.0f

// Telemetry output mode for Serial1 (the XBee link).
//   0 = legacy '$'-prefixed CSV at 115200, 40Hz. Feeds gui/telemetry_gui.py
//       and matches what the SD log and the MATLAB pipeline expect.
// (A second mode carried RaceCapture JSON at 9600 until 2026-11-13. It is
// gone: that app is dead, and with it the ~13-channel and ~5 Hz limits its
// 9600-baud serial default imposed on this link.)
// Both radios' serial baud must match whichever mode is selected.

// Full-scale ranges.
//
// GYRO: +-500 dps. A turntable calibration at 45 RPM is 270 deg/s, which at the
// +-250 range's 131 LSB/(deg/s) needs 35370 counts and SATURATES the int16 at
// 32767. At 65.5 it is 17685, and a 60 deg/s cornering rate still resolves to
// 0.015 deg/s - far below the sensor noise.
//
// ACCEL: +-4 g gives 8192 LSB/g and the best resolution. It clips at 4 g, which
// a kerb strike can exceed; move to _8 (4096 LSB/g) if clipping appears.
// Consecutive failed reads, and silence, before the bus is assumed wedged and
// the IMU is re-established. 20 reads is half a second at 40 Hz - long enough
// that a single glitch does not trigger a reinit, short enough that a real
// wedge costs well under a lap.
#define IMU_FAIL_LIMIT        20
#define IMU_STALL_MS         500
#define IMU_I2C_HZ        100000     // Wire clock, used for MPU-9150 configuration

#define IMU_GYRO_FS         MPU9150_GYRO_FS_500
#define IMU_ACCEL_FS        MPU9150_ACCEL_FS_4

// Raw-count -> engineering unit scaling. DATASHEET values, because accel and
// gyro are read straight from the sensor registers and those do follow the
// configured range. Confirmed on hardware: at rest |a| = 8188 counts = 0.9995 g.
//
// DO NOT GO BACK TO THE LIBRARY'S MOTION-PROCESSING PATH. Changed 2026-10-02.
// Its FIFO output had undocumented scaling nothing like the configured range
// (the gyro came out 38.5x off the datasheet, discoverable only by regressing
// against GPS); it auto-tracked gyro bias, which absorbs a sustained real
// rotation as bias and quietly ruins a turntable calibration; and it filtered
// with unknown phase lag, which matters for attitude integration and for the
// alpha x r lever-arm term. Reading the registers removed all three and made
// the gyro ~38x quieter in engineering units (0.041 deg/s against 1.57),
// because that path's coarse effective scale was quantising badly.
// The datasheet nominal for +-4 g. The FUSION PATH no longer uses it - that
// takes the measured per-axis scales in FUSE_ACCEL_* - and it survives only for
// the RaceCapture output, which is compiled out by default and reports raw
// counts scaled by the nominal. Do not reach for this one in new code.
#define ACCEL_LSB_PER_G     8192.0     // +-4 g, nominal
#define GYRO_LSB_PER_DPS      65.5     // +-500 dps
#define MAG_UT_PER_LSB         0.3

// Definitions/Globals for SD Card logging (Adafruit Micro SD breakout, SPI)
#define SD_CS_PIN              4 // Chip select for the SD breakout
#define SD_FLUSH_PERIOD_MS  10000 // how often the log's size on the card is updated (a power cut loses at most this)
#define STOP_CMD             'X' // sent on Serial1 to close the log before power-off

// Pit-wall -> car commands, single characters on Serial1 (case insensitive).
// Race control state only; they do not touch logging or the IMU.
#define FLAG_GREEN_CMD       'G'
#define FLAG_YELLOW_CMD      'Y'
#define FLAG_RED_CMD         'R'
#define PIT_SET_CMD          'P' // ask the driver to pit
#define PIT_CLEAR_CMD        'C' // withdraw the pit request
char raceFlag = FLAG_GREEN_CMD;  // current flag the race is under
bool pitRequested = false;       // pit board shown to the driver
// Pit lane speed limit shown to the driver, mph. uint8_t is ample: pit limits
// vary by circuit but are always well under 100 mph, so one byte covers every
// case with room to spare and costs one telemetry channel.
uint8_t pitSpeedMph = 0;         // 0 = no limit shown

// Lap state. The start/finish lines now live in the TRACKS table further
// down, one entry per track AND per direction, so a single hardcoded line is
// no longer enough - see the lap engine.
uint16_t lapCount = 0;
uint32_t lapTimeMs = 0;
File logFile;
bool sdReady = false;
char sdLogFileName[24]; // path as opened, e.g. "/LOGS/TLM042.CSV".
                        // Reported on the wire as "!LOG,1,<this>".
uint32_t sdLastFlushMillis = 0;
uint8_t sdWriteFailures = 0;     // consecutive refused writes; 5 stops logging

// Definitions/Globals for GPS
#define START_GPS_CHAR        $
#define END_GPS_CHAR         \n
const int numGpsChars = 300;
char gpsMsg[numGpsChars];
char gpsMsgType[6];
char gpsLatdDir[2];
char gpsLonDir[2];
uint8_t gpsFixQual;             // 0 = no fix; transmitted so the
                                // ground station can reject no-fix
                                // samples outright instead of
                                // inferring them from position
uint32_t gpsBadChecksums = 0;   // sentences rejected since boot
// When a valid sentence last arrived. A receiver without a fix still sends
// them, so silence means its power, its wiring or the module itself: it was
// silent for two days in December 2026 and looked just like "no satellites".
#define GPS_SILENT_MS 3000
uint32_t gpsLastOkMs = 0;
bool gpsSilent = false;
uint8_t gpsNumSats;
char gpsDate[7];
float gpsHDOP;
float gpsAlt;
float gpsTime;
char gpsLatd[12];
char gpsLond[13];
float gpsSpeedKnots;             // as parsed from NMEA (RMC field is knots)
// Everything downstream of the parser works in mph: the CSV and the HUD.
// NOTE: this CHANGES the units of CSV field 7, which used to be knots. The
// MATLAB pipeline (Z:\Projects\DAQ\parse_tslDaq.m) parses that column
// positionally, so it will keep parsing but silently read mph as knots until it
// is updated.
#define KNOTS_TO_MPH 1.1507795f
float gpsHeading;
// Signed decimal degrees, alongside the raw NMEA strings. The legacy CSV/SD
// format keeps the DDMM.mmmm + hemisphere-letter form so the existing MATLAB
// and Excel pipelines still parse, but everything numeric should use these.
double gpsLatDeg = 0.0;
double gpsLonDeg = 0.0;
static bool newGpsData = false;
volatile bool stringGpsComplete = false;   // indicates if a gps msg has been fully received

// Definitions/Globals for the GPS-disciplined clock (1PPS on D22 / PB26)
#define GPS_PPS_PIN           22 // GPS module's 1PPS output
volatile uint32_t ppsMicros = 0;          // micros() captured at the most recent PPS rising edge
volatile bool ppsPending = false;         // set by the PPS ISR, cleared once paired with an NMEA time
uint32_t gpsUtcAnchorMicros = 0;          // micros() value of the PPS edge this anchor is keyed to
uint32_t gpsUtcAnchorSecOfDay = 0;        // whole-second UTC (seconds since 00:00:00) at that edge
bool gpsClockSynced = false;              // true once the first PPS/NMEA pair has been captured

// Definitions/Globals for HUD
uint8_t gpsSpeedMphHud;    
float lapMinute;
float lapSecond;
float lapTime;
uint16_t lapTimeHud;

// Definitions/Globals for IMU
#define MPU_INT_PIN           5 // Pin used for MPU-9150 Interrupt
#define AK8975_ADDR        0x0C // Magnetometer's actual I2C address on this part
#define MPU_ADDR           0x68
bool imuReady = false;  // set true once the IMU is configured and streaming
uint16_t imuFailCount = 0;      // consecutive failed reads
uint16_t imuRecoverCount = 0;   // how many times the bus has been un-wedged
uint32_t imuLastSampleMs = 0;   // last time a sample was actually read
// Bus health, on the heartbeat (imuErr=, imuGlitch=, imuJump=). A marginal
// connection shows as scattered failed reads that clear by themselves and as
// corrupted samples that read "successfully"; a part or firmware fault as
// clean runs ending in a hard failure. See imuEvent().
uint32_t imuReadErrs = 0;       // failed accel/gyro reads since boot (retry too)
uint32_t imuRetried = 0;        // refused transfers that the retry recovered
uint16_t imuGlitches = 0;       // failure runs that cleared without a recovery
uint32_t imuJumps = 0;          // samples with a physically impossible gyro jump
int16_t accel_lin[3];         // [x, y, z]            accel sensor measurements
int16_t ang_rate[3];         // [x, y, z]            accel sensor measurements
int16_t mag_vec[3];         // [x, y, z]            accel sensor measurements
MPU9150 mpu;
volatile bool mpuInterrupt = false;     // indicates whether MPU interrupt pin has gone high
volatile uint32_t mpuSampleMicros = 0;  // micros() at the DATA_RDY edge, not when the sample was read
float imuSampleUtc = -1.0;              // GPS-disciplined UTC (seconds-of-day) of the latest IMU sample, -1 if unsynced

// Definitions/Globals for Motor Control
#define QDEC_CHA_PIN          2 // SAM3X Quadrature Decoder channel A, only option
#define QDEC_CHB_PIN         13 // SAM3X Quadrature Decoder channel B, only option
#define QDEC_ROTIDX_PIN       3 // SAM3X rev counter
#define MOTOR_PPREV        64.0 // Pulses per rev incl both channels A and B of Quad Encoder
#define MOTOR_GEAR_RATIO     50 // 50:1 gearbox on motor
#define MOTOR_CTRL_PIN        7 // Connect to motor control PWM input signal
#define MOTOR_DIR_PIN         6 // Connect to motor direction input signal
#define MOTOR_CMD_IN          0 // Analog voltage reader 0
float motor_pps;
float motor_rpm;
const unsigned int mask_quad_A = digitalPinToBitMask(QDEC_CHA_PIN);
const unsigned int mask_quad_B = digitalPinToBitMask(QDEC_CHB_PIN);
uint32_t motorPos = 0;
uint32_t motorPos_Prev = 0;
uint32_t motorTime = 0;
uint32_t motorTime_Prev = 0;
int32_t delta_pos;
int32_t delta_time;
int16_t analogMotorCmd_in;


/* ----= Interrupt Functions =--- */
void imuDataReady() {
  // Timestamp in the ISR, at the DATA_RDY edge. The I2C read that follows can
  // be delayed by up to a full main-loop period, and attitude integration cares
  // when the sample was TAKEN, not when it was collected.
  mpuSampleMicros = micros();
  mpuInterrupt = true;
}

volatile uint32_t ppsCount = 0;   // diagnostic: is the 1PPS line actually pulsing?

void gpsPpsRise() {
  ppsMicros = micros();
  ppsPending = true;
  ppsCount++;
}

void freqFlag_main() {
  execute_main = true;
}

// When the telemetry timer last fired: the fill pump times its writes so the
// UART is empty again before the next live frame (see fillTxOk).
volatile uint32_t tlmTickUs = 0;

void freqFlag_tlm() {
  tlmTickUs = micros();
  execute_tlm = true;
}

void freqFlag_hud() {
  execute_hud = true;
}

static uint16_t crc16(const uint8_t* d, uint16_t n);   // defined with the SD transfer code

/* ----= GPS Methods =--- */
// Copies a null-terminated field into dest, bounded to destSize.
static void gpsCopyField(char* dest, size_t destSize, const char* src) {
  size_t len = strlen(src);
  if (len >= destSize) len = destSize - 1;
  memcpy(dest, src, len);
  dest[len] = '\0';
}

// NMEA checksum: XOR of everything between '$' and '*', compared with the two
// hex digits that follow. Without this, a sentence that lost its boundary -
// two sentences merged, or a truncated one - is parsed as if it were valid.
// That is exactly what produced the garbage in TLM004: fields like
// "12100$GPGGAE", and from them longitude +10445, altitude 5.4e6 and a speed of
// 3.4 million knots.
//
// A failed sentence only invalidates GPS. It must NOT suppress the telemetry
// frame: the IMU, encoder and RPM are independent of the GPS and are the
// reason the box is running at 40Hz in the first place.
static bool gpsChecksumValid(const char* msg) {
  if (msg == nullptr || msg[0] != '$') return false;
  uint8_t sum = 0;
  const char* p = msg + 1;
  while (*p && *p != '*') {
    sum ^= (uint8_t)*p++;
  }
  if (*p != '*') return false;              // no checksum present at all
  const char hi = p[1], lo = p[2];
  if (!isxdigit((int)hi) || !isxdigit((int)lo)) return false;
  char hex[3] = { hi, lo, '\0' };
  return sum == (uint8_t)strtoul(hex, nullptr, 16);
}

// NMEA gives DDMM.mmmm / DDDMM.mmmm plus a hemisphere letter; convert to the
// signed decimal degrees every downstream tool actually wants. Degrees are
// whatever precedes the last two whole-number digits, so integer-dividing by
// 100 handles both the 2-digit latitude and 3-digit longitude forms.
static double gpsNmeaToDegrees(const char* field, const char* dir) {
  if (field == nullptr || field[0] == '\0') return 0.0;
  double raw = atof(field);
  double deg = (double)((int)(raw / 100.0));
  double minutes = raw - (deg * 100.0);
  double result = deg + minutes / 60.0;
  if (dir != nullptr && (dir[0] == 'S' || dir[0] == 'W')) result = -result;
  return result;
}

// Comma/asterisk-delimited field split that keeps empty fields (unlike strtok,
// which collapses consecutive delimiters and would misalign fields whenever
// the GPS omits data, e.g. lat/lon are blank while gpsFixQual == 0).
static char* gpsNextField(char** cursor) {
  if (*cursor == nullptr) return nullptr;
  char* start = *cursor;
  char* p = start;
  while (*p != '\0' && *p != ',' && *p != '*') p++;
  if (*p == '\0') {
    *cursor = nullptr;
  } else {
    *p = '\0';
    *cursor = p + 1;
  }
  return start;
}

void readGpsSerial() {
  // do this as fast as possible, else the Venus GPS chip will overwrite msgs
  // preserved over loops, only accessible in this scope
  static boolean recvInProgress = false;
  static uint16_t ndx = 0;
  char startMarker = '$';
  char endMarker = '\n';
  char rc;

  // Pull data from serial port
  while (gpsRxTail != gpsRxHead && newGpsData == false) {
    rc = (char)gpsRx[gpsRxTail];
    gpsRxTail = (gpsRxTail + 1) & (GPS_RX_BYTES - 1);

    if (recvInProgress == true) {
      if (rc != endMarker) {
        if (ndx < numGpsChars - 1) {
          gpsMsg[ndx++] = rc;
        } else {
          Serial.println("GPS Read Overflow");
        }
      }
      else {
        gpsMsg[ndx] = '\0';
        recvInProgress = false;
        ndx = 0;
        newGpsData = true;
      }
    }
    else if (rc == startMarker) {
      ndx = 0;
      gpsMsg[ndx++] = rc;
      recvInProgress = true;
    }
  }
}

/* ----= SD Card Download =--- */
// Pulling logs off the card over the radio, so a session can be analysed without
// physically retrieving the card. Telemetry TX is paused for the duration of a
// transfer: the log lines are themselves '$' CSV records, so interleaving them
// with live telemetry would be ambiguous at the far end.
bool tlmPaused = false;
// Radio-only mute for a noise scan; see the QUIET command. 0 = not muted.
#define RADIO_QUIET_MAX_MS 15000UL
static uint32_t radioQuietUntilMs = 0;
static bool radioQuiet() {
  if (!radioQuietUntilMs) return false;
  if ((int32_t)(millis() - radioQuietUntilMs) >= 0) radioQuietUntilMs = 0;
  return radioQuietUntilMs != 0;
}

// Live radio rate, as a stride over the 40 Hz telemetry tick: a frame goes on
// the radio when tlmSeq is a multiple of radioStride. The SD log is untouched
// and keeps every tick. 10 Hz by default, which is the ground station's redraw
// rate anyway, and it leaves most of the link to backfill - the point being a
// track with walls, where the car is out of sight for stretches and the gaps
// have to be recovered in the short windows it is in sight. "RATE <hz>" picks
// 40, 20, 10 or 5; RAM only, so a reboot comes back at 10.
//
// Each frame carries the stride in its flags' high nibble (stride - 1), so the
// ground station knows a step of 4 in the sequence is not three lost frames.
// Stride 1 encodes as 0, which is exactly what firmware without this sent.
#define TLM_HZ                (1000000UL / TLM_LOOP_PERIOD)   // 40
#define RADIO_RATE_DEFAULT_HZ 10
static uint8_t radioStride = TLM_HZ / RADIO_RATE_DEFAULT_HZ;

// SD card SPI clock. The SD library's own default is 4 MHz (SPI_HALF_SPEED).
// The SAM3X makes SCK as 84 MHz / a whole divider, and the SPI library rounds
// a request DOWN to the next step: 21, 16.8, 14, 12, 10.5, 9.33, 8.4 MHz ...
// (asking for 8 gives 7.64). 21 MHz is the fastest step within the SD
// default-speed 25 MHz. Bench sweep 2026-12-17: every step from 4 to 21 MHz
// read a 75 s log back CRC-clean; backfill went 29 -> 33 frames/s at 8.4 MHz
// and no further above it (the library's byte-at-a-time SPI calls dominate).
// 12 MHz is the default: all of the gain, with margin below 21.
// "SDCLK <hz>" changes it for a test: RAM only, and it takes effect the next
// time the card is started (LOG 0 then LOG 1).
#define SD_SPI_HZ_DEFAULT 12000000UL
#define SD_SPI_HZ_MAX    21000000UL
static uint32_t sdSpiHz = SD_SPI_HZ_DEFAULT;
static bool sdBegin() {
  if (!SD.begin(sdSpiHz, SD_CS_PIN)) return false;
  SD.lazyWrites(true);          // see the log queue below
  return true;
}

/* ----= Log queue: the card never stalls the loop =--- */
// A card is allowed to stay busy after a write while it does its own
// housekeeping: the SD spec allows up to 250 ms. This SanDisk does it about
// once a minute (roughly every 450 kB): 120-135 ms per block, two or three
// blocks running. The library used to wait for that inside logFile.println(),
// and loop() lost the 40 Hz ticks behind it: no frame, no log line, no IMU
// sample, with seq carrying on so no gap check could see it (measured
// 2026-12-20: 0.2-0.4 s gone every minute).
//
// Now each line goes into this RAM queue, and logPump() moves it to the card
// one block-aligned 512-byte chunk at a time, only while the card says it is
// idle. With the library's lazy busy patch (third_party/SD, Sd2Card.h) a write
// returns as soon as the card has the data, so the loop never waits for the
// programming. During a housekeeping stall the card takes about one block per
// 130 ms against 7.4 kB/s coming in, so the queue grows by roughly 1.5 kB per
// episode; 8 kB is ample, and the heartbeat reports the peak (logQPeak).
//
// What can still wait: a write that crosses into a new cluster updates the
// FAT (several card commands in a row), and the other SD users
// (venue load, best-lap save, LIST/GET). The probe's [stall] lines say if one
// of them ever matters.
#define LOG_Q_BYTES 8192               // power of two
#define LOG_PUMP_BUDGET_US 2000UL      // per call, non-blocking mode
static uint8_t  logQ[LOG_Q_BYTES];
static uint32_t logQHead = 0, logQTail = 0;   // monotonic byte counts
static uint32_t logPos = 0;      // file offset the next queued byte will have
static uint32_t logQDropped = 0; // lines refused because the queue was full
static uint32_t logQPeak = 0;    // most bytes ever waiting

// True once the card is idle, polling for at most `us`; false if it is still
// busy then (housekeeping, which runs 100+ ms - not worth waiting out).
static bool sdIdleWithin(uint32_t us) {
  const uint32_t t0 = micros();
  while (SD.cardBusy()) {
    if ((uint32_t)(micros() - t0) >= us) return false;
  }
  return true;
}

static void logQueueReset(uint32_t filePos) {
  logQHead = logQTail = 0;
  logPos = filePos;
}

// Queues one line plus CRLF, as println() would have written it. Never
// blocks: a full queue drops the whole line and counts it.
static bool logQueueLine(const char* s) {
  const uint32_t n = strlen(s);
  if (n + 2 > LOG_Q_BYTES - (logQHead - logQTail)) {
    logQDropped++;
    return false;
  }
  for (uint32_t i = 0; i < n; i++) logQ[(logQHead++) & (LOG_Q_BYTES - 1)] = (uint8_t)s[i];
  logQ[(logQHead++) & (LOG_Q_BYTES - 1)] = '\r';
  logQ[(logQHead++) & (LOG_Q_BYTES - 1)] = '\n';
  logPos += n + 2;
  if (logQHead - logQTail > logQPeak) logQPeak = logQHead - logQTail;
  return true;
}

// Moves queued bytes to the card. Non-blocking (block == false): only whole
// chunks that end on a 512-byte boundary - SdFile writes those straight to
// the card without touching its one shared cache - and only while the card
// is idle; normally one block per call, since the card is busy for about a
// millisecond after each. Blocking (block == true): everything, partial last
// block included, waiting for the card as needed; for closing the file and
// for anything that must read the log back.
static void logPump(bool block) {
  static uint8_t chunk[512];
  if (!sdReady) return;
  const uint32_t t0 = micros();
  while (logQHead != logQTail) {
    const uint32_t have = logQHead - logQTail;
    const uint32_t at = logPos - have;            // file offset of the oldest byte
    uint32_t n = 512 - (at & 511);
    if (have < n) {
      if (!block) return;
      n = have;
    }
    if (!block && (SD.cardBusy() || (uint32_t)(micros() - t0) > LOG_PUMP_BUDGET_US))
      return;
    for (uint32_t i = 0; i < n; i++) chunk[i] = logQ[(logQTail + i) & (LOG_Q_BYTES - 1)];
    const size_t wrote = logFile.write(chunk, n);
    logQTail += n;   // a refused chunk is dropped, not retried: SdFile may have
                     // advanced part-way, and a retry would duplicate bytes
    // Check the write. write() returns 0 when the card refuses data - full,
    // pulled, or failing - and the old code ignored that, so the rig would
    // happily blink its telemetry LED for a whole session while recording
    // nothing. A DAQ that silently stops logging is worse than one that
    // stops: say so on both the USB port and the radio link.
    if (wrote != n) {
      if (++sdWriteFailures >= 5) {
        sdReady = false;
        logQueueReset(logPos);
        Serial.println(F("SD WRITE FAILED - logging stopped (card full?)"));
        Serial1.println(F("!ERR,SD write failed - logging stopped"));
        return;
      }
    } else {
      sdWriteFailures = 0;
    }
  }
}

// The periodic sync, one card write per call and only into an idle card. Done
// in one go (flush()) it was up to four writes, and the card starting its
// housekeeping after the first left the next waiting in the loop: 194-267 ms,
// about once in two hours (measured 2026-12-21).
static bool logSyncAsked = false;       // sync now rather than when it is due
static void logSync() {
  static bool active = false;
  if (!sdReady) { active = false; return; }
  if (!active && !logSyncAsked && millis() - sdLastFlushMillis < SD_FLUSH_PERIOD_MS) return;
  active = true;
  if (SD.cardBusy()) return;
  if (logFile.syncStep() == 1) return;    // more to write, on a later pass
  active = false;
  logSyncAsked = false;
  sdLastFlushMillis = millis();
}

// Everything queued onto the card and synced: before closing the log, before
// a download pauses logging. It waits for the card, so not for use while
// driving: the backfill has its own way (fillOpenStep).
static void logDrain() {
  logPump(true);
  if (sdReady) logFile.flush();
}

// Lists one directory. Directories are reported too, so the browser can walk
// into them: "!DIR,<name>" versus "!FILE,<name>,<size>".
static void sdListFiles(const char* path) {
  if (!sdReady && !sdBegin()) {
    Serial1.println(F("!ERR,no SD card"));
    return;
  }
  if (!path || !*path) path = "/";
  File dir = SD.open(path);
  if (!dir) {
    Serial1.print(F("!ERR,cannot open,"));
    Serial1.println(path);
    return;
  }
  if (!dir.isDirectory()) {
    dir.close();
    Serial1.print(F("!ERR,not a directory,"));
    Serial1.println(path);
    return;
  }
  Serial1.print(F("!FILES,"));
  Serial1.println(path);
  uint16_t n = 0;
  while (true) {
    File entry = dir.openNextFile();
    if (!entry) break;
    if (entry.isDirectory()) {
      Serial1.print(F("!DIR,"));
      Serial1.println(entry.name());
    } else {
      Serial1.print(F("!FILE,"));
      Serial1.print(entry.name());
      Serial1.print(',');
      Serial1.println(entry.size());
    }
    n++;
    entry.close();
  }
  dir.close();
  Serial1.print(F("!ENDFILES,"));
  Serial1.println(n);
}

// Rename/move by copy-then-delete.
//
// This SD library has no rename() and documents that only one file may be open
// at a time, so a copy has to reopen both ends for every chunk. That is fine for
// a log-sized file and absurd for a large one, hence the cap: refuse rather than
// silently tie the board up for an hour. (The real fix would be moving to SdFat
// v2, which has rename() and multiple open files - a bigger change that would
// touch the verified logging path.)
#define SD_COPY_MAX_BYTES 8000000UL
#define SD_COPY_CHUNK     1024      // renames only; 4096 was faster but RAM is short

static bool sdCopyFile(const char* src, const char* dst, uint32_t* whyTooBig) {
  File f = SD.open(src, FILE_READ);
  if (!f) return false;
  uint32_t size = f.size();
  f.close();
  if (size > SD_COPY_MAX_BYTES) {
    if (whyTooBig) *whyTooBig = size;
    return false;
  }
  if (SD.exists((char*)dst)) return false;

  static uint8_t cbuf[SD_COPY_CHUNK];
  uint32_t off = 0;
  while (off < size) {
    File in = SD.open(src, FILE_READ);
    if (!in) return false;
    if (!in.seek(off)) { in.close(); return false; }
    int n = in.read(cbuf, SD_COPY_CHUNK);
    in.close();
    if (n <= 0) return false;

    File out = SD.open(dst, FILE_WRITE);     // FILE_WRITE appends
    if (!out) return false;
    int w = out.write(cbuf, n);
    out.close();
    if (w != n) return false;
    off += n;
  }
  return true;
}

// Block transfer, NOT a straight stream.
//
// Streaming the file as fast as the UART would take it loses data: the XBee has
// no flow control on this wiring, so once the RF side falls behind its buffer
// overruns and bytes vanish mid-line. Measured: two downloads of the same
// 49 kB file came back byte-different, with holes punched through records.
//
// So the receiver pulls one block at a time and checks a CRC. That makes the
// transfer self-pacing (the sender never outruns the receiver, because it only
// speaks when asked) and detectable when it does go wrong.
// 1024 is the measured sweet spot, tested on hardware:
//   512  -> 0 retries, 1207 B/s
//   1024 -> 0 retries, 3508 B/s   (same MD5 as the 512 run)
//   2048 -> fails every time; the XBee's buffer overruns on a burst that large
//           and the CRC rejects every block, so the transfer never completes.
// Do not raise this without re-testing; the failure mode is a download that
// silently never finishes rather than an obvious error.
#define XFER_BLOCK 1024
File xferFile;
uint32_t xferSize = 0;
uint32_t xferLastMs = 0;
bool xferWasLogging = false;

// CRC-16/CCITT-FALSE, in a form that can be carried across calls. A track
// upload is 150 separate command lines and the only check worth having is one
// over the WHOLE payload - a per-line check cannot notice a line that never
// arrived, or two that arrived in the wrong order.
static uint16_t crc16_upd(uint16_t crc, const uint8_t* d, uint16_t n) {
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint16_t crc16(const uint8_t* d, uint16_t n) {
  return crc16_upd(0xFFFF, d, n);
}

static void sdEndTransfer() {
  if (xferFile) xferFile.close();
  xferSize = 0;
  tlmPaused = false;
  sdReady = xferWasLogging;
}

static void sdSendFile(const char* name) {
  if (!sdReady && !sdBegin()) {
    Serial1.println(F("!ERR,no SD card"));
    return;
  }
  // Queued lines onto the card BEFORE the file is opened: a handle takes the
  // size from the directory entry at open, and between syncs the queue writes
  // only whole blocks, so a download of the live log opened first stopped at
  // the last synced block boundary, mid-line (measured 2026-12-20).
  if (!tlmPaused) logDrain();
  if (!SD.exists((char*)name)) {
    Serial1.print(F("!ERR,no such file,"));
    Serial1.println(name);
    return;
  }
  if (xferFile) xferFile.close();
  xferFile = SD.open(name, FILE_READ);
  if (!xferFile) {
    Serial1.print(F("!ERR,cannot open,"));
    Serial1.println(name);
    return;
  }

  // Don't let the 40Hz writer interleave with the payload, and don't let the
  // logger append to the file being read.
  //
  // Only capture the logging state on a FRESH transfer. Capturing it
  // unconditionally meant a second GET arriving before DONE recorded
  // xferWasLogging = false (sdReady having already been cleared by the first),
  // and sdEndTransfer() then restored that false - silently killing logging
  // until the next reboot, with no error anywhere.
  if (!tlmPaused) {
    xferWasLogging = sdReady;    // (drained above, before the open)
  }
  sdReady = false;
  tlmPaused = true;
  xferSize = xferFile.size();
  xferLastMs = millis();

  Serial1.print(F("!BEGIN,"));
  Serial1.print(name);
  Serial1.print(',');
  Serial1.print(xferSize);
  Serial1.print(',');
  Serial1.println(XFER_BLOCK);
}

// "BLK <n>" -> "!BLK,<n>,<len>,<crc16>\n" followed by exactly <len> raw bytes.
static void sdSendBlock(uint32_t index) {
  if (!xferFile) {
    Serial1.println(F("!ERR,no transfer in progress"));
    return;
  }
  uint32_t off = index * (uint32_t)XFER_BLOCK;
  if (off >= xferSize) {
    Serial1.println(F("!ERR,block past end"));
    return;
  }
  if (!xferFile.seek(off)) {
    Serial1.println(F("!ERR,seek failed"));
    return;
  }
  static uint8_t buf[XFER_BLOCK];
  int n = xferFile.read(buf, XFER_BLOCK);
  if (n <= 0) {
    Serial1.println(F("!ERR,read failed"));
    return;
  }
  xferLastMs = millis();
  Serial1.print(F("!BLK,"));
  Serial1.print(index);
  Serial1.print(',');
  Serial1.print(n);
  Serial1.print(',');
  Serial1.println(crc16(buf, (uint16_t)n));
  Serial1.write(buf, n);
}

/* ----= SD Card Methods =--- */
// ---- Card layout --------------------------------------------------------
// Files are grouped by kind: the *.TRK venues and their *.REF reference laps in
// /TRACKS, CAL.TXT (and BEST.DAT, see refBoot) in /CONFIG, TLMnnn.CSV in /LOGS. A card
// root holding two hundred session logs plus the handful of files that decide
// how the car behaves is not something you can read at a glance, and deleting
// the wrong one of those is expensive.
//
// READS fall back to the card root; WRITES never do. So a card that predates
// the layout still boots and still finds its calibration and its venues, while
// anything new is filed correctly even on a card nobody has migrated. The
// alternative - refuse to run until the card is reorganised - would turn a
// formatted spare into a dead session.
#define DIR_TRACKS "/TRACKS"
#define DIR_CONFIG "/CONFIG"
#define DIR_LOGS   "/LOGS"

// Builds "<dir>/<name>". Shared scratch, which is safe because this card is
// read one file at a time by design - the SD library carries a single block
// cache and its own header says only one file may be open - so no caller can
// be holding a path across another's use of it. Pass "" for the card root.
static char sdPathBuf[32];
static char* sdIn(const char* dir, const char* name) {
  snprintf(sdPathBuf, sizeof(sdPathBuf), "%s/%s", dir, name);
  return sdPathBuf;
}

// For READING something that may predate the layout: the grouped path when it
// is there, else the bare name at the root.
static char* sdFound(const char* dir, const char* name) {
  snprintf(sdPathBuf, sizeof(sdPathBuf), "%s/%s", dir, name);
  if (SD.exists(sdPathBuf)) return sdPathBuf;
  snprintf(sdPathBuf, sizeof(sdPathBuf), "%s", name);
  return sdPathBuf;
}

// mkdir on a directory that already exists fails and that is the normal case,
// so the result is not worth checking.
static void sdMakeDirs(void) {
  SD.mkdir((char*)DIR_TRACKS);
  SD.mkdir((char*)DIR_CONFIG);
  SD.mkdir((char*)DIR_LOGS);
}

// Replace <dir>/<name>, falling back to the card root if the directory is not
// there and will not be made. FILE_WRITE appends, so the remove is what makes
// this a fresh file rather than a longer one.
static File sdCreate(const char* dir, const char* name) {
  SD.mkdir((char*)dir);
  SD.remove(sdIn(dir, name));
  File f = SD.open(sdIn(dir, name), FILE_WRITE);
  if (f) return f;
  SD.remove(sdIn("", name));
  return SD.open(sdIn("", name), FILE_WRITE);
}

// Delete both copies. A "clear" that left the root copy behind would be undone
// by the next boot, which reads with the same fallback.
static void sdForget(const char* dir, const char* name) {
  SD.remove(sdIn(dir, name));
  SD.remove(sdIn("", name));
}

// Opens a fresh "TLMnnn.CSV" for this power-up, numbered one past the HIGHEST
// existing log.
//
// It used to take the first unused number instead, which meant a deleted file's
// number got reused and a brand-new session could land in the middle of the
// list looking like an old one. That is genuinely confusing here because the
// card carries no usable timestamps - no dateTimeCallback is registered, so
// every file gets the SD library's default date - leaving the filename as the
// only ordering available. Continuing from the highest keeps newest == last.
// Defined with the backfill globals further down; a new log file invalidates
// every byte offset in the index.
void fillIndexReset();

static bool sdOpenNewLogFile() {
  uint16_t highest = 0;
  bool any = false;
  sdMakeDirs();

  // BOTH directories. The logs written before the layout existed are still at
  // the card root and their numbers are still taken, so scanning only /LOGS
  // would restart at TLM000 and file a brand-new session ahead of a year of
  // older ones in every listing - exactly the confusion the highest-plus-one
  // rule exists to prevent, and the card carries no usable timestamps to
  // settle it another way.
  const char* look[2] = {DIR_LOGS, "/"};
  for (uint8_t w = 0; w < 2; w++) {
    File dir = SD.open(look[w]);
    if (!dir) continue;
    while (true) {
      File entry = dir.openNextFile();
      if (!entry) break;
      if (!entry.isDirectory()) {
        const char* n = entry.name();          // 8.3 short name, e.g. TLM036.CSV
        if (strncasecmp(n, "TLM", 3) == 0 &&
            n[3] >= '0' && n[3] <= '9' &&
            n[4] >= '0' && n[4] <= '9' &&
            n[5] >= '0' && n[5] <= '9' &&
            strcasecmp(n + 6, ".CSV") == 0) {
          uint16_t v = (uint16_t)((n[3] - '0') * 100 +
                                  (n[4] - '0') * 10 +
                                  (n[5] - '0'));
          if (!any || v > highest) {
            highest = v;
            any = true;
          }
        }
      }
      entry.close();
    }
    dir.close();
  }

  // If neither directory could be read we fall back to scanning from zero,
  // which still avoids overwriting anything - SD.exists() skips what is there.
  for (uint16_t i = (any ? (uint16_t)(highest + 1) : 0); i < 1000; i++) {
    char nm[13];
    snprintf(nm, sizeof(nm), "TLM%03u.CSV", i);
    snprintf(sdLogFileName, sizeof(sdLogFileName), "%s/%s", DIR_LOGS, nm);
    if (SD.exists(sdLogFileName)) continue;
    logFile = SD.open(sdLogFileName, FILE_WRITE);
    if (!logFile) {
      // The card would not take /LOGS. Log to the root rather than not at all:
      // a session that quietly recorded nothing is the worst outcome here, the
      // same reason logging autostarts without being asked.
      snprintf(sdLogFileName, sizeof(sdLogFileName), "%s", nm);
      if (SD.exists(sdLogFileName)) continue;
      logFile = SD.open(sdLogFileName, FILE_WRITE);
    }
    if (logFile) {
      // A new file invalidates every offset in the backfill index.
      fillIndexReset();
      logQueueReset(logFile.size());
      // Search for free space here rather than in the first write, which
      // stalled the loop for 1.7-1.9 s just after boot. A failure shows up
      // as failed writes.
      logFile.reserveFirst();
      return true;
    }
  }
  return false;        // 1000 logs, or the highest is already TLM999.CSV
}

/* ----= IMU Methods =--- */
// Free a wedged I2C bus before Wire.begin().
//
// A soft reset (reflash, RESET button, bossac -R) restarts the SAM3X but leaves
// the MPU powered in whatever state it was in. If it was mid-transaction it can
// sit holding SDA low forever, and every subsequent transfer fails - WHO_AM_I
// reads 0x00, IMU configuration fails, and the channels stay zero until the
// board is physically power-cycled. That happened repeatedly during bring-up.
//
// The standard recovery: drive SCL manually for up to 9 clocks so the slave can
// finish its byte and release SDA, then issue a STOP. Returns true if the bus
// needed rescuing, which is worth logging.
#define I2C_SDA_PIN 20   // Arduino Due: Wire is on 20/21
#define I2C_SCL_PIN 21

static bool i2cBusRecover() {
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(I2C_SDA_PIN) == HIGH) return false;   // bus already free

  pinMode(I2C_SCL_PIN, OUTPUT);
  for (int i = 0; i < 9 && digitalRead(I2C_SDA_PIN) == LOW; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }

  // STOP condition: SDA rises while SCL is high
  pinMode(I2C_SDA_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  return true;
}

// The library's init path hardcoded the AK8975 magnetometer at I2C 0x0E, but on this
// MPU-9150 it is strapped at 0x0C (verified on hardware: WHO_AM_I reads 0x48
// at 0x0C, nothing answers at 0x0E, and I2C_MST_STATUS showed SLV0/SLV2 NACKs).
// Left alone, the MPU's aux-I2C master polls a dead address forever, so
// EXT_SENS_DATA and the mag channels stay zero. Re-point the slaves and do the
// AK8975 mode setup here.
static void mpuRepointMagnetometer() {
  uint8_t userCtrl = 0;
  uint8_t intCfg = 0;
  I2Cdev::readByte(MPU_ADDR, MPU9150_RA_USER_CTRL, &userCtrl);
  I2Cdev::readByte(MPU_ADDR, MPU9150_RA_INT_PIN_CFG, &intCfg);

  // Reach the AK8975 directly: aux master off, bypass on
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_USER_CTRL, userCtrl & ~0x20);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_INT_PIN_CFG, intCfg | 0x02);
  delay(10);
  I2Cdev::writeByte(AK8975_ADDR, 0x0A, 0x00); // power down
  delay(10);
  I2Cdev::writeByte(AK8975_ADDR, 0x0A, 0x01); // trigger a single measurement
  delay(10);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_INT_PIN_CFG, intCfg);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_USER_CTRL, userCtrl);
  delay(10);

  // SLV0 reads 10 bytes from the AK8975 starting at 0x01; 0xDA enables the
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV0_ADDR, 0x80 | AK8975_ADDR);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV0_REG,  0x01);
  // 0x9A = EN | GRP | LEN(10), with BYTE_SW (bit 6) CLEAR so the bytes arrive
  // in the AK8975's own little-endian order and the decode in the read loop is
  // unambiguous rather than depending on the grouping bit.
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV0_CTRL, 0x9A);
  // SLV2 re-arms single-measurement mode by writing CNTL each cycle
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV2_ADDR, AK8975_ADDR);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV2_REG,  0x0A);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV2_CTRL, 0x81);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV2_DO,   0x01);

  // The aux-I2C master must be switched on explicitly. This function restores
  // USER_CTRL to whatever it was on entry, with I2C_MST_EN clear, and the
  // library init path we no longer call used to be what enabled it. Without
  // this the slaves never run, EXT_SENS_DATA is never populated, and the
  // magnetometer reads a clean and convincing zero on every single sample.
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_MST_CTRL, 0x0D);  // 400 kHz aux
  mpu.setI2CMasterModeEnabled(true);

  // Slave transactions run on a divider off the sample rate, because the
  // AK8975 single-measurement cycle takes ~9 ms and cannot keep up with 200 Hz.
  //
  // Keep this divider SMALL. With I2C master mode on, DATA_RDY waits for the
  // external sensor data as well as the inertial data, so this paces the WHOLE
  // main loop, not just the magnetometer. Set to 19 it dragged telemetry from
  // 40 Hz down to 11 Hz. At 3 the slaves run at 200/4 = 50 Hz (about 13 Hz of
  // distinct magnetometer samples, the AK8975 conversion being the limit) and
  // 40 Hz telemetry is unaffected.
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_SLV4_CTRL, 0x03);
  I2Cdev::writeByte(MPU_ADDR, MPU9150_RA_I2C_MST_DELAY_CTRL, 0x05);  // SLV0+SLV2
  delay(20);
}

static void softI2cTake();
// A failed recovery is retried with a growing wait, rather than leaving the
// IMU off for the rest of the session as it used to. 0 = none pending.
static uint32_t imuRetryAtMs = 0;
static uint32_t imuRetryWaitMs = 0;

// Re-establish the IMU after the I2C bus has been found wedged mid-session.
//
// The bus on pins 20/21 has a history of latching SDA low when the SAM3X soft
// resets while the MPU's aux-I2C master is mid-transaction with the AK8975.
// i2cBusRecover() clears that at boot, but a wedge that happens DURING a
// session had no recovery at all: the reads simply fail, the IMU channels
// freeze at their last values, and telemetry carries on streaming them at full
// rate. The result looks like perfectly healthy data that never changes, which
// is the worst possible failure mode - it is invisible.
static bool imuRecover() {
  detachInterrupt(digitalPinToInterrupt(MPU_INT_PIN));
  imuReady = false;
  bool wasWedged = i2cBusRecover();
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) {
    softI2cTake();                        // leave the pins to the software reads
    return false;
  }
  mpu.setFullScaleGyroRange(IMU_GYRO_FS);
  mpu.setFullScaleAccelRange(IMU_ACCEL_FS);
  mpu.setDLPFMode(3);
  mpu.setRate(4);
  mpu.setSleepEnabled(false);
  mpuRepointMagnetometer();
  mpu.setIntEnabled(0x01);
  softI2cTake();                          // run-time reads in software again
  attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), imuDataReady, RISING);
  imuReady = true;
  Serial.print(F("IMU recovered"));
  Serial.println(wasWedged ? F(" (bus was wedged)") : F(""));
  return true;
}

// SDA (bit 0) and SCL (bit 1) as the pins actually sit, read from the PIO
// even while the TWI peripheral owns them. Idle is 3; SDA held low is 2.
static uint8_t i2cPins() {
  const PinDescription& sda = g_APinDescription[I2C_SDA_PIN];
  const PinDescription& scl = g_APinDescription[I2C_SCL_PIN];
  return ((sda.pPort->PIO_PDSR & sda.ulPin) ? 1 : 0) |
         ((scl.pPort->PIO_PDSR & scl.ulPin) ? 2 : 0);
}

// ---- Software I2C for the MPU's run-time reads ----
//
// The run-time reads drive pins 20/21 directly (open-drain outputs, the board's
// 1.5 kOhm pull-ups doing the rest) instead of going through Wire and the
// SAM3X TWI controller. Through Wire the MPU was left holding SDA mid-byte 5-11
// times an hour; bit-banged, an hour ran with none. The MPU still refuses about
// 7 transfers an hour (NACK), which here costs one retry. Which step inside
// Wire or the controller turned a refusal into a wedge has not been traced.
//
// Configuration (setup, recovery) still goes through Wire and the
// MPU9150 library; softI2cTake() moves the pins back to software afterwards.
#define SOFT_I2C_HALF_US  5        // 100 kHz, the same clock the TWI used
static Pio*     sPio = nullptr;
static uint32_t sSda = 0, sScl = 0;
static bool     sStuck = false;    // SCL never came back high (clock held)

static void softI2cTake() {
  const PinDescription& sda = g_APinDescription[I2C_SDA_PIN];
  const PinDescription& scl = g_APinDescription[I2C_SCL_PIN];
  sPio = sda.pPort;                       // both on PIOB
  sSda = sda.ulPin;
  sScl = scl.ulPin;
  sPio->PIO_CODR = sSda | sScl;           // the latch is low: enabling = pulling low
  sPio->PIO_ODR  = sSda | sScl;           // released; the pull-ups hold them high
  sPio->PIO_PER  = sSda | sScl;           // PIO, not the TWI peripheral
}

static inline void sHalf()  { delayMicroseconds(SOFT_I2C_HALF_US); }
static inline void sSdaLow() { sPio->PIO_OER = sSda; }
static inline void sSdaRel() { sPio->PIO_ODR = sSda; }
static inline void sSclLow() { sPio->PIO_OER = sScl; }
static inline bool sSdaIn()  { return sPio->PIO_PDSR & sSda; }
static inline void sSclRel() {
  sPio->PIO_ODR = sScl;
  if (sStuck) return;                     // already timed out: wait only once
  const uint32_t t = micros();
  while (!(sPio->PIO_PDSR & sScl))        // clock stretching, or a held clock
    if (micros() - t > 1000) { sStuck = true; return; }
}

static bool sStart() {
  if (!sSdaIn() || !(sPio->PIO_PDSR & sScl)) return false;   // bus not idle
  sSdaLow(); sHalf(); sSclLow(); sHalf();
  return true;
}
static void sRestart() {
  sSdaRel(); sHalf(); sSclRel(); sHalf(); sSdaLow(); sHalf(); sSclLow(); sHalf();
}
static void sStop() {
  sSdaLow(); sHalf(); sSclRel(); sHalf(); sSdaRel(); sHalf();
}
static bool sWrite(uint8_t b) {           // true = ACKed
  for (uint8_t i = 0; i < 8; i++, b <<= 1) {
    if (b & 0x80) sSdaRel(); else sSdaLow();
    sHalf(); sSclRel(); sHalf(); sSclLow();
  }
  sSdaRel(); sHalf(); sSclRel(); sHalf();
  const bool ack = !sSdaIn();
  sSclLow();
  return ack;
}
static uint8_t sRead(bool ack) {
  uint8_t b = 0;
  sSdaRel();
  for (uint8_t i = 0; i < 8; i++) {
    sHalf(); sSclRel(); sHalf();
    b = (uint8_t)((b << 1) | (sSdaIn() ? 1 : 0));
    sSclLow();
  }
  if (ack) sSdaLow(); else sSdaRel();
  sHalf(); sSclRel(); sHalf(); sSclLow();
  sSdaRel();
  return b;
}

// n on success; otherwise -1 bus not idle at START, -2 SCL held low,
// -3 address NACKed, -4 register NACKed, -5 read address NACKed.
static int8_t softI2cRead(uint8_t addr, uint8_t reg, uint8_t n, uint8_t* buf) {
  sStuck = false;
  if (!sStart()) return -1;
  int8_t rc = 0;
  if (!sWrite((uint8_t)(addr << 1))) rc = -3;
  else if (!sWrite(reg)) rc = -4;
  else {
    sRestart();
    if (!sWrite((uint8_t)((addr << 1) | 1))) rc = -5;
    else for (uint8_t i = 0; i < n; i++) buf[i] = sRead(i + 1 < n);
  }
  sStop();
  if (sStuck) rc = -2;
  return rc ? rc : (int8_t)n;
}

// The MPU's run-time register reads. A refused transfer is ended with a STOP
// and tried once more; a second failure returns the first one's code. A held
// SDA makes the retry fail at START, leaving the caller to free the bus.
static int8_t imuReadRegs(uint8_t reg, uint8_t n, uint8_t* buf) {
  const int8_t rc = softI2cRead(MPU_ADDR, reg, n, buf);
  if (rc == (int8_t)n) return rc;
  if (softI2cRead(MPU_ADDR, reg, n, buf) != (int8_t)n) return rc;
  imuRetried++;
  return (int8_t)n;
}

// The first failed read of the current run of failures, for imuEvent().
static uint32_t imuEpMs = 0;
static int8_t   imuEpGot = 0;
static uint8_t  imuEpPins = 3;

// One wedge, diagnosed and recovered, logged on the USB port as [imu] lines.
// The state is read BEFORE recovery touches anything: the pins say whether a
// device is holding the bus, and
// PWR_MGMT_1 whether the MPU reset itself - it powers up asleep (0x40), so a
// brown-out or a supply that broke contact shows as SLEEP set and DATA_RDY
// stopped, with the bus itself fine.
static uint16_t imuLightRecovers = 0;   // bus freed, MPU configuration intact

static void imuEvent(const __FlashStringHelper* why) {
  const uint32_t t0 = millis();
  const uint8_t pins = i2cPins();
  // Every wedge seen when these reads went through Wire (2026-12-21) was the
  // MPU holding SDA low mid-byte (pins=2), with every register read failing
  // until the bus was clocked free. So free the bus FIRST, then probe: the
  // registers then say whether the MPU kept its configuration (it was only
  // stuck on the bus) or reset (a power event).
  bool freed = false;
  if (!(pins & 1)) {
    freed = i2cBusRecover();
    softI2cTake();
  }
  uint8_t who = 0, pwr = 0, ien = 0;
  const int8_t nw = imuReadRegs(MPU9150_RA_WHO_AM_I, 1, &who);
  const int8_t np = imuReadRegs(MPU9150_RA_PWR_MGMT_1, 1, &pwr);
  const int8_t ni = imuReadRegs(MPU9150_RA_INT_ENABLE, 1, &ien);
  const uint32_t tProbe = millis() - t0;
  const bool intact = (nw == 1 && who == MPU_ADDR && np == 1 && !(pwr & 0x40) &&
                       ni == 1 && ien == 0x01);
  Serial.print(F("[imu] event "));
  Serial.print(why);
  Serial.print(F(" #"));
  Serial.print(imuRecoverCount);
  Serial.print(F(" up="));
  Serial.print(t0);
  Serial.print(F(" sinceOk="));
  Serial.print(imuLastSampleMs ? (long)(t0 - imuLastSampleMs) : -1L);
  Serial.print(F(" errs="));
  Serial.print(imuReadErrs);
  Serial.print(F(" | first fail: "));
  if (imuEpMs) {
    Serial.print(t0 - imuEpMs);
    Serial.print(F(" ms ago got="));
    Serial.print(imuEpGot);
    Serial.print(F(" pins="));
    Serial.print(imuEpPins);
  } else {
    Serial.print(F("none"));
  }
  Serial.print(F(" | now pins="));
  Serial.print(pins);
  Serial.print(F(" who="));
  if (nw == 1) Serial.print(who, HEX); else Serial.print('-');
  Serial.print(F(" pwr="));
  if (np == 1) Serial.print(pwr, HEX); else Serial.print('-');
  Serial.print(F(" ien="));
  if (ni == 1) Serial.print(ien, HEX); else Serial.print('-');
  Serial.print(F(" freed="));
  Serial.print(freed ? 1 : 0);
  Serial.print(F(" probe="));
  Serial.print(tProbe);
  Serial.println(F("ms"));

  // Configuration intact and the interrupt still attached: freeing the bus
  // was the whole repair. Otherwise the full re-initialisation (~70 ms).
  const uint32_t t1 = millis();
  const bool light = intact && imuReady;
  const bool ok = light ? true : imuRecover();
  if (light) imuLightRecovers++;
  Serial.print(F("[imu] recover "));
  Serial.print(ok ? (light ? F("ok (bus only)") : F("ok (full)")) : F("FAILED"));
  Serial.print(F(" in "));
  Serial.print(millis() - t1);
  Serial.print(F(" ms, pins="));
  Serial.println(i2cPins());
  imuEpMs = 0;
  imuFailCount = 0;
  if (ok) {
    imuRetryAtMs = 0;
    imuRetryWaitMs = 0;
  } else {
    imuRetryWaitMs = imuRetryWaitMs ? imuRetryWaitMs * 2 : 1000;
    if (imuRetryWaitMs > 30000) imuRetryWaitMs = 30000;
    imuRetryAtMs = millis() + imuRetryWaitMs;
    if (imuRetryAtMs == 0) imuRetryAtMs = 1;
  }
}

/* ----= GPS-Disciplined Clock Methods =--- */
// Pairs the most recent unconsumed PPS edge with the UTC second it marks, taken
// from the NMEA sentence that followed it.
//
// The PPS edge always falls exactly on a second boundary, so the only job is to
// decide WHICH second. Truncating the sentence HHMMSS to get it - which this did
// originally - silently assumes a 1 Hz fix rate, where the sentence after the
// edge can only belong to the new second. This module runs at 20 Hz, so fix
// epochs land all across the second (.855, .906, .957, .008 ...) and the
// sentence parsed just after an edge usually still carries the PREVIOUS second;
// truncating then anchors second N-1 to the edge at N.000, a full second out.
//
// Measured on the testbed log: imuSampleUtc ran 0.791 s behind the NMEA fix
// time, sd 0.015 over 21860 samples - the average of the anchors that were right
// and the ~79% that were a whole second low. An independent cross-correlation
// (gyro yaw rate against GPS heading rate) put the same offset at -0.800 s.
//
// So use the fraction instead of discarding it, and round to the nearest second.
// A stamp of (N-1).855 against an edge at N.000 rounds to N, which is right, and
// so does N.008. Stamps near mid-second are genuinely ambiguous, so they are
// skipped rather than guessed; the clock re-anchors every second, so dropping a
// few costs nothing.
static void gpsSyncClock(const char* rawTimeField) {
  if (!ppsPending || strlen(rawTimeField) < 6) return;

  char hh[3] = { rawTimeField[0], rawTimeField[1], '\0' };
  char mm[3] = { rawTimeField[2], rawTimeField[3], '\0' };
  char ss[3] = { rawTimeField[4], rawTimeField[5], '\0' };
  uint32_t utcSecOfDay = (uint32_t)strtol(hh, nullptr, 10) * 3600UL
                       + (uint32_t)strtol(mm, nullptr, 10) * 60UL
                       + (uint32_t)strtol(ss, nullptr, 10);

  // Sub-second part, taken digit by digit from after the '.' so the whole field
  // still never goes through a float parse - which was the original reason for
  // discarding it.
  float frac = 0.0f;
  const char* dot = strchr(rawTimeField, '.');
  if (dot) {
    float place = 0.1f;
    for (const char* c = dot + 1; *c >= '0' && *c <= '9'; c++) {
      frac += (*c - '0') * place;
      place *= 0.1f;
    }
  }

  // Round to the nearest second, and skip the ambiguous middle of the second.
  if (frac > 0.25f && frac < 0.75f) return;
  if (frac >= 0.75f) utcSecOfDay += 1UL;
  if (utcSecOfDay >= 86400UL) utcSecOfDay -= 86400UL;    // midnight rollover

  noInterrupts();
  uint32_t capturedPpsMicros = ppsMicros;
  ppsPending = false;
  interrupts();

  gpsUtcAnchorMicros = capturedPpsMicros;
  gpsUtcAnchorSecOfDay = utcSecOfDay;
  gpsClockSynced = true;
}

static float gpsDisciplinedUtc(uint32_t atMicros);   // defined just below

// Unix epoch milliseconds, which is what the RaceCapture app's Utc channel
// expects (not time since boot). Built from the NMEA date (DDMMYY) plus the
// PPS-disciplined seconds-of-day. Returns 0 until both a date and a PPS sync
// are available, which the app treats as "no time yet".
static double gpsUnixTimeMs() {
  if (!gpsClockSynced || strlen(gpsDate) < 6) return 0.0;

  char buf[3] = {0, 0, 0};
  buf[0] = gpsDate[0]; buf[1] = gpsDate[1];
  int day = atoi(buf);
  buf[0] = gpsDate[2]; buf[1] = gpsDate[3];
  int month = atoi(buf);
  buf[0] = gpsDate[4]; buf[1] = gpsDate[5];
  int year = 2000 + atoi(buf);
  if (day < 1 || month < 1 || month > 12) return 0.0;

  // Days since 1970-01-01 (civil-from-days, Howard Hinnant's algorithm)
  int y = year - (month <= 2 ? 1 : 0);
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = (long)era * 146097 + (long)doe - 719468;

  double secOfDay = gpsDisciplinedUtc(micros());
  if (secOfDay < 0) return 0.0;
  return ((double)days * 86400.0 + secOfDay) * 1000.0;
}

// Converts a micros() timestamp to GPS-disciplined UTC seconds-of-day by
// linear extrapolation from the latest PPS anchor (re-anchored every second,
// so drift never accumulates beyond one second's worth of oscillator error).
// Returns -1.0 if the clock hasn't been synced to GPS yet.
static float gpsDisciplinedUtc(uint32_t atMicros) {
  if (!gpsClockSynced) return -1.0f;
  int32_t deltaMicros = (int32_t)(atMicros - gpsUtcAnchorMicros); // unsigned subtraction handles micros() rollover
  return (float)gpsUtcAnchorSecOfDay + (float)deltaMicros / 1000000.0f;
}



/* ----= Binary telemetry =--- */
// ASCII costs 132 B/frame measured on a real session; the same data packed is
// 65, and only sending channels that CHANGED drops a typical frame to ~38 even
// with the car-health channels still to come. At 40 Hz that is 5.2 kB/s -> 1.5
// kB/s on a link that sustains about 9, which is what buys room for more
// channels and for backfill to catch up quickly.
//
// It does NOT improve RF link margin - transmit power, antennas and path loss
// are unchanged, so the car reaches exactly as far. What it buys is headroom
// and half the airtime per frame.
//
// Set TLM_BINARY 0 to fall back to the ASCII line, which stays byte-identical
// to what it was. Keep that working: it is the only human-readable view of the
// stream, and the SD log and every existing tool still use it.
#define TLM_BINARY 1

#define BIN_SYNC0 0xA5
#define BIN_SYNC1 0x5A
#define BIN_FLAG_REPLAY 0x01      // frame replayed from the log, not live
#define BIN_FLAG_KEY    0x02      // keyframe: every channel present
#define BIN_FLAG_STRIDE_SHIFT 4   // high nibble: radio stride - 1 (see radioStride)

// Channel types. The scale is applied by the receiver: value_eng = raw / scale.
#define CT_U8   0
#define CT_I16  1
#define CT_U16  2
#define CT_I32  3
#define CT_U32  4

struct BinChannel {
  const char* name;
  uint8_t     type;
  float       scale;
  const char* unit;
};

// THE schema. Transmitted on request, so the ground station never hardcodes a
// copy that can drift out of step with this one - with a channel list that is
// about to grow, a stale scale factor would silently plot wrong numbers.
// Append new channels at the END; ids are positional and stored in logs.
static const BinChannel BIN_CHANNELS[] = {
  {"gpsTime",      CT_U32,    1000.0f, "s"},      // 0  seconds of day
  {"imuSampleUtc", CT_U32,    1000.0f, "s"},      // 1
  {"latitude",     CT_I32, 10000000.0f, "deg"},   // 2
  {"longitude",    CT_I32, 10000000.0f, "deg"},   // 3
  {"altitude",     CT_I16,       1.0f, "m"},      // 4
  {"speedMph",     CT_U16,     100.0f, "mph"},    // 5
  {"heading",      CT_U16,      10.0f, "deg"},    // 6
  {"accelX",       CT_I16,       1.0f, "counts"}, // 7
  {"accelY",       CT_I16,       1.0f, "counts"}, // 8
  {"accelZ",       CT_I16,       1.0f, "counts"}, // 9
  {"gyroX",        CT_I16,       1.0f, "counts"}, // 10
  {"gyroY",        CT_I16,       1.0f, "counts"}, // 11
  {"gyroZ",        CT_I16,       1.0f, "counts"}, // 12
  {"magX",         CT_I16,       1.0f, "counts"}, // 13
  {"magY",         CT_I16,       1.0f, "counts"}, // 14
  {"magZ",         CT_I16,       1.0f, "counts"}, // 15
  {"encoder",      CT_U32,       1.0f, "counts"}, // 16
  {"analogIn",     CT_U16,       1.0f, "counts"}, // 17
  {"fixQual",      CT_U8,        1.0f, ""},       // 18
  {"numSats",      CT_U8,        1.0f, ""},       // 19
  {"lapCount",     CT_U16,       1.0f, ""},       // 20
  {"raceFlag",     CT_U8,        1.0f, ""},       // 21  'G'/'Y'/'R'
  {"pitRequested", CT_U8,        1.0f, ""},       // 22
  // --- car health, wired later; declared now so ids never shift ---
  {"throttlePos",  CT_U16,     100.0f, "%"},      // 23
  {"brakePress",   CT_U16,      10.0f, "psi"},    // 24
  {"engineRPM",    CT_U16,       1.0f, "rpm"},    // 25
  {"oilTemp",      CT_I16,      10.0f, "C"},      // 26
  {"waterTemp",    CT_I16,      10.0f, "C"},      // 27
  {"oilPress",     CT_U16,      10.0f, "psi"},    // 28
  {"fuelLevel",    CT_U16,     100.0f, "%"},      // 29
  {"fuelFlow",     CT_U16,     100.0f, "l/h"},    // 30
  // --- lap timing, computed on the car ---
  {"trackId",      CT_U8,        1.0f, ""},       // 31  index into TRACKS
  {"lapDist",      CT_U32,      10.0f, "m"},      // 32  distance into this lap
  {"lapElapsed",   CT_U32,     1000.0f, "s"},     // 33  time into this lap
  {"deltaBest",    CT_I32,     1000.0f, "s"},     // 34  + is slower than best
  {"predictedLap", CT_U32,     1000.0f, "s"},     // 35  projected finish time
  {"bestLap",      CT_U32,     1000.0f, "s"},     // 36  the lap being compared to
  {"pitSpeed",     CT_U8,        1.0f, "mph"},    // 37  pit lane limit
  // --- fused estimator output, computed on the car (estimator.md section 5) ---
  // Scales are chosen against the FULL SCALE of each quantity, not rounded to
  // a pretty number: the rates must reach +-500 deg/s because that is the
  // gyro's range, and 100 would clip at 327. Resolution still lands at 0.02
  // deg/s, half the measured 0.041 deg/s gyro noise.
  {"fusedLat",     CT_I32, 10000000.0f, "deg"},   // 38
  {"fusedLon",     CT_I32, 10000000.0f, "deg"},   // 39
  {"fusedAlt",     CT_I16,      10.0f, "m"},      // 40  GPS-only, see below
  {"fusedSpeed",   CT_U16,     100.0f, "mph"},    // 41
  {"fusedAccLong", CT_I16,     500.0f, "m/s2"},   // 42  +X, forward positive
  {"fusedAccLat",  CT_I16,     500.0f, "m/s2"},   // 43  +Y, LEFT positive
  {"fusedRollRate",  CT_I16,    50.0f, "deg/s"},  // 44  about +X
  {"fusedPitchRate", CT_I16,    50.0f, "deg/s"},  // 45  about +Y, nose-down +
  {"fusedYawRate",   CT_I16,    50.0f, "deg/s"},  // 46  about +Z, left-turn +
  // --- what the HUD shows and no channel above carries, for the phone ---
  // Phone only (PHONE_MASK): not on the radio, in backfill or in the log.
  {"lastLap",      CT_U32,    1000.0f, "s"},      // 47  0 = no lap yet
  {"deltaValid",   CT_U8,        1.0f, ""},       // 48  1 = deltaBest means something
  {"calHold",      CT_U8,        1.0f, ""},       // 49  hold still: 8..1 left, 0 = done
  {"accelWait",    CT_U8,        1.0f, "%"},      // 50  to go before the accel is used
};
#define BIN_CHANNEL_COUNT (sizeof(BIN_CHANNELS)/sizeof(BIN_CHANNELS[0]))

// Which channels go on the RADIO. Everything stays in the schema (ids are
// positional) and everything stays in the SD log; this only decides what is
// worth airtime. Dropped: what nothing on the live tab reads, and the raw
// sensor counts the fused channels already carry in engineering units -
//   gpsTime, imuSampleUtc   the X axis is the frame header's uptime
//   altitude                fusedAlt is the same GPS altitude
//   accel/gyro X/Y/Z        fusedAcc* and fused*Rate replace them live
//   mag X/Y/Z               nothing uses the magnetometer
//   encoder, analogIn       bench signals, not used on track
//   23..30 car health       not wired; only ever cost keyframe bytes
// The ground station is told the mask in the schema (!RADIOMASK) and greys
// these out in its channel list; the full set is in the log on the card.
#define RADIO_BIT(i) (1ULL << (i))
static const uint64_t RADIO_DROP =
    RADIO_BIT(0) | RADIO_BIT(1) | RADIO_BIT(4) |
    RADIO_BIT(7) | RADIO_BIT(8) | RADIO_BIT(9) |          // accel
    RADIO_BIT(10) | RADIO_BIT(11) | RADIO_BIT(12) |       // gyro
    RADIO_BIT(13) | RADIO_BIT(14) | RADIO_BIT(15) |       // mag
    RADIO_BIT(16) | RADIO_BIT(17) |                       // encoder, analogIn
    RADIO_BIT(23) | RADIO_BIT(24) | RADIO_BIT(25) | RADIO_BIT(26) |
    RADIO_BIT(27) | RADIO_BIT(28) | RADIO_BIT(29) | RADIO_BIT(30) |
    RADIO_BIT(47) | RADIO_BIT(48) | RADIO_BIT(49) | RADIO_BIT(50);  // phone only
static const uint64_t RADIO_MASK =
    ((BIN_CHANNEL_COUNT >= 64) ? ~0ULL : (RADIO_BIT(BIN_CHANNEL_COUNT) - 1))
    & ~RADIO_DROP;
// The phone replaces the HUD, so it also gets what only the HUD showed.
static const uint64_t PHONE_MASK = RADIO_MASK |
    RADIO_BIT(47) | RADIO_BIT(48) | RADIO_BIT(49) | RADIO_BIT(50);
#define PHONE_STRIDE 4                 // 10 Hz, whatever RATE the radio is on

// One listener's live stream: its channels, and what it was last sent.
struct BinLink {
  uint64_t mask;
  uint32_t prev[BIN_CHANNEL_COUNT];    // last transmitted raw value
  bool     prevValid;                  // false = send a keyframe next
  uint32_t keyframeMs;
};
static BinLink radioLink = {RADIO_MASK, {0}, false, 0};
#if TLM_MIRROR3
static BinLink phoneLink = {PHONE_MASK, {0}, false, 0};
#endif

static uint8_t binWidth(uint8_t type) {
  switch (type) {
    case CT_U8:  return 1;
    case CT_I16:
    case CT_U16: return 2;
    default:     return 4;
  }
}

// "SCHEMA" -> one line per channel, so the ground station can decode frames
// without being compiled against this table.
static void binSendSchemaTo(Print& p, uint64_t mask) {
  p.print(F("!SCHEMA,"));
  p.println(BIN_CHANNEL_COUNT);
  for (uint8_t i = 0; i < BIN_CHANNEL_COUNT; i++) {
    p.print(F("!CH,"));
    p.print(i);
    p.print(',');
    p.print(BIN_CHANNELS[i].name);
    p.print(',');
    p.print(BIN_CHANNELS[i].type);
    p.print(',');
    p.print(BIN_CHANNELS[i].scale, 4);
    p.print(',');
    p.println(BIN_CHANNELS[i].unit);
  }
  // Channels actually sent on this link, as 16 hex digits (bit i = id i).
  // Inside the schema block so it arrives with the table it describes; a
  // ground station that does not know the line ignores it.
  char hex[17];
  snprintf(hex, sizeof(hex), "%08lX%08lX", (unsigned long)(mask >> 32),
           (unsigned long)(mask & 0xFFFFFFFFULL));
  p.print(F("!RADIOMASK,"));
  p.println(hex);
  p.println(F("!ENDSCHEMA"));
}

// Reply to the requester, never broadcast. Each link asks for its own copy:
// the radio through handleSketchCommand(), the phone through
// handlePhoneCommand(). The table is ~1.9 kB of ASCII, which at 115200 spins
// the main loop for ~165 ms, so sending it to a port that did not ask would
// double that stall for nothing.

static void binPut(uint8_t* buf, uint16_t* n, uint8_t type, uint32_t v) {
  uint8_t w = binWidth(type);
  for (uint8_t b = 0; b < w; b++) buf[(*n)++] = (uint8_t)(v >> (8 * b));
}

// Assembles and sends one frame. Only channels whose raw value changed are
// included, except on a keyframe - without those, a ground station that
// connects mid-session would never learn a slow channel (a temperature, the
// flag state) because it simply never changes again.
// One frame onto one port: sync, body, CRC. Taking the port as a Print& is what
// keeps the XBee copy and the ESP32 copy from drifting apart - the framing is
// written once and both ports are fed from it.
static inline void binWriteWire(Print& p, const uint8_t* b, uint16_t n,
                                uint16_t c) {
  p.write(BIN_SYNC0);
  p.write(BIN_SYNC1);
  p.write(b, n);
  p.write((uint8_t)(c & 0xFF));
  p.write((uint8_t)(c >> 8));
}

// Body of one frame (length byte .. last payload byte) for the channels in
// `bitmap`. Shared by the live sender and backfill, so the two cannot drift.
static uint16_t binEncode(uint8_t* buf, const uint32_t* raw, uint64_t bitmap,
                          uint32_t seq, uint32_t uptimeMs, uint8_t flags) {
  uint16_t n = 0;
  buf[n++] = 0;                     // length, filled in below
  buf[n++] = flags;
  binPut(buf, &n, CT_U32, seq);
  binPut(buf, &n, CT_U32, uptimeMs);
  binPut(buf, &n, CT_U32, (uint32_t)(bitmap & 0xFFFFFFFFULL));
  binPut(buf, &n, CT_U32, (uint32_t)(bitmap >> 32));
  for (uint8_t i = 0; i < BIN_CHANNEL_COUNT && i < 64; i++) {
    if (bitmap & (1ULL << i)) binPut(buf, &n, BIN_CHANNELS[i].type, raw[i]);
  }
  buf[0] = (uint8_t)(n - 1);        // payload length, excluding the length byte
  return n;
}

static void binSendFrame(Print& p, BinLink& link, uint8_t stride,
                         const uint32_t* raw, uint32_t seq, uint32_t uptimeMs) {
  static uint8_t buf[256];

  uint8_t flags = (uint8_t)((stride - 1) << BIN_FLAG_STRIDE_SHIFT);
  bool keyframe = (!link.prevValid) || (millis() - link.keyframeMs >= 1000);
  if (keyframe) {
    link.keyframeMs = millis();
    flags |= BIN_FLAG_KEY;
  }

  // 64-bit bitmap. 32 was already 31/32 full before lap timing added five more
  // channels, and the car-health list is still to be wired - running out would
  // mean a protocol change at the worst possible moment. Only this link's:
  // a "keyframe" is every channel the link carries, not every one logged.
  uint64_t bitmap = 0;
  for (uint8_t i = 0; i < BIN_CHANNEL_COUNT && i < 64; i++) {
    if (keyframe || raw[i] != link.prev[i]) bitmap |= (1ULL << i);
  }
  bitmap &= link.mask;
  for (uint8_t i = 0; i < BIN_CHANNEL_COUNT && i < 64; i++) {
    if (bitmap & (1ULL << i)) link.prev[i] = raw[i];
  }
  link.prevValid = true;

  uint16_t n = binEncode(buf, raw, bitmap, seq, uptimeMs, flags);
  binWriteWire(p, buf, n, crc16(buf, n));
}

/* ----= Recent radio frames in RAM =--- */
// Every frame the radio sends (or would send, during a QUIET) is also kept
// here as a self-contained replay frame: every radio channel, flagged
// REPLAY|KEY and the stride. A FILL whose range is still in the ring is served
// straight from it - no card reads, so its pace is the radio's byte budget,
// not the SD library's, and it works with logging off. Older gaps fall back to
// the SD log below.
//
// Sized for the 10 Hz, 25-channel radio: about 81 B per frame, 810 B per
// second of driving, so 16 kB holds about 20 s - a car behind a wall or a
// grandstand. Records are variable length (the body's first byte is its own
// length), written at monotonic byte positions; overwriting drops whole
// records from the tail. A RATE change empties it, because every record held
// must share one stride for a FILL to match it.
#define RING_BYTES 16384                  // a power of two
static uint8_t  ringBuf[RING_BYTES];
static uint32_t ringHead = 0, ringTail = 0;   // monotonic byte positions
static uint8_t  ringStride = 0;               // stride of every record held

static inline uint8_t ringAt(uint32_t p) { return ringBuf[p & (RING_BYTES - 1)]; }
static inline uint16_t ringLen(uint32_t p) { return (uint16_t)ringAt(p) + 1; }
static uint32_t ringSeq(uint32_t p) {        // seq is the U32 after len, flags
  return (uint32_t)ringAt(p + 2) | ((uint32_t)ringAt(p + 3) << 8) |
         ((uint32_t)ringAt(p + 4) << 16) | ((uint32_t)ringAt(p + 5) << 24);
}

static void ringPut(const uint32_t* raw, uint32_t seq, uint32_t uptimeMs) {
  static uint8_t buf[256];
  if (ringStride != radioStride) {        // RATE changed: start over
    ringTail = ringHead;
    ringStride = radioStride;
  }
  const uint8_t flags = BIN_FLAG_REPLAY | BIN_FLAG_KEY |
      (uint8_t)((ringStride - 1) << BIN_FLAG_STRIDE_SHIFT);
  const uint16_t n = binEncode(buf, raw, RADIO_MASK, seq, uptimeMs, flags);
  while (ringHead + n - ringTail > RING_BYTES) ringTail += ringLen(ringTail);
  for (uint16_t i = 0; i < n; i++) ringBuf[(ringHead + i) & (RING_BYTES - 1)] = buf[i];
  ringHead += n;
}

// Seconds of driving the ring holds, for the heartbeat.
static float ringSpanS() {
  if (ringHead == ringTail || ringStride == 0) return 0.0f;
  uint32_t last = ringTail, p = ringTail;
  while (p != ringHead) { last = p; p += ringLen(p); }
  return (float)(ringSeq(last) - ringSeq(ringTail)) / (float)TLM_HZ;
}

/* ----= Telemetry backfill =--- */
// The SD log already holds every frame, so a gap older than the RAM ring above
// is found again there. (A RAM-only design was rejected when the radio carried
// 40 Hz of every channel: it stretched to ~20 s using all the free memory.
// At 10 Hz and 25 channels the same 20 s costs 16 kB, so the ring now serves
// the recent gaps and the card the rest.)
//
// Finding a frame needs an index, because a line's position cannot be computed
// from its sequence: lines are variable length, and any period with the card
// unavailable leaves frames missing from the file entirely. So we remember the
// byte offset of every FILL_INDEX_STRIDE'th frame as it is written, then seek
// to the nearest earlier entry and scan forward.
#define FILL_INDEX_STRIDE   64        // frames between index entries (1.6 s)
#define FILL_INDEX_MAX    2048        // 2048*64 frames ~ 54 min at 40Hz: the
                                      // newest 54 min, a moving window
// Backfill pacing. Sending one stored frame per 40 Hz tick saturates the link:
// measured 32 backfill + 33 live = 65 lines/s ~ 8.8 kB/s, and live telemetry
// fell from 40 Hz to 33 Hz - i.e. catching up was itself dropping frames and
// manufacturing new gaps. Send one frame every Nth tick instead, so live always
// has priority and backfill only uses what is genuinely spare.
//
// That was for 245-byte ASCII lines. Backfill now re-encodes each stored line
// as a binary frame carrying only the radio channels (~81 B), at the live
// radio stride (every 4th line at 10 Hz), and is paced by a BYTE budget rather
// than a line count. The link has no flow control, so the budget must stay
// under what the radio really drains; the 9 kB/s ceiling was measured on the
// old XBee-PRO. "FILLBPS <n>" changes it for a bench measurement.
//
// Measured 2026-12-17 on the LPX: ~28 frames/s (2.8 s of 10 Hz driving per
// second, 0.25 s before) at any budget from 5000 to 11000, 300/300 frames
// every time. The budget does not bind: reading the card does, about 1.4 ms
// per 245-byte line with the SD library at its default 4 MHz SPI clock, so
// a 4 ms tick budget set the pace. With the card at 12 MHz: ~33 frames/s, and
// ~54 after the log queue. Budgets above 5000 then cost GPS sentences (nmeaBad
// +7-8 per fill), because a frame written into a full TX ring blocked the loop.
//
// Since 2026-12-21 the fill never blocks (fillTxOk) and runs every loop pass
// (fillPump). Measured, 10 Hz from the card: 65 frames/s at 5000, 92 at 7000,
// 104 at 8000 and no live frame lost, but with the GPS silent. With it live
// (2026-12-22) the card gives ~55 at any budget. At 9000 and above the LPX
// link itself drops frames, live ones included: with no flow control the
// radio, not the 11.5 kB/s UART, is the ceiling. 7000 leaves margin for MAC
// retries on a weak link at the track.
#define FILL_TICK_DIVISOR    4        // ASCII fallback (TLM_BINARY 0) only
#define FILL_BPS_DEFAULT  7000        // backfill bytes per second on the radio
#define FILL_BPS_MIN       500
#define FILL_BPS_MAX     11000        // 115200 baud is 11.5 kB/s, live included
// How long a fill read waits for a busy card before giving the pass up.
#define FILL_BUSY_WAIT_US   2000
static uint16_t fillBps = FILL_BPS_DEFAULT;

// Byte offset AND sequence number of each indexed frame.
//
// Storing the seq is not redundant. The index used to assume entry i held
// sequence (fillIdxSeq0 + i*FILL_INDEX_STRIDE), but entries are only recorded
// while sdReady is true and tlmSeq advances regardless. Any pause in logging -
// LOG 0, a write failure, or an SD file download, which clears sdReady for the
// whole transfer - leaves a hole in the index while the sequence runs on, and
// from then on the arithmetic points at the wrong place in the file FOREVER.
//
// The symptom was a backfill that claimed success and sent nothing:
//   !FILLSTART,48242,48342
//   !FILLEND,48242,48342,0,done
// because the seek landed past the requested range, so the first line read
// already had seq > fillTo. Browsing the card once was enough to cause it,
// which is why it worked on a fresh boot and not after a session of use.
uint32_t fillIdxOff[FILL_INDEX_MAX];
uint32_t fillIdxSeq[FILL_INDEX_MAX];
// A moving window: a ring of the newest FILL_INDEX_MAX entries (~54 min), the
// oldest overwritten by each new one. Backfill is only ever wanted for the
// recent past - no lap is longer than 10 min - so older gaps are refused
// ("older than the index") rather than served.
//
// It used to stop recording when full, and the index then covered the FIRST
// 54 minutes of the log instead of the last: any later gap scanned the card
// forward from minute 54, and on a 4.5 h log (measured 2026-12-20) a FILL read
// 189 133 lines in 114 s and sent nothing.
uint16_t fillIdxCount = 0;       // valid entries, at most FILL_INDEX_MAX
static uint16_t fillIdxNext = 0; // slot the next entry is written to

void fillIndexReset() {
  fillIdxCount = 0;
  fillIdxNext = 0;
}

// Slot of the j-th oldest entry, j = 0 .. fillIdxCount-1.
static inline uint16_t fillIdxAt(uint32_t j) {
  return (uint16_t)((fillIdxNext + FILL_INDEX_MAX - fillIdxCount + j) % FILL_INDEX_MAX);
}

static void fillIndexAdd(uint32_t seq, uint32_t off) {
  fillIdxSeq[fillIdxNext] = seq;
  fillIdxOff[fillIdxNext] = off;
  fillIdxNext = (uint16_t)((fillIdxNext + 1) % FILL_INDEX_MAX);
  if (fillIdxCount < FILL_INDEX_MAX) fillIdxCount++;
}

bool     fillActive = false;
uint32_t fillFrom = 0, fillTo = 0, fillSent = 0;
File     fillFile;
static uint8_t  fillStride = 1;       // send every Nth frame of the range
static uint8_t  fillStage = 0;        // card fills: 0 = file open, else see fillOpenStep()
static uint32_t fillNeedPos = 0;      // log offset that must be on the card first
static bool     fillFromRam = false;  // serving from the RAM ring, not the card
static uint32_t fillRamPos = 0;       // ring position of the next record
// Where the time goes, printed on the USB port at the end of each fill.
static uint32_t fillUsRead = 0, fillUsParse = 0, fillLines = 0;
static int32_t  fillTokens = 0;       // byte budget, refilled each tick
// Block reads: File::read() one byte at a time costs far more per byte than a
// 512-byte copy out of the library's cache, and the stride means most of what
// is read is skipped.
static uint8_t  fillBuf[512];
static uint16_t fillBufN = 0, fillBufPos = 0;
// The next card frame, read and encoded ahead while the UART drains.
static uint8_t  fillPend[256];
static uint16_t fillPendN = 0;

// Next line of the log into `line`, without CR/LF. -1 at end of file.
static int fillReadLine(char* line, uint16_t cap) {
  uint16_t n = 0;
  for (;;) {
    if (fillBufPos >= fillBufN) {
      int got = fillFile.read(fillBuf, sizeof(fillBuf));
      if (got <= 0) {
        line[n] = '\0';
        return n ? (int)n : -1;
      }
      fillBufN = (uint16_t)got;
      fillBufPos = 0;
    }
    char c = (char)fillBuf[fillBufPos++];
    if (c == '\n') break;
    if (c != '\r' && n < cap - 1) line[n++] = c;
  }
  line[n] = '\0';
  return n;
}

static void fillEnd(const __FlashStringHelper* why) {
  if (fillFile) fillFile.close();
  if (fillActive && fillFromRam) {
    Serial.print(F("fill: "));
    Serial.print(fillSent);
    Serial.println(F(" sent from RAM"));
    Serial1.print(F("!FILLEND,"));
    Serial1.print(fillFrom);
    Serial1.print(',');
    Serial1.print(fillTo);
    Serial1.print(',');
    Serial1.print(fillSent);
    Serial1.print(',');
    Serial1.print(why);
    Serial1.println(F(",ram"));
  } else if (fillActive) {
    Serial.print(F("fill: "));
    Serial.print(fillSent);
    Serial.print(F(" sent, "));
    Serial.print(fillLines);
    Serial.print(F(" lines read in "));
    Serial.print(fillUsRead);
    Serial.print(F(" us, parse+send "));
    Serial.print(fillUsParse);
    Serial.println(F(" us"));
    Serial1.print(F("!FILLEND,"));
    Serial1.print(fillFrom);
    Serial1.print(',');
    Serial1.print(fillTo);
    Serial1.print(',');
    Serial1.print(fillSent);
    Serial1.print(',');
    Serial1.println(why);
  }
  fillActive = false;
  fillFromRam = false;
  fillStage = 0;
  fillPendN = 0;
}

// Pull the sequence number out of a stored line: field 22 counting from the
// date after '$' (gpsDate, gpsTime, ... numSats, seq).
//
// It used to be "the last field before the *CRC trailer", which was true
// until the fused and lap columns were appended AFTER seq. From then on it
// read bestLap as the sequence, every line looked older than any request, and
// backfill read to the end of the log and sent nothing - silently, because
// the GUI only ever saw a FILLEND with zero frames, or none at all.
#define FILL_SEQ_FIELD 22
static bool fillLineSeq(const char* line, uint32_t* out) {
  if (line[0] != '$') return false;
  const char* p = line + 1;
  for (uint8_t k = 0; k < FILL_SEQ_FIELD; k++) {
    p = strchr(p, ',');
    if (!p) return false;               // pre-sequence line
    p++;
  }
  char* end;
  *out = (uint32_t)strtoul(p, &end, 10);
  return end != p;
}

static void fillStart(uint32_t from, uint32_t to, uint8_t stride) {
  fillEnd(F("restarted"));
  if (stride < 1 || stride > 16) stride = radioStride;
  fillStride = stride;
  fillBufN = fillBufPos = 0;
  fillTokens = 0;
  fillUsRead = fillUsParse = fillLines = 0;
#if TLM_BINARY
  // The RAM ring first: it serves the range if it holds the first frame of it
  // that this stride would send, at this stride.
  if (to >= from && ringStride == stride && ringHead != ringTail) {
    const uint32_t first = ((from + stride - 1) / stride) * stride;
    if (ringSeq(ringTail) <= first) {
      uint32_t p = ringTail;
      while (p != ringHead && ringSeq(p) < from) p += ringLen(p);
      fillRamPos = p;
      fillFromRam = true;
      fillFrom = from;
      fillTo = to;
      fillSent = 0;
      fillActive = true;
      Serial1.print(F("!FILLSTART,"));
      Serial1.print(from);
      Serial1.print(',');
      Serial1.print(to);
      Serial1.print(',');
      Serial1.print(fillStride);
      Serial1.println(F(",ram"));
      return;
    }
  }
#endif
  if (!sdReady || to < from) {
    Serial1.println(F("!ERR,no log to backfill from"));
    return;
  }
  if (to >= tlmSeq) to = (tlmSeq > 0) ? tlmSeq - 1 : 0;
  if (fillIdxCount == 0 || from < fillIdxSeq[fillIdxAt(0)]) {
    Serial1.println(F("!ERR,requested frames are older than the index"));
    return;
  }

  // The file is opened later, by fillOpenStep(): what is asked for may still
  // be in the queue, and putting it on the card here meant waiting for it.
  fillNeedPos = logPos;
  fillFrom = from;
  fillTo = to;
  fillSent = 0;
  fillStage = 1;
  fillActive = true;
}

// Gets a card fill ready without ever waiting for the card; called on every
// loop pass while fillStage is not 0. Draining and flushing in one go was up
// to five card writes, and one landing in the card's housekeeping held loop()
// for 314 ms (measured 2026-12-22).
//   1: the lines asked for leave the queue, as the log fills its blocks
//   2: logSync() puts the file's new size on the card
//   then a second handle is opened for reading. The log stays open for append
//   the whole time: live logging must not stop just because the ground
//   station is catching up.
static void fillOpenStep() {
  // logPos behind fillNeedPos: a new log was started in the meantime.
  if (!sdReady || fillIdxCount == 0 || (int32_t)(logPos - fillNeedPos) < 0) {
    Serial1.println(F("!ERR,no log to backfill from"));
    fillEnd(F("cancelled"));
    return;
  }
  if (fillStage == 1) {
    const uint32_t written = logPos - (logQHead - logQTail);
    if ((int32_t)(written - fillNeedPos) < 0) return;
    logSyncAsked = true;
    fillStage = 2;
    return;
  }
  if (logSyncAsked || SD.cardBusy()) return;
  fillFile = SD.open(sdLogFileName, FILE_READ);
  if (!fillFile) {
    Serial1.println(F("!ERR,cannot open log for backfill"));
    fillEnd(F("cancelled"));
    return;
  }
  // Binary search for the last entry at or before `from`, rather than
  // computing a position from the stride - see the note on fillIdxSeq. Over
  // the window in age order (fillIdxAt), so the ring's wrap is invisible here.
  uint32_t lo = 0, hi = fillIdxCount - 1, i = 0;
  while (lo <= hi) {
    const uint32_t mid = lo + (hi - lo) / 2;
    if (fillIdxSeq[fillIdxAt(mid)] <= fillFrom) {
      i = mid;
      lo = mid + 1;
    } else {
      if (mid == 0) break;
      hi = mid - 1;
    }
  }
  // Seek to the 512-byte block boundary and skip the lead-in in our own
  // buffer. SdFile::read() bypasses the library's ONE shared block cache
  // only for a whole, block-aligned 512-byte read. An unaligned one goes
  // through the cache, which evicts the log's half-written block: a card
  // write now and a re-read at the next log line. Measured: 3.5 ms per line
  // read unaligned, which capped backfill at 21 frames/s whatever the budget.
  {
    const uint32_t off = fillIdxOff[fillIdxAt(i)];
    fillFile.seek(off & ~511UL);
    int got = fillFile.read(fillBuf, sizeof(fillBuf));
    fillBufN = (got > 0) ? (uint16_t)got : 0;
    fillBufPos = (uint16_t)(off & 511UL);
    if (fillBufPos > fillBufN) fillBufPos = fillBufN;
  }

  fillStage = 0;
  Serial1.print(F("!FILLSTART,"));
  Serial1.print(fillFrom);
  Serial1.print(',');
  Serial1.print(fillTo);
  Serial1.print(',');
  Serial1.println(fillStride);
}

#if TLM_BINARY
// One stored CSV line -> the radio channels it carries, as raw integers scaled
// exactly as the live sender scales them. Returns false for a line that fails
// its CRC or predates the sequence column.
//
// SEQUENCE NUMBERS. The CSV line is written with tlmSeq BEFORE the increment
// and the live frame is sent after it, so the live frame for a tick carries
// the line's seq + 1. Replayed frames use that same +1 numbering, so a
// replayed frame fills exactly the hole the ground station saw. (The old
// ASCII replay sent the line's own number and filled every hole one frame
// late.)
//
// raceFlag, pitRequested and pitSpeed are not in the log, so a replayed frame
// leaves them out rather than guessing.
static bool fillLineToRaw(char* line, uint32_t* raw, uint64_t* bitmap,
                          uint32_t* frameSeq, uint32_t* uptimeMs) {
  char* star = strrchr(line, '*');
  if (!star || line[0] != '$') return false;
  uint16_t want = (uint16_t)strtoul(star + 1, nullptr, 16);
  if (crc16((const uint8_t*)line + 1, (uint16_t)(star - line - 1)) != want)
    return false;
  *star = '\0';

  // Split in place. Empty fields are kept, so positions never shift.
  char* f[48];
  uint8_t nf = 0;
  char* p = line + 1;
  while (nf < 48) {
    f[nf++] = p;
    char* c = strchr(p, ',');
    if (!c) break;
    *c = '\0';
    p = c + 1;
  }
  if (nf < 23) return false;                  // no seq column

  *frameSeq = (uint32_t)strtoul(f[22], nullptr, 10) + 1;
  *uptimeMs = (uint32_t)(strtod(f[3], nullptr) * 1000.0 + 0.5);
  uint64_t have = 0;
  #define FILL_SET(id, v) do { raw[id] = (uint32_t)(v); have |= RADIO_BIT(id); } while (0)

  // Raw lat/lon are NMEA DDMM.mmmm with the hemisphere letter appended.
  size_t la = strlen(f[4]), lo = strlen(f[5]);
  if (la > 1) FILL_SET(2, (int32_t)(gpsNmeaToDegrees(f[4], f[4] + la - 1) * 10000000.0));
  if (lo > 1) FILL_SET(3, (int32_t)(gpsNmeaToDegrees(f[5], f[5] + lo - 1) * 10000000.0));
  FILL_SET(5, (uint16_t)(strtod(f[7], nullptr) * 100.0));
  FILL_SET(6, (uint16_t)(strtod(f[8], nullptr) * 10.0));
  FILL_SET(18, (uint8_t)strtoul(f[20], nullptr, 10));
  FILL_SET(19, (uint8_t)strtoul(f[21], nullptr, 10));
  if (nf >= 32) {                              // fused channels
    FILL_SET(38, (int32_t)(strtod(f[23], nullptr) * 10000000.0));
    FILL_SET(39, (int32_t)(strtod(f[24], nullptr) * 10000000.0));
    FILL_SET(40, (int16_t)lrint(strtod(f[25], nullptr) * 10.0));
    double sp = strtod(f[26], nullptr);
    FILL_SET(41, (uint16_t)(sp < 0.0 ? 0 : sp * 100.0));
    FILL_SET(42, (int16_t)lrint(strtod(f[27], nullptr) * 500.0));
    FILL_SET(43, (int16_t)lrint(strtod(f[28], nullptr) * 500.0));
    FILL_SET(44, (int16_t)lrint(strtod(f[29], nullptr) * 50.0));
    FILL_SET(45, (int16_t)lrint(strtod(f[30], nullptr) * 50.0));
    FILL_SET(46, (int16_t)lrint(strtod(f[31], nullptr) * 50.0));
  }
  if (nf >= 39) {                              // lap timing
    FILL_SET(20, (uint16_t)strtoul(f[32], nullptr, 10));
    long t = strtol(f[33], nullptr, 10);
    FILL_SET(31, (t < 0) ? 255 : (uint8_t)t);
    FILL_SET(32, (uint32_t)(strtod(f[34], nullptr) * 10.0));
    FILL_SET(33, (uint32_t)lrint(strtod(f[35], nullptr) * 1000.0));
    FILL_SET(34, (int32_t)lrint(strtod(f[36], nullptr) * 1000.0));
    FILL_SET(35, (uint32_t)lrint(strtod(f[37], nullptr) * 1000.0));
    FILL_SET(36, (uint32_t)lrint(strtod(f[38], nullptr) * 1000.0));
  }
  #undef FILL_SET
  *bitmap = have & RADIO_MASK;
  return true;
}
#endif

// Called once per telemetry tick. Sends a bounded number of stored frames so
// the live stream keeps its bandwidth - catching up must never cost us the
// present.
#if TLM_BINARY
// Whether a replay frame of `wire` bytes may go on Serial1 now.
//
// Two rules. It must fit the TX ring whole, so the write never blocks the
// loop. A blocking write is what used to cost GPS sentences at budgets above
// 5000 B/s: the loop sat in Serial1.write() while the GPS's 128-byte ring
// overflowed. And the ring must have drained by the time the next live frame
// is due, so backfill never delays the present. The Due's TX ring is only
// 128 B, which is why fillPump() runs on every loop pass and not once a tick:
// it tops the ring up as it drains.
#define SERIAL1_US_PER_BYTE 87     // 10 bits at 115200
#define FILL_LIVE_MARGIN_US 1000
static bool fillTxOk(uint16_t wire) {
  const int room = Serial1.availableForWrite();
  if (room < (int)wire) return false;
  if (execute_tlm) return false;            // a tick is waiting to run: maybe a live one
  const uint32_t ticksToLive = radioStride - (tlmSeq % radioStride);
  const uint32_t liveIn = ticksToLive * TLM_LOOP_PERIOD;
  const uint32_t since = micros() - tlmTickUs;
  if (since >= liveIn) return false;
  const uint32_t queued = (uint32_t)(SERIAL_BUFFER_SIZE - 1 - room) + wire;
  return queued * SERIAL1_US_PER_BYTE + FILL_LIVE_MARGIN_US < liveIn - since;
}

// Card time per loop pass, for reading ahead the next frame.
#define FILL_PASS_BUDGET_US 2000

// The RAM ring side of fillPump(): no card, so the byte budget and the UART
// set the pace.
static void fillPumpRam() {
  static uint8_t buf[256];
  const uint32_t t0 = micros();
  while (fillTokens > 0 && (uint32_t)(micros() - t0) < FILL_PASS_BUDGET_US) {
    // Overwritten while we were sending: skip to the oldest record held.
    // The frames lost that way stay a gap and the ground station asks again.
    if ((int32_t)(fillRamPos - ringTail) < 0) fillRamPos = ringTail;
    if (fillRamPos == ringHead) { fillEnd(F("done")); return; }
    const uint32_t seq = ringSeq(fillRamPos);
    const uint16_t n = ringLen(fillRamPos);
    if (seq > fillTo) { fillEnd(F("done")); return; }
    if (seq >= fillFrom) {
      if (!fillTxOk(n + 4)) return;
      for (uint16_t i = 0; i < n; i++) buf[i] = ringAt(fillRamPos + i);
      binWriteWire(Serial1, buf, n, crc16(buf, n));
      fillTokens -= (int32_t)n + 4;
      fillSent++;
    }
    fillRamPos += n;
  }
}


// The card side: read lines into fillPend, send it when fillTxOk allows.
static void fillPumpCard() {
  static char line[TLM_MSG_LEN];
  const uint32_t t0 = micros();
  while (fillTokens > 0 && (uint32_t)(micros() - t0) < FILL_PASS_BUDGET_US) {
    if (fillPendN) {
      if (!fillTxOk(fillPendN + 4)) return;
      const uint32_t tp = micros();
      binWriteWire(Serial1, fillPend, fillPendN, crc16(fillPend, fillPendN));
      fillTokens -= (int32_t)fillPendN + 4;   // + sync and CRC
      fillSent++;
      fillPendN = 0;
      fillUsParse += micros() - tp;
      continue;
    }
    // The GPS comes first: give the loop back while sentences are waiting to
    // be parsed. (They are collected by sysTickHook(), so this is about their
    // age, not about losing them.)
    if (gpsRxCount() > GPS_RX_BYTES / 4) return;
    // A busy card would make the next block read wait out its programming
    // time (see "Log queue"); try again on a later pass instead. Checked
    // whenever the line MIGHT run past the buffer, not only when it is empty:
    // a line straddling two blocks reads the second one mid-line, and testing
    // only at an empty buffer let that wait 92-127 ms (measured 2026-12-20).
    // A short busy - the card programming the block the log queue just wrote -
    // is waited out (up to FILL_BUSY_WAIT_US); only a long one, the card's
    // housekeeping, gives the pass up. Giving it up on ANY busy cut the 10 Hz
    // backfill from 33 to 7 frames/s.
    if ((uint16_t)(fillBufN - fillBufPos) < sizeof(line) && !sdIdleWithin(FILL_BUSY_WAIT_US)) return;
    const uint32_t tr = micros();
    int n = fillReadLine(line, sizeof(line));
    fillUsRead += micros() - tr;
    fillLines++;
    if (n < 0) { fillEnd(F("eof")); return; }
    if (n == 0) continue;

    // Cheap pre-filter on the seq column before paying for a full parse.
    uint32_t lineSeq;
    if (!fillLineSeq(line, &lineSeq)) continue;   // pre-sequence line, skip
    const uint32_t seq = lineSeq + 1;             // the live frame's number
    if (seq < fillFrom) continue;
    if (seq > fillTo) { fillEnd(F("done")); return; }
    if (seq % fillStride) continue;               // decimated like live

    const uint32_t tp = micros();
    uint32_t raw[BIN_CHANNEL_COUNT];
    memset(raw, 0, sizeof(raw));
    uint64_t bitmap;
    uint32_t frameSeq, uptimeMs;
    if (!fillLineToRaw(line, raw, &bitmap, &frameSeq, &uptimeMs)) continue;
    // Self-contained: every channel the line has, not a change against the
    // previous replay, so one lost frame costs one frame and nothing else.
    const uint8_t flags = BIN_FLAG_REPLAY | BIN_FLAG_KEY |
        (uint8_t)((fillStride - 1) << BIN_FLAG_STRIDE_SHIFT);
    fillPendN = binEncode(fillPend, raw, bitmap, frameSeq, uptimeMs, flags);
    fillUsParse += micros() - tp;
  }
}

// Called on every loop pass: sends replay frames as the UART has room.
static void fillPump() {
  if (!fillActive || tlmPaused || radioQuiet()) return;
  if (fillFromRam) fillPumpRam();
  else if (fillStage) fillOpenStep();
  else if (fillFile) fillPumpCard();
}
#endif

static void fillService() {
#if TLM_BINARY
  // Paced by bytes: each tick adds this tick's share of fillBps, and
  // fillPump() sends frames, on every loop pass, while there is budget for
  // one. Capped at two ticks' worth so a pause (a radio QUIET, a slow card)
  // does not bank a burst the radio cannot take.
  if (!fillActive) return;
  const int32_t perTick = (int32_t)(fillBps / TLM_HZ);
  fillTokens += perTick;
  if (fillTokens > 2 * perTick) fillTokens = 2 * perTick;
  return;
#endif
  if (fillActive && fillStage) { fillOpenStep(); return; }
  if (!fillActive || !fillFile) return;
  static uint8_t tick = 0;
  if (++tick < FILL_TICK_DIVISOR) return;
  tick = 0;
  // single-iteration loop: the body uses `continue` to skip unusable lines
  for (uint8_t k = 0; k < 1; k++) {
    static char line[TLM_MSG_LEN];
    uint16_t n = 0;
    int c;
    while ((c = fillFile.read()) >= 0 && n < sizeof(line) - 1) {
      if (c == '\n') break;
      if (c != '\r') line[n++] = (char)c;
    }
    line[n] = '\0';
    if (n == 0 && c < 0) { fillEnd(F("eof")); return; }
    if (n == 0) continue;

    uint32_t seq;
    if (!fillLineSeq(line, &seq)) continue;      // pre-sequence line, skip
    if (seq < fillFrom) continue;
    if (seq > fillTo) { fillEnd(F("done")); return; }

    // '#' instead of '$' so the ground station can tell a replayed frame from
    // a live one and merge it by sequence rather than appending it as "now".
    Serial1.print('#');
    Serial1.println(line + 1);
    fillSent++;
  }
}


/* ----= Sensor fusion: 6-state IMU/GPS EKF =--- */
// The skinny sibling of gui/fusion_full.py. Six states, because this runs on a
// Cortex-M3 with NO FPU - every float operation is a library call - and because
// the PC side proved that anything beyond the two biases is either
// unidentifiable from driving or actively destabilising. See estimator.md
// sections 6.1 and 7.
//
//   x = [ N, E, v, psi, gyro_bias, accel_bias ]
//
// N/E are local tangent-plane metres from an origin fixed at the first good
// fix, v is ground speed (m/s, never negative), psi is heading in radians
// CLOCKWISE FROM NORTH - the GPS course convention, not the ENU right-handed
// one the PC estimator uses internally. gyro_bias is in COUNTS on the mount's
// vertical axis; accel_bias is m/s^2 longitudinal.
//
// What this buys over raw GPS, measured on the testbed logs: dead reckoning
// through held-out fixes beats hold-last-fix by 9.4x at 1 s and 5.7x at 2 s, and
// lap distance repeats to 1.36 m against 1.73 m raw. It also keeps speed sane
// when the receiver emits nonsense - a 3.4-million-mph sample leaves the fused
// speed inside 0..22.9 mph, because the innovation gate sees it for what it is.
//
// TWO THINGS THE PC SIDE LEARNED THE HARD WAY, both easy to "tidy up" into bugs:
//  1. POSITION PROCESS NOISE MUST BE NONZERO (FUSE_Q_POS). With it at zero,
//     20 Hz fixes drive P_NN to 0.2 m^2 while the filter is metres out, and an
//     overconfident filter gates away the fixes that would pull it back. The
//     24-state PC filter shipped with this 400x too small and sat 2.89 m from
//     its own GPS while reporting 0.111 m of uncertainty.
//  2. NEVER DERIVE R FROM P. Adding the lag-shift uncertainty to R closes a
//     feedback loop - P grows, R grows, the update is ignored, P grows - which
//     took the PC median residual from 7 m to 182 m.

// ---- calibration ----------------------------------------------------------
// Mount triad in IMU axes: a right-handed set with LAT pointing to the driver's
// side (left in the USA), so FWD x LAT = UP. Measured on
// sample_logs/TLM001_testbed_round2.CSV by gui/fusion.calibrate(): 16.7 degrees
// of tilt from vertical, which is why the raw axes cannot be used directly.
//
// UP comes from gravity with the car still. FWD and LAT need MOTION - nothing
// at rest reveals which way the box points in the horizontal plane - so they
// cannot be re-derived at boot and are compiled in. Re-run the calibration and
// change these nine numbers if the box is ever remounted.
#define FUSE_UP_X      +0.016674f
#define FUSE_UP_Y      -0.287128f
#define FUSE_UP_Z      +0.957747f
#define FUSE_FWD_X     +0.517706f
#define FUSE_FWD_Y     -0.817002f
#define FUSE_FWD_Z     -0.253946f
#define FUSE_LAT_X     +0.855396f
#define FUSE_LAT_Y     +0.500065f
#define FUSE_LAT_Z     +0.135026f

#define MPH_TO_MS_F    0.44704f
#define MS_TO_MPH_F    2.2369363f
#define RAD_PER_DEG_F  0.01745329f
#define FUSE_G0        9.80665f

// Signed deg/s per count about the mount's UP axis. Negative because UP and a
// clockwise-positive heading have opposite handedness: get this sign wrong and
// the filter steers the wrong way out of every corner.
//
// Magnitude is the DATASHEET 65.5, not the 64.69 the lap-integral estimator
// returned on round2. The two differ by 1.2%, which over a lap is about a
// degree of heading, and the lap-integral estimator is known to be
// mask-sensitive. The turntable (33 1/3 RPM is exactly 200.000 deg/s) settles
// it properly; this is the one place to change when it does.
// Sensor model, counts -> SI, in IMU axes:
//     omega = M_g (gyro_counts - b_g)      rad/s
//     a     = T_a (accel_counts - b_a)     m/s^2
//
// A 3x3, not a scalar, because a turntable measures what a drive cannot: the
// per-axis scale AND the cross-axis misalignment, which on this part runs to a
// couple of degrees. Note the DIRECTION of the matrix. `gui/turntable.py` fits
// `gyro = M_g omega + b_g`, i.e. SI -> counts; what belongs here is its
// INVERSE. The PC inverts before sending, and the wire format is documented as
// counts -> SI so there is one place to get it wrong instead of two.
//
// Defaults are the datasheet scales with no misalignment, which is exactly what
// the scalar version did. Replace them with CAL over the radio, or let the car
// load CAL.TXT from the card at boot.
#define FUSE_GYRO_DEFAULT  (0.01745329f / (float)GYRO_LSB_PER_DPS)
// MEASURED, per axis, from sample_logs/TLM002_accel_cal.CSV - gravity along
// plus and minus each axis, processed by gui/accel_cal.py. These replace the
// datasheet 8192 LSB/g, which was a single number for all three axes and could
// not represent what the part actually does:
//
//     axis   counts/g   vs 8192     bias (counts)
//       X      8257.3     +0.80%        +85.2
//       Y      8236.0     +0.54%        -63.6
//       Z      8238.3     +0.57%       -113.5
//
// The axes differ from each other by up to 0.26%, which is the whole reason a
// diagonal is worth having. Residual over 10,598 stationary samples after
// correction: |a| = 0.99999 g, sd 0.0026.
//
// Two estimators were run - pairing the plus and minus faces, which assumes the
// axis was vertical, and a norm fit that only requires |a| = g whatever the
// orientation. They agree to 0.07-0.13%, which is the evidence that the faces
// (2.0 to 4.0 degrees off vertical, hand-held because a connector was in the
// way on some) were level enough not to matter.
#define FUSE_ACCEL_X   0.00118763397f    // m/s^2 per count
#define FUSE_ACCEL_Y   0.00119070544f
#define FUSE_ACCEL_Z   0.00119037301f

// Bias, counts, from the same fit. A STARTING POINT, not the last word: the
// boot still window re-measures the two HORIZONTAL offsets every power cycle
// and the filter tracks the rest, because accelerometer bias drifts with
// temperature far more than scale does. Measured here: between this bench
// session and a car session the two disagreed by 15 counts, which as a scale
// error would have been 0.18% - implausible - and as a bias shift is 0.05% of
// the +-4 g range, which is ordinary.
//
// It is still far better than the zero it replaces: these are 85 to 113 counts
// from zero, and the still window only trims the horizontal pair, never the
// vertical one.
#define FUSE_ACCEL_BX  85.2339983f       // counts
#define FUSE_ACCEL_BY  -63.5850514f
#define FUSE_ACCEL_BZ  -113.507565f

// Vector from the vehicle centre of mass to the IMU, (forward, left, up) in
// metres. ZERO, and deliberately so: driving cannot measure it. Released in the
// PC filter it ran to 4.5 m and the batch fit agreed at 3.78 m with a confident
// 0.07 m sigma - both impossible, both fitting model error, because a real
// 20-40 cm arm contributes 0.05 m/s^2 against a 0.88 m/s^2 residual floor.
// Measure it with a tape or on the turntable and put it here. See
// estimator.md section 7.1.
#define FUSE_R_X       0.0f
#define FUSE_R_Y       0.0f
#define FUSE_R_Z       0.0f

#define FUSE_GPS_LAG   0.220f

// Measurement sigmas, from the receiver and measured: position scatters 0.13 m
// between consecutive fixes at rest and Doppler speed noise is 0.05 m/s, both
// at 20 Hz. Loose sigmas are NOT the conservative choice here - 5 m told the PC
// filter to trust its own propagation over a decimetre-accurate fix and it
// tracked 10 m out. GPS COURSE is the noisy channel, not position.
#define FUSE_SIG_POS   0.30f      // m
#define FUSE_SIG_SPD   0.10f      // m/s
#define FUSE_SIG_CRS   5.0f       // deg; 12 gave up the lap-distance gain

// Process noise per second, by state. Position is the one that matters - see
// the header. Heading gets a degree per root-second because sideslip is not
// modelled at all.
#define FUSE_Q_POS     0.04f                  // m^2/s, NOT zero
#define FUSE_Q_V       (0.15f * 0.15f)
#define FUSE_Q_PSI     (RAD_PER_DEG_F * RAD_PER_DEG_F)
// One count of this gyro is 1/65.5 deg/s. The bias state used to be in counts;
// it is now in rad/s, so P and Q carry the same numbers through that factor and
// the filter is unchanged.
#define FUSE_BG_RAD_PER_COUNT (RAD_PER_DEG_F / (float)GYRO_LSB_PER_DPS)
#define FUSE_Q_BG      (0.02f * FUSE_BG_RAD_PER_COUNT * 0.02f * FUSE_BG_RAD_PER_COUNT)
#define FUSE_P_BG_INIT (4.0f * FUSE_BG_RAD_PER_COUNT * FUSE_BG_RAD_PER_COUNT)
#define FUSE_Q_BA      1.0e-4f

// GPS course is meaningless when nearly stopped and Doppler speed noise is
// one-sided, so both are gated on speed. 3 mph is this receiver's measured
// stationary-noise ceiling - the same figure as LAP_MIN_SPEED_MPH.
#define FUSE_MIN_SPEED_FOR_COURSE (3.0f * MPH_TO_MS_F)

// Chi-square thresholds at 99%, by degrees of freedom.
#define FUSE_CHI2_1    6.635f
#define FUSE_CHI2_2    9.210f

// Outright rejection thresholds, in PHYSICAL UNITS. A corrupt fix is hundreds
// of metres or millions of mph out; a filter that has merely drifted is metres
// or m/s out. Only a physical threshold can tell those apart - the normalised
// innovation cannot, because it shrinks as the filter grows confident, so a
// confident wrong filter rejects the fixes that would correct it.
#define FUSE_REJECT_POS 25.0f     // m
#define FUSE_REJECT_SPD 20.0f     // m/s, i.e. 45 mph in one epoch

// Consecutive rejections after which the filter stops blaming the sensor and
// reopens its own covariance. A gate must NEVER be able to lock a diverged
// filter out of recovery: at 180 m out no reopened covariance makes the
// innovation pass, so position is re-initialised from the fix outright.
// Position is the one measurement where that is safe, because it is absolute.
#define FUSE_GATE_LOCKOUT 25

// ---- zero-speed update ----------------------------------------------------
// A stationary car is the only free, exact speed measurement there is, and
// without it the car gets NO speed correction at all while parked. The
// receiver REPEATS its last coordinate when stationary, so the fix stops
// changing at the exact moment the car does: measured on TLM019, 0.39% of
// parked samples carried a new coordinate against ~49% moving, and in the
// worst stretch 27 fixes arrived in the first 22 s and then nothing for
// 589 s. From there the filter runs open-loop on the accelerometer, and
// +0.019 m/s^2 of residual longitudinal bias - 2 mg, which is what is LEFT
// after the boot still window trimmed 0.0987 - double-integrates to
// 0.019*589 = 11.2 m/s and 3.3 km. The PC reference reached 12.18 m/s and
// 4112 m, so the arithmetic is the whole story: nothing diverges, it is a
// 2 mg bias with nothing to stop it.
//
// NO REJECT BOUND, unlike the Doppler update. The measurement is exactly zero
// by assertion, so its innovation IS the state error, and refusing a large one
// would throw away the only thing that can correct it - the same mistake
// FUSE_REJECT_SPD exists to avoid. And because F couples v to the bias state
// (f_vb = -dt in fusePredict), repeated zero-speed updates make that bias
// OBSERVABLE rather than merely suppressing its effect, which is why this
// removes the drift instead of pausing it: a +0.019 m/s^2 bias injected into
// the PC reference came back as +0.01900 in the state.
#define FUSE_SIG_ZUPT  0.02f      // m/s; the speed is KNOWN, not measured

// WHAT COUNTS AS STOPPED - and this is the part that does NOT port from the
// PC. boot_cal.stationary_mask convolves the specific force over a CENTRED
// window, which needs the future. Two causal witnesses instead, and both are
// required:
//
//   * the DOPPLER, <= FUSE_ZUPT_MAX_MPH. Measured across seven logs, on 70652
//     samples of standstill confirmed by DISPLACEMENT alone so the test is
//     not circular: the parked Doppler is exactly 0.00 mph 96.8% of the time,
//     p90 0.00, p99 1.00, max 4.40.
//   * the FIX NOT MOVING, which is the strong one. The Doppler alone drops to
//     0.00 for over a second at a time while the car drives. The first attempt
//     here used the gyro deviation fuseCollectStill already measures as the
//     second witness, and it failed both ways: it armed on a sample travelling
//     5.75 m/s and still covered only 13.6% of genuine standstill - because a
//     gyro sees nothing at all in a car rolling STRAIGHT, which is exactly the
//     case that matters. The fix displacement sees it immediately.
//
// Per-epoch displacement will not do: at 20 Hz a car at 1.5 m/s moves
// 0.075 m, below this receiver's own 0.12 m fix scatter. So it is an ANCHOR -
// "has not left a circle of R metres for T milliseconds" - which is what
// parked MEANS, and costs two floats and a timestamp. Swept over R and T:
// 1.0 m and 1500 ms cover 95.9% of confirmed standstill, and the filter that
// results matches the one stationary_mask produces to 0.01 m of median
// position error on six of the seven logs.
#define FUSE_ZUPT_MAX_MPH 1.0f
#define FUSE_ZUPT_R_M     1.0f
#define FUSE_ZUPT_HOLD_MS 1500
// Both witnesses come from a fix, so with no recent one neither is evidence
// and the update must not run at all. This is also what bounds the exposure:
// 17 runs of armed-while-moving appeared across the seven logs, every one
// about a second long, and all of them the PULL-AWAY - where the anchor and
// the Doppler lag the first metre of travel by construction. At 5.75 m/s and
// one 50 ms epoch that is 0.29 m, which the position update in the same epoch
// removes.
#define FUSE_ZUPT_FIX_MS  2000

// Low-pass coefficient for the angular rate and acceleration used by the
// lever-arm terms, ~0.25 s at 40 Hz. Raw alpha noise is 0.107 rad/s^2; this
// cuts it to 0.031 against a p95 real signal of 0.469, about 15:1.
#define FUSE_LEVER_LP  0.09f

// Everything above is a DEFAULT. The live set is this struct, which CAL
// overwrites and which is written to and read back from CAL.TXT on the card -
// without that, every power cycle would throw away the calibration and the
// feature would be useless in a race car.
struct FuseCal {
  float Mg[3][3];          // counts -> rad/s, IMU axes
  float Ta[3][3];          // counts -> m/s^2, IMU axes
  float bg[3];             // gyro bias, counts
  float ba[3];             // accel bias, counts
  float fwd[3], lat[3], up[3];   // mount triad, IMU axes, fwd x lat = up
  float r[3];              // CoM -> IMU, vehicle axes (fwd, left, up), metres
  float gpsLag;            // s
  float sigPos, sigSpd, sigCrs;  // m, m/s, deg
};

static FuseCal fuseCal;

static void fuseCalDefaults(void) {
  memset(&fuseCal, 0, sizeof(fuseCal));
  for (uint8_t i = 0; i < 3; i++) fuseCal.Mg[i][i] = FUSE_GYRO_DEFAULT;
  fuseCal.Ta[0][0] = FUSE_ACCEL_X;
  fuseCal.Ta[1][1] = FUSE_ACCEL_Y;
  fuseCal.Ta[2][2] = FUSE_ACCEL_Z;
  fuseCal.ba[0] = FUSE_ACCEL_BX;
  fuseCal.ba[1] = FUSE_ACCEL_BY;
  fuseCal.ba[2] = FUSE_ACCEL_BZ;
  fuseCal.fwd[0] = FUSE_FWD_X; fuseCal.fwd[1] = FUSE_FWD_Y; fuseCal.fwd[2] = FUSE_FWD_Z;
  fuseCal.lat[0] = FUSE_LAT_X; fuseCal.lat[1] = FUSE_LAT_Y; fuseCal.lat[2] = FUSE_LAT_Z;
  fuseCal.up[0]  = FUSE_UP_X;  fuseCal.up[1]  = FUSE_UP_Y;  fuseCal.up[2]  = FUSE_UP_Z;
  fuseCal.r[0] = FUSE_R_X; fuseCal.r[1] = FUSE_R_Y; fuseCal.r[2] = FUSE_R_Z;
  fuseCal.gpsLag = FUSE_GPS_LAG;
  fuseCal.sigPos = FUSE_SIG_POS;
  fuseCal.sigSpd = FUSE_SIG_SPD;
  fuseCal.sigCrs = FUSE_SIG_CRS;
}

// Measured: imuSampleUtc - gpsFixTime = +0.220 s (sd 0.021). Real NMEA
// transmit+parse latency, not a bug. The fix describes where the car WAS, so
// the comparison epoch is shifted - but the shift is treated as deterministic
// and its uncertainty is NOT folded into the Jacobian. Doing that looks more
// rigorous and took the PC p95 residual from 20 m to 153 m, because it opens a
// path for ordinary position noise to swing heading and speed.

#define FX_N   0
#define FX_E   1
#define FX_V   2
#define FX_PSI 3
#define FX_BG  4
#define FX_BA  5
#define FUSE_NX 6

static float fuseX[FUSE_NX];
static float fuseP[FUSE_NX][FUSE_NX];
static bool  fuseReady = false;            // origin set, filter running
static uint32_t fuseLastSampleMicros = 0;
static uint16_t fuseGated = 0, fuseDiverged = 0;
// How often the lap engine refused the fused position and used the receiver
// instead. Nonzero means the filter was lost while the car was driving, which
// is worth seeing rather than inferring from lap times that never appear.
static uint16_t fuseLapFellBack = 0;
// Fixes the lap engine threw away as physically impossible. Nonzero means the
// receiver is producing spliced sentences, which is worth seeing rather than
// silently absorbing.
static uint16_t lapBadFix = 0;
static uint8_t  fuseConsecGated = 0;
// Consecutive POSITION fixes rejected by the metric reject radius, which is a
// different question from "did any update just pass". fuseConsecGated is
// cleared by fuseUpdate() on ANY accepted update, and the speed update goes
// through the same function - so on TLM002 a healthy speed cleared the count
// after every rejected position and the divergence lockout below never fired,
// leaving the filter 125 m out for 491 s and lap timing dead with it.
static uint8_t  fusePosGatedRun = 0;
// Set by the lap engine when the fused position has disagreed with the
// receiver for long enough that the filter, not the fix, must be the thing
// that is wrong. fusePosGatedRun cannot see that case: on TLM002 the filter
// sat 125 m out while still ACCEPTING fixes, so its own gate counter never
// climbed and nothing reopened it. Honoured in the position update, where the
// fix is already converted to the tangent plane.
static bool     fuseForceReinit = false;

// Stillness for the zero-speed update, maintained per FIX because that is
// where a coordinate is already in the tangent plane. See FUSE_ZUPT_R_M.
static float    fuseZuptAncN = 0.0f, fuseZuptAncE = 0.0f;
static uint32_t fuseZuptAncMs = 0;
static bool     fuseZuptAnchored = false;
static bool     fuseStopped = false;
// When a fix last reached the filter. Both stillness witnesses come from one,
// so a stale fix is not weak evidence, it is none.
static uint32_t fuseLastFixMs = 0;
// Zero-speed updates applied, for the heartbeat. Zero over a session with a
// pit stop in it means the detector never armed, which is worth seeing rather
// than inferring from a fused speed that drifted.
static uint16_t fuseZuptCount = 0;

// Tangent-plane origin, fixed for the session: a moving origin would make
// position non-differentiable at each re-centring, for no benefit at these
// distances (0.2 m of projection error at 1.6 km).
static double fuseOriginLat = 0.0, fuseOriginLon = 0.0;
static double fuseMetresPerLat = 111132.0, fuseMetresPerLon = 92000.0;

// Smoothed body rates and angular accelerations, vehicle axes, rad/s and
// rad/s^2, for the lever-arm correction.
static float fuseWlp[3], fuseAlpLp[3];

// Static offsets measured during the boot still window.
static float fuseAccelOffFwd = 0.0f, fuseAccelOffLat = 0.0f;   // m/s^2
static bool  fuseBiasDone = false;

// ---- boot orientation triad ----------------------------------------------
// THE UNIT GETS REMOUNTED. An uploaded triad is right for exactly one
// installation, and at Chuckwalla CAL UP was 61.2 degrees stale: gravity leaked
// -5.5 m/s^2 into "forward", the fused longitudinal acceleration came out
// UNCORRELATED with the real thing (r = -0.033), the speed state ran to 23,817
// mph and the lap engine never saw a start/finish crossing. So the triad is
// measured every boot instead, from the car's own sensors.
//
// UP comes from the no-motion window: at rest the accelerometer measures
// -g_vec, which points up. Deriving UP this way makes the gravity leak into
// forward and lateral exactly ZERO at the parked attitude, which is the entire
// failure above removed by construction.
//
// FORWARD is one angle in the horizontal plane, and a car gives two
// independent constraints on it:
//
//     a_horiz = (dv/dt) fwd  +  (v omega_up) lat        lat = up x fwd (left)
//
// the first from braking and accelerating, the second from cornering - for a
// left turn (omega_up > 0, right-handed about up) the centripetal acceleration
// points left. Writing fwd = cos(phi) e1 + sin(phi) e2 and using
// up x e2 = -e1, both collapse into ONE complex equation:
//
//     w = z exp(i phi),   z = (dv/dt) + i (v omega_up)
//                         w = (a_horiz.e1) + i (a_horiz.e2)
//
// so the least-squares answer is closed form in three running sums, and uses
// every braking event and every corner:
//
//     exp(i phi) = sum(conj(z) w) / sum(|z|^2)
//
// REVERSE COSTS NOTHING. Doppler speed is unsigned, so driving backwards flips
// the sign of both constraints and those samples vote for phi + 180. They
// dilute the estimate rather than biasing it, so the majority direction wins -
// and because the weight is |z|^2, a slow shuffle backwards in the paddock is
// swamped by one corner taken at speed.
//
// NOTHING HERE CAN TELL FORWARD FROM BACKWARD if the car genuinely spends most
// of its time in reverse; Doppler speed has no sign and this uses no magnetic
// reference. `fuseTriadGain` is the honest confidence number - it is the net
// vote margin by weight, and it reached 0.93 on the Chuckwalla logs against
// 0.63 on the slow testbed loop.
//
// Validated in gui/triad_boot.py: 0.005 deg on synthetic truth with 20% of the
// run in reverse; three Chuckwalla logs from one session agreed to 0.05-0.24
// deg on forward and 0.04-0.49 on up; and on TLM019 it turned the longitudinal
// correlation from -0.033 into +0.68 and the lateral from +0.81 into +0.985.
#define TRIAD_MIN_SPEED_MS   4.5f    // 10 mph; below this the Doppler course
                                     // and its derivative are noise
#define TRIAD_MAX_DV         8.0f    // m/s^2, beyond this it is a speed glitch
#define TRIAD_MIN_SIGNAL     0.5f    // m/s^2 of |z|; cruising straight and
                                     // steady says nothing about phi
// Measured error against each log's own final answer, replaying the firmware's
// exact arithmetic over three real logs (scratchpad sim, gui/triad_boot.py):
//
//     samples   TLM019     round2    TLM016
//        1500     1.41 deg   1.23      1.80
//        3000     0.22       0.82      1.51
//        6000     0.18       1.43      0.78
//
// 1500 is already usable but wobbles - round2 went 1.23 -> 6.05 -> 0.82 across
// 1500/2000/3000 because a slow parking-lot loop is a weak signal. 3000 is
// about 50 s of driving at Chuckwalla and 120 s at the testbed, and the Doppler
// carries the speed state perfectly well until then, so there is no reason to
// accept early.
#define TRIAD_MIN_N          3000
#define TRIAD_MIN_GAIN       0.30f   // below this the votes are too split
#define TRIAD_REFRESH_N      400     // re-publish every this many samples
#define TRIAD_V_LP           0.08f   // speed low-pass for d(speed)/dt

static double fuseTriadSumRe = 0.0, fuseTriadSumIm = 0.0, fuseTriadSumZ2 = 0.0;
static uint32_t fuseTriadN = 0, fuseTriadNextPub = TRIAD_MIN_N;
static float fuseTriadE1[3], fuseTriadE2[3];
static float fuseTriadVlp = 0.0f, fuseTriadDv = 0.0f;
static uint32_t fuseTriadVms = 0;
static bool  fuseTriadUpReady = false;   // UP measured from the still window
static bool  fuseTriadReady = false;     // forward solved too: triad usable
static bool  fuseTriadLock = false;      // use the uploaded triad, do not learn
static float fuseTriadGain = 0.0f;
static float fuseTriadUpVsCal = 0.0f;    // deg between measured and CAL UP
// THE STILL WINDOW MEASURES GRAVITY, WHICH IS ONLY THE CAR'S UP IF THE CAR WAS
// LEVEL. Park on a slope of theta and the two differ by theta; the triad is
// fixed in the body while gravity is not, so driving onto level ground then
// leaks g*sin(theta) into forward and lateral - the Chuckwalla failure again,
// scaled. 3 degrees of slope already exceeds the 0.37 m/s^2 that started the
// TLM019 runaway, and 5 degrees crosses the 20 m/s speed gate in 23 seconds.
// Paddocks and pit lanes are not level: the testbed's own parking spot measures
// 2.4 degrees off, worth 0.41 m/s^2 on its own.
//
// Slope is UNOBSERVABLE while parked - gravity is gravity and there is no
// chassis reference - so UP has to come out of the motion as well. Write the
// model in full and it already does:
//
//     f = (dv/dt) fwd  +  (v omega_up) lat  +  g up
//
// which is LINEAR in the triad matrix X = [fwd lat up] for the coefficient
// vector c = (dv/dt, v omega_up, g):
//
//     f = X c    ->    X = (sum f c^T)(sum c c^T)^-1
//
// Two small accumulators and one 3x3 solve. The third coefficient being the
// CONSTANT g is what makes up observable: it is the only part of the specific
// force that does not vary with the driving, and the DC of the real horizontal
// acceleration is taken by the first two terms - which a plain average of f
// could never do, because a circuit turns mostly one way and its mean lateral
// acceleration is large and one-sided.
//
// Measured: on three real logs, perturbing the parked UP by 1 to 15 degrees
// moved the final answer by 0.000 degrees. On synthetic truth with a 7 degree
// slope the gravity leak into forward fell from 1.195 to 0.000 m/s^2.
// |up column| comes out 0.997-1.002 against an expected 1, which is the free
// validity test applied below.
static double fuseTriadM[3][3];          // sum f c^T
static double fuseTriadNm[3][3];         // sum c c^T, symmetric
static uint32_t fuseTriadJn = 0;
static float fuseTriadG = FUSE_G0;       // |g| from the still window
static float fuseTriadUpNorm = 0.0f;     // |up column|; ~1 when healthy
static bool  fuseTriadReseeded = false;
static uint16_t fuseStillCount = 0;
// How many times the window had to start over. Printed with the result: a high
// count is the difference between "the car was still" and "the car was nearly
// still for a while, repeatedly", and the second one deserves a second look.
static uint16_t fuseStillResets = 0;
static uint16_t fuseStillStrikes = 0;   // consecutive failing samples
static uint32_t fuseStillStartMs = 0;   // when the current window began
static float fuseStillG[3], fuseStillA[3];
// The window is a DURATION with a sample floor, not a sample count. 200
// samples was meant to be five seconds at 40 Hz, but the IMU interrupt runs at
// its own rate rather than the telemetry rate - measured, the window closed in
// 3.0 s, so the "five second" calibration was three. Requiring both means it is
// five seconds on any sample rate, and faster sampling simply averages more.
#define FUSE_STILL_MS      5000
#define FUSE_STILL_SAMPLES  120      // floor, so the mean stays well conditioned
// Counts, summed over three axes, of deviation from the bias prior. Measured on
// round2's parked section: p50 15, p90 293, p99 990 - the tail is the ~4% of
// torn I2C reads these logs always carry, not the car moving.
//
// 100, not 400, and the reason is the MOVING case. Driving deviations are p01
// 53 and p10 122, so at 400 a moving car accumulates 200 "still" samples in
// 6.5 s and calibrates itself mid-corner. The GPS speed gate below normally
// catches that, but it cannot when there is no fix - indoors, in a tunnel, or
// before first lock, which is exactly when a car is likely to be pushed around.
// At 100 the window provably never closes while moving.
#define FUSE_STILL_GYRO_MAX 100.0f
// Consecutive failing samples before the window is abandoned rather than merely
// paused. A FAILING SAMPLE IS NOT EVIDENCE THE CAR MOVED: at 4.8% corruption,
// throwing away the accumulation on each one restarted the window twice a
// second, and the bench measured 19 restarts and 21.8 s to close instead of 5.
// Rejecting the sample and carrying on costs only the burst's own length.
// 40 samples is a full second, against a longest observed parked burst of 26.
#define FUSE_STILL_RESET_RUN 40

// ---- published channels ---------------------------------------------------
// Written once per telemetry frame by fuseOutputs(); read by the frame packer
// and the CSV builder. Named to match the PC estimator's fused_* channels so
// one set of conventions covers both - estimator.md section 5.
double fusedLatDeg = 0.0, fusedLonDeg = 0.0;
float  fusedAltM = 0.0f;
float  fusedSpeedMph = 0.0f;
float  fusedAccelLong = 0.0f, fusedAccelLat = 0.0f;   // m/s^2, fwd / LEFT +
float  fusedRollRate = 0.0f, fusedPitchRate = 0.0f, fusedYawRate = 0.0f; // deg/s

// Vertical channel: GPS altitude only, through a two-state [alt, climb] filter.
// There is NO inertial vertical channel in a six-state filter, so this is a
// FILTERED GPS altitude rather than a fused one, and the schema says so. It
// still earns its place - vertical is the noisiest GPS channel by a factor of
// two or three, and the raw figure is unusable for anything.
static float fuseAlt = 0.0f, fuseClimb = 0.0f;
static float fuseAltP[2][2] = {{100.0f, 0.0f}, {0.0f, 4.0f}};
static bool  fuseAltReady = false;
#define FUSE_SIG_ALT   2.5f       // m, vertical is 2-3x worse than horizontal
#define FUSE_Q_ALT     0.05f
#define FUSE_Q_CLIMB   0.25f

static inline float fuseWrap(float a) {
  while (a >  3.14159265f) a -= 6.28318531f;
  while (a < -3.14159265f) a += 6.28318531f;
  return a;
}

// Angular rate in VEHICLE axes, rad/s: omega = M_g (counts - b_g), projected
// onto the mount triad. The matrix carries per-axis scale and cross-axis
// misalignment together, so there is no separate scalar left to disagree with
// it. b_g is the bench bias; the boot still window refines it and the filter
// tracks the remaining drift about the vertical axis.
// Calibrated gyro and accelerometer in IMU axes, in SI. The triad
// projections in fuseGyroAxes/fuseAccelAxes go through the mount vectors, which
// is circular while the mount is still being solved for - the triad estimator
// needs the unprojected vectors.
static void fuseImuSI(const int16_t* g, const int16_t* a,
                      float* gx, float* gy, float* gz,
                      float* ax, float* ay, float* az) {
  const float gc0 = (float)g[0] - fuseCal.bg[0];
  const float gc1 = (float)g[1] - fuseCal.bg[1];
  const float gc2 = (float)g[2] - fuseCal.bg[2];
  *gx = fuseCal.Mg[0][0] * gc0 + fuseCal.Mg[0][1] * gc1 + fuseCal.Mg[0][2] * gc2;
  *gy = fuseCal.Mg[1][0] * gc0 + fuseCal.Mg[1][1] * gc1 + fuseCal.Mg[1][2] * gc2;
  *gz = fuseCal.Mg[2][0] * gc0 + fuseCal.Mg[2][1] * gc1 + fuseCal.Mg[2][2] * gc2;
  const float ac0 = (float)a[0] - fuseCal.ba[0];
  const float ac1 = (float)a[1] - fuseCal.ba[1];
  const float ac2 = (float)a[2] - fuseCal.ba[2];
  *ax = fuseCal.Ta[0][0] * ac0 + fuseCal.Ta[0][1] * ac1 + fuseCal.Ta[0][2] * ac2;
  *ay = fuseCal.Ta[1][0] * ac0 + fuseCal.Ta[1][1] * ac1 + fuseCal.Ta[1][2] * ac2;
  *az = fuseCal.Ta[2][0] * ac0 + fuseCal.Ta[2][1] * ac1 + fuseCal.Ta[2][2] * ac2;
}

// Build the fixed horizontal basis once UP is known. phi is measured in this
// basis, so it must not move afterwards or the accumulated sums change meaning.
static void fuseTriadClear(void) {
  fuseTriadSumRe = fuseTriadSumIm = fuseTriadSumZ2 = 0.0;
  fuseTriadN = 0;
  fuseTriadNextPub = TRIAD_MIN_N;
  for (uint8_t i = 0; i < 3; i++)
    for (uint8_t j = 0; j < 3; j++) { fuseTriadM[i][j] = 0.0; fuseTriadNm[i][j] = 0.0; }
  fuseTriadJn = 0;
}

static void fuseTriadBasis(void) {
  const float* up = fuseCal.up;
  float seed[3] = {1.0f, 0.0f, 0.0f};
  if (fabsf(up[0]) > 0.9f) { seed[0] = 0.0f; seed[1] = 1.0f; }
  const float d = up[0] * seed[0] + up[1] * seed[1] + up[2] * seed[2];
  float e1[3];
  for (uint8_t i = 0; i < 3; i++) e1[i] = seed[i] - up[i] * d;
  const float n1 = sqrtf(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
  for (uint8_t i = 0; i < 3; i++) fuseTriadE1[i] = e1[i] / n1;
  // e2 = up x e1
  fuseTriadE2[0] = up[1] * fuseTriadE1[2] - up[2] * fuseTriadE1[1];
  fuseTriadE2[1] = up[2] * fuseTriadE1[0] - up[0] * fuseTriadE1[2];
  fuseTriadE2[2] = up[0] * fuseTriadE1[1] - up[1] * fuseTriadE1[0];
}

// Solve X = M N^-1 and publish an orthonormal triad from it. Returns false and
// changes nothing if the solve is not trustworthy.
//
// Orthonormalised by Gram-Schmidt FROM UP, because up is the best measured of
// the three: it carries the constant coefficient, where forward depends on a
// differentiated Doppler speed. lat = up x fwd keeps the project's convention
// that fwd x lat = up with lat pointing LEFT.
static bool fuseTriadPublish(void) {
  // 3x3 inverse by adjugate over determinant - small, fixed, and no pivoting
  // to get wrong.
  const double (*N)[3] = fuseTriadNm;
  const double c00 = N[1][1] * N[2][2] - N[1][2] * N[2][1];
  const double c01 = N[0][2] * N[2][1] - N[0][1] * N[2][2];
  const double c02 = N[0][1] * N[1][2] - N[0][2] * N[1][1];
  const double det = N[0][0] * c00 + N[1][0] * c01 + N[2][0] * c02;
  if (!(fabs(det) > 1e-9)) return false;
  const double c10 = N[1][2] * N[2][0] - N[1][0] * N[2][2];
  const double c11 = N[0][0] * N[2][2] - N[0][2] * N[2][0];
  const double c12 = N[0][2] * N[1][0] - N[0][0] * N[1][2];
  const double c20 = N[1][0] * N[2][1] - N[1][1] * N[2][0];
  const double c21 = N[0][1] * N[2][0] - N[0][0] * N[2][1];
  const double c22 = N[0][0] * N[1][1] - N[0][1] * N[1][0];
  const double inv[3][3] = {{c00 / det, c01 / det, c02 / det},
                            {c10 / det, c11 / det, c12 / det},
                            {c20 / det, c21 / det, c22 / det}};
  float X[3][3];
  for (uint8_t i = 0; i < 3; i++)
    for (uint8_t j = 0; j < 3; j++) {
      double acc = 0.0;
      for (uint8_t k = 0; k < 3; k++) acc += fuseTriadM[i][k] * inv[k][j];
      X[i][j] = (float)acc;
    }

  // The up column multiplies the CONSTANT g, so it must come out a UNIT vector.
  // Anything else means the solve split the DC with the lateral term and the
  // answer is not to be trusted - measured 0.997 to 1.002 on real logs.
  const float un = sqrtf(X[0][2] * X[0][2] + X[1][2] * X[1][2]
                         + X[2][2] * X[2][2]);
  fuseTriadUpNorm = un;
  if (!(un > 0.85f && un < 1.15f)) return false;

  float up[3], fwd[3];
  for (uint8_t i = 0; i < 3; i++) up[i] = X[i][2] / un;
  const float d = up[0] * X[0][0] + up[1] * X[1][0] + up[2] * X[2][0];
  for (uint8_t i = 0; i < 3; i++) fwd[i] = X[i][0] - up[i] * d;
  const float fn = sqrtf(fwd[0] * fwd[0] + fwd[1] * fwd[1] + fwd[2] * fwd[2]);
  if (!(fn > 1e-3f)) return false;
  for (uint8_t i = 0; i < 3; i++) {
    fuseCal.up[i] = up[i];
    fuseCal.fwd[i] = fwd[i] / fn;
  }
  fuseCal.lat[0] = up[1] * fuseCal.fwd[2] - up[2] * fuseCal.fwd[1];
  fuseCal.lat[1] = up[2] * fuseCal.fwd[0] - up[0] * fuseCal.fwd[2];
  fuseCal.lat[2] = up[0] * fuseCal.fwd[1] - up[1] * fuseCal.fwd[0];
  return true;
}

// One sample into the forward estimate. Called at the fusion rate once the
// still window has fixed UP, and only while the car is actually telling us
// something: moving, and either changing speed or turning.
static void fuseTriadAccumulate(float dt, const int16_t* gyro,
                                const int16_t* accel, float vMs) {
  if (fuseTriadLock || !fuseTriadUpReady || dt <= 0.0f || dt > 1.0f) return;

  // d(speed)/dt from the Doppler, low-passed first: a 40 Hz difference of a
  // quantised ground speed is almost pure noise.
  const float vPrev = fuseTriadVlp;
  fuseTriadVlp += TRIAD_V_LP * (vMs - fuseTriadVlp);
  fuseTriadDv = (fuseTriadVlp - vPrev) / dt;
  if (vMs < TRIAD_MIN_SPEED_MS) return;

  float gx, gy, gz, ax, ay, az;
  fuseImuSI(gyro, accel, &gx, &gy, &gz, &ax, &ay, &az);
  const float* up = fuseCal.up;
  // Inertial acceleration: take the gravity term off. At this attitude gravity
  // is exactly g along UP, which is what makes UP-from-gravity the right move.
  const float ai[3] = {ax - up[0] * FUSE_G0, ay - up[1] * FUSE_G0,
                       az - up[2] * FUSE_G0};
  const float dUp = ai[0] * up[0] + ai[1] * up[1] + ai[2] * up[2];
  const float ah[3] = {ai[0] - dUp * up[0], ai[1] - dUp * up[1],
                       ai[2] - dUp * up[2]};
  const float wUp = gx * up[0] + gy * up[1] + gz * up[2];

  const float A = fuseTriadDv;
  const float B = vMs * wUp;
  if (!(fabsf(A) < TRIAD_MAX_DV)) return;
  const float z2 = A * A + B * B;
  if (z2 < TRIAD_MIN_SIGNAL * TRIAD_MIN_SIGNAL) return;

  // The JOINT model uses the RAW specific force, because g*up is one of its
  // terms - it is what makes up observable and the parking slope irrelevant.
  const float cj[3] = {A, B, fuseTriadG};
  const float fj[3] = {ax, ay, az};
  for (uint8_t i = 0; i < 3; i++) {
    for (uint8_t j = 0; j < 3; j++)
      fuseTriadM[i][j] += (double)(fj[i] * cj[j]);
    for (uint8_t j = i; j < 3; j++) {
      const double t = (double)(cj[i] * cj[j]);
      fuseTriadNm[i][j] += t;
      if (j != i) fuseTriadNm[j][i] += t;
    }
  }
  fuseTriadJn++;

  const float w1 = ah[0] * fuseTriadE1[0] + ah[1] * fuseTriadE1[1]
                 + ah[2] * fuseTriadE1[2];
  const float w2 = ah[0] * fuseTriadE2[0] + ah[1] * fuseTriadE2[1]
                 + ah[2] * fuseTriadE2[2];
  // conj(z) * w, accumulated in double: |z|^2 reaches 64 and the sum runs to
  // millions of samples, which float32's 7 digits would quietly round away.
  fuseTriadSumRe += (double)(A * w1 + B * w2);
  fuseTriadSumIm += (double)(A * w2 - B * w1);
  fuseTriadSumZ2 += (double)z2;
  fuseTriadN++;

  if (fuseTriadN < fuseTriadNextPub) return;
  fuseTriadNextPub = fuseTriadN + TRIAD_REFRESH_N;
  const double mag = sqrt(fuseTriadSumRe * fuseTriadSumRe
                          + fuseTriadSumIm * fuseTriadSumIm);
  fuseTriadGain = (fuseTriadSumZ2 > 0.0)
                  ? (float)(mag / fuseTriadSumZ2) : 0.0f;
  if (fuseTriadN < TRIAD_MIN_N || fuseTriadGain < TRIAD_MIN_GAIN) return;
  if (!fuseTriadPublish()) {
    Serial.print(F("TRIAD: solve rejected, |up| "));
    Serial.println(fuseTriadUpNorm, 3);
    return;
  }
  fuseTriadBasis();            // up just moved; the angle basis follows it
  if (!fuseTriadReseeded) {
    // omega_up in the sums so far used the PARKED up, which on a slope is the
    // wrong axis. Now that up has been solved from the motion, start the
    // accumulators again so every sample uses the refined axis - the streaming
    // equivalent of the second iteration in gui/triad_boot.joint_triad().
    fuseTriadReseeded = true;
    const float keepGain = fuseTriadGain;
    fuseTriadClear();
    fuseTriadGain = keepGain;
    Serial.print(F("TRIAD: up solved from motion, "));
    Serial.print(fuseTriadUpNorm, 3);
    Serial.println(F(" |up| - re-accumulating on the refined axis"));
  }
  if (!fuseTriadReady) {
    fuseTriadReady = true;
    Serial.print(F("TRIAD: solved after "));
    Serial.print(fuseTriadN);
    Serial.print(F(" samples, gain "));
    Serial.print(fuseTriadGain, 3);
    Serial.print(F(", fwd "));
    Serial.print(fuseCal.fwd[0], 4); Serial.print(' ');
    Serial.print(fuseCal.fwd[1], 4); Serial.print(' ');
    Serial.println(fuseCal.fwd[2], 4);
  }
  Serial1.print(F("!TRIAD,"));
  Serial1.print(fuseTriadN); Serial1.print(',');
  Serial1.print(fuseTriadGain, 3); Serial1.print(',');
  for (uint8_t i = 0; i < 3; i++) { Serial1.print(fuseCal.fwd[i], 4); Serial1.print(','); }
  for (uint8_t i = 0; i < 3; i++) {
    Serial1.print(fuseCal.up[i], 4);
    Serial1.print(i < 2 ? ',' : '\n');
  }
}

static void fuseGyroAxes(const int16_t* g, float* gf, float* gl, float* gu) {
  const float c0 = (float)g[0] - fuseCal.bg[0];
  const float c1 = (float)g[1] - fuseCal.bg[1];
  const float c2 = (float)g[2] - fuseCal.bg[2];
  const float wx = fuseCal.Mg[0][0] * c0 + fuseCal.Mg[0][1] * c1 + fuseCal.Mg[0][2] * c2;
  const float wy = fuseCal.Mg[1][0] * c0 + fuseCal.Mg[1][1] * c1 + fuseCal.Mg[1][2] * c2;
  const float wz = fuseCal.Mg[2][0] * c0 + fuseCal.Mg[2][1] * c1 + fuseCal.Mg[2][2] * c2;
  *gf = wx * fuseCal.fwd[0] + wy * fuseCal.fwd[1] + wz * fuseCal.fwd[2];
  *gl = wx * fuseCal.lat[0] + wy * fuseCal.lat[1] + wz * fuseCal.lat[2];
  *gu = wx * fuseCal.up[0]  + wy * fuseCal.up[1]  + wz * fuseCal.up[2];
}

// Specific force in m/s^2, projected onto the mount triad. Gravity lies along
// UP when the car is level, so it is largely absent from the two horizontal
// channels by construction; what leaks in is body roll and pitch RELATIVE to
// the attitude the triad was measured at, which a filter with no attitude state
// cannot remove. The accel_bias state absorbs the mean longitudinal part.
static void fuseAccelAxes(const int16_t* a, float* af, float* al, float* au) {
  const float c0 = (float)a[0] - fuseCal.ba[0];
  const float c1 = (float)a[1] - fuseCal.ba[1];
  const float c2 = (float)a[2] - fuseCal.ba[2];
  const float ax = fuseCal.Ta[0][0] * c0 + fuseCal.Ta[0][1] * c1 + fuseCal.Ta[0][2] * c2;
  const float ay = fuseCal.Ta[1][0] * c0 + fuseCal.Ta[1][1] * c1 + fuseCal.Ta[1][2] * c2;
  const float az = fuseCal.Ta[2][0] * c0 + fuseCal.Ta[2][1] * c1 + fuseCal.Ta[2][2] * c2;
  *af = ax * fuseCal.fwd[0] + ay * fuseCal.fwd[1] + az * fuseCal.fwd[2];
  *al = ax * fuseCal.lat[0] + ay * fuseCal.lat[1] + az * fuseCal.lat[2];
  *au = ax * fuseCal.up[0]  + ay * fuseCal.up[1]  + az * fuseCal.up[2];
}

// Move the accelerometer reading to the centre of mass. w and alpha are the
// FULL rate and angular-acceleration vectors in vehicle axes - not just yaw,
// because the roll and pitch terms are what carry r_z.
static void fuseAccelAtCom(const int16_t* a, float* af, float* al) {
  float au;
  fuseAccelAxes(a, af, al, &au);
  const float rx = fuseCal.r[0], ry = fuseCal.r[1], rz = fuseCal.r[2];
  const float wx = fuseWlp[0], wy = fuseWlp[1], wz = fuseWlp[2];
  const float ax = fuseAlpLp[0], ay = fuseAlpLp[1], az = fuseAlpLp[2];
  *af -= (ay * rz - az * ry - rx * (wy * wy + wz * wz)
          + ry * wx * wy + rz * wx * wz);
  *al -= (az * rx - ax * rz + rx * wx * wy
          - ry * (wx * wx + wz * wz) + rz * wy * wz);
}

// Metres per degree at the origin latitude - the same expansion lineGeometry()
// uses, so the fused position and the lap engine agree on geometry.
static void fuseSetOrigin(double lat, double lon) {
  const double phi = lat * DEG_TO_RAD;
  fuseOriginLat = lat;
  fuseOriginLon = lon;
  fuseMetresPerLat = 111132.92 - 559.82 * cos(2 * phi) + 1.175 * cos(4 * phi);
  fuseMetresPerLon = 111412.84 * cos(phi) - 93.5 * cos(3 * phi);
}

static void fuseReset(double lat, double lon, float v, float courseDeg) {
  fuseSetOrigin(lat, lon);
  for (uint8_t i = 0; i < FUSE_NX; i++) {
    fuseX[i] = 0.0f;
    for (uint8_t j = 0; j < FUSE_NX; j++) fuseP[i][j] = 0.0f;
  }
  fuseX[FX_V] = v;
  fuseX[FX_PSI] = courseDeg * RAD_PER_DEG_F;
  fuseP[FX_N][FX_N] = 25.0f;
  fuseP[FX_E][FX_E] = 25.0f;
  fuseP[FX_V][FX_V] = 4.0f;
  fuseP[FX_PSI][FX_PSI] = (30.0f * RAD_PER_DEG_F) * (30.0f * RAD_PER_DEG_F);
  fuseP[FX_BG][FX_BG] = FUSE_P_BG_INIT;
  fuseP[FX_BA][FX_BA] = 0.25f;
  fuseConsecGated = 0;
  fusePosGatedRun = 0;
  // The filter is starting again, so nothing it was standing on still holds.
  fuseZuptAnchored = false;
  fuseStopped = false;
  fuseReady = true;
}

// ---- prediction -----------------------------------------------------------
static void fusePredict(float dt, const int16_t* gyro, const int16_t* accel) {
  if (!fuseReady || dt <= 0.0f || dt > 1.0f) return;

  float gf, gl, gu;
  fuseGyroAxes(gyro, &gf, &gl, &gu);
  // gf/gl/gu are already rad/s in vehicle axes, right-handed about the triad,
  // so a positive gu is a LEFT turn. The heading state is a compass bearing,
  // clockwise from North, so its rate is the NEGATIVE of that. This sign used
  // to be buried in a negative scale factor; with a matrix there is nowhere to
  // hide it, which is an improvement - it is the sign that, if wrong, steers
  // the filter the wrong way out of every corner.
  //
  // x[FX_BG] is therefore a bias on the HEADING RATE in rad/s (it was counts
  // on the vertical gyro axis before the matrix landed). P and Q for it were
  // converted by the same factor, so the filter behaves identically - verified
  // against the reference on the round2 log.
  const float w = -gu - fuseX[FX_BG];

  // Smoothed rate and its derivative, for the lever arm. Bias-corrected on the
  // vertical axis only, which is the one the filter estimates: psi_dot =
  // -omega_up - bg means the corrected rate about up is gu + bg.
  const float wPrev0 = fuseWlp[0], wPrev1 = fuseWlp[1], wPrev2 = fuseWlp[2];
  const float wVec[3] = {gf, gl, gu + fuseX[FX_BG]};
  const float wPrev[3] = {wPrev0, wPrev1, wPrev2};
  for (uint8_t i = 0; i < 3; i++) {
    fuseWlp[i] += FUSE_LEVER_LP * (wVec[i] - fuseWlp[i]);
    fuseAlpLp[i] += FUSE_LEVER_LP * ((fuseWlp[i] - wPrev[i]) / dt - fuseAlpLp[i]);
  }

  float af, al;
  fuseAccelAtCom(accel, &af, &al);
  // UNTIL THE TRIAD IS SOLVED, DO NOT BELIEVE THE ACCELEROMETER. "Forward" is
  // unknown before then, so af is an arbitrary horizontal projection, and
  // integrating it is what ran the speed state to 23,817 mph at Chuckwalla.
  // The Doppler update carries the speed on its own perfectly well in the
  // meantime - it is the dominant speed information even when the triad IS
  // known.
  const bool accelUsable = fuseTriadReady || fuseTriadLock;
  const float aLong = accelUsable
                      ? ((af - fuseAccelOffFwd) - fuseX[FX_BA]) : 0.0f;

  const float psi = fuseX[FX_PSI], v = fuseX[FX_V];
  const float cs = cosf(psi), sn = sinf(psi);
  fuseX[FX_N] += v * cs * dt;
  fuseX[FX_E] += v * sn * dt;
  fuseX[FX_V] = v + aLong * dt;
  if (fuseX[FX_V] < 0.0f) fuseX[FX_V] = 0.0f;
  fuseX[FX_PSI] = fuseWrap(psi + w * dt);

  // P = F P F' + Q dt, with F = I plus six off-diagonal terms. Written out
  // rather than as a dense 6x6 multiply: that would be 432 software-float
  // multiply-adds per sample on a part with no FPU, where this is 48.
  const float f_nv = cs * dt,  f_np = -v * sn * dt;
  const float f_ev = sn * dt,  f_ep =  v * cs * dt;
  // d(psi)/d(bg) = -dt, straight from psi_dot = -omega_up - bg.
  const float f_vb = -dt,      f_pb = -dt;

  // Rows first: P <- F P. Only N, E, V and PSI change, each gaining a multiple
  // of another row. V and PSI are updated AFTER N and E have read them, because
  // F's position rows reference the OLD velocity and heading rows.
  for (uint8_t j = 0; j < FUSE_NX; j++) {
    const float pv = fuseP[FX_V][j], pp = fuseP[FX_PSI][j];
    fuseP[FX_N][j] += f_nv * pv + f_np * pp;
    fuseP[FX_E][j] += f_ev * pv + f_ep * pp;
  }
  for (uint8_t j = 0; j < FUSE_NX; j++) {
    fuseP[FX_V][j]   += f_vb * fuseP[FX_BA][j];
    fuseP[FX_PSI][j] += f_pb * fuseP[FX_BG][j];
  }
  // Then columns: P <- P F'. Same coefficients, transposed, same ordering rule.
  for (uint8_t i = 0; i < FUSE_NX; i++) {
    const float pv = fuseP[i][FX_V], pp = fuseP[i][FX_PSI];
    fuseP[i][FX_N] += f_nv * pv + f_np * pp;
    fuseP[i][FX_E] += f_ev * pv + f_ep * pp;
  }
  for (uint8_t i = 0; i < FUSE_NX; i++) {
    fuseP[i][FX_V]   += f_vb * fuseP[i][FX_BA];
    fuseP[i][FX_PSI] += f_pb * fuseP[i][FX_BG];
  }

  fuseP[FX_N][FX_N]     += FUSE_Q_POS * dt;
  fuseP[FX_E][FX_E]     += FUSE_Q_POS * dt;
  fuseP[FX_V][FX_V]     += FUSE_Q_V   * dt;
  fuseP[FX_PSI][FX_PSI] += FUSE_Q_PSI * dt;
  fuseP[FX_BG][FX_BG]   += FUSE_Q_BG  * dt;
  fuseP[FX_BA][FX_BA]   += FUSE_Q_BA  * dt;
}

// ---- corrections ----------------------------------------------------------
// One or two rows of H, gated on the normalised innovation squared. A failing
// fix is DOWN-WEIGHTED rather than trusted or silently dropped, because the
// gate has to cope with ~4% of samples being corrupt rather than merely noisy -
// heading has reached 45345 degrees and speed 3.4 million mph from spliced NMEA.
static bool fuseUpdate(const float H[2][FUSE_NX], const float* r,
                       float R[2][2], uint8_t dof) {
  float PHt[FUSE_NX][2];
  for (uint8_t i = 0; i < FUSE_NX; i++) {
    for (uint8_t k = 0; k < dof; k++) {
      float s = 0.0f;
      for (uint8_t j = 0; j < FUSE_NX; j++) s += fuseP[i][j] * H[k][j];
      PHt[i][k] = s;
    }
  }
  float S[2][2], Si[2][2];
  for (uint8_t a = 0; a < dof; a++) {
    for (uint8_t b = 0; b < dof; b++) {
      float s = 0.0f;
      for (uint8_t j = 0; j < FUSE_NX; j++) s += H[a][j] * PHt[j][b];
      S[a][b] = s + R[a][b];
    }
  }
  if (dof == 1) {
    if (S[0][0] <= 0.0f) return false;
    Si[0][0] = 1.0f / S[0][0];
  } else {
    const float det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
    if (fabsf(det) < 1e-12f) return false;
    const float id = 1.0f / det;
    Si[0][0] =  S[1][1] * id;  Si[0][1] = -S[0][1] * id;
    Si[1][0] = -S[1][0] * id;  Si[1][1] =  S[0][0] * id;
  }

  float nis = 0.0f;
  for (uint8_t a = 0; a < dof; a++)
    for (uint8_t b = 0; b < dof; b++) nis += r[a] * Si[a][b] * r[b];

  const float gate = (dof == 1) ? FUSE_CHI2_1 : FUSE_CHI2_2;
  if (nis > gate) {
    fuseGated++;
    fuseConsecGated++;
    // Inflate R and redo S. This is the one place R is allowed to grow, and it
    // is driven by the INNOVATION, never by P.
    const float f = nis / gate;
    for (uint8_t a = 0; a < dof; a++)
      for (uint8_t b = 0; b < dof; b++) R[a][b] *= f;
    for (uint8_t a = 0; a < dof; a++) {
      for (uint8_t b = 0; b < dof; b++) {
        float s = 0.0f;
        for (uint8_t j = 0; j < FUSE_NX; j++) s += H[a][j] * PHt[j][b];
        S[a][b] = s + R[a][b];
      }
    }
    if (dof == 1) {
      Si[0][0] = 1.0f / S[0][0];
    } else {
      const float det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
      if (fabsf(det) < 1e-12f) return false;
      const float id = 1.0f / det;
      Si[0][0] =  S[1][1] * id;  Si[0][1] = -S[0][1] * id;
      Si[1][0] = -S[1][0] * id;  Si[1][1] =  S[0][0] * id;
    }
  } else {
    fuseConsecGated = 0;
  }

  float K[FUSE_NX][2];
  for (uint8_t i = 0; i < FUSE_NX; i++)
    for (uint8_t a = 0; a < dof; a++) {
      float s = 0.0f;
      for (uint8_t b = 0; b < dof; b++) s += PHt[i][b] * Si[b][a];
      K[i][a] = s;
    }

  for (uint8_t i = 0; i < FUSE_NX; i++) {
    float d = 0.0f;
    for (uint8_t a = 0; a < dof; a++) d += K[i][a] * r[a];
    fuseX[i] += d;
  }
  fuseX[FX_PSI] = fuseWrap(fuseX[FX_PSI]);
  if (fuseX[FX_V] < 0.0f) fuseX[FX_V] = 0.0f;

  // Joseph form: A P A' + K R K', which stays symmetric positive-definite over
  // a long session where the short form (I - KH)P does not.
  float A[FUSE_NX][FUSE_NX], AP[FUSE_NX][FUSE_NX];
  for (uint8_t i = 0; i < FUSE_NX; i++)
    for (uint8_t j = 0; j < FUSE_NX; j++) {
      float s = (i == j) ? 1.0f : 0.0f;
      for (uint8_t a = 0; a < dof; a++) s -= K[i][a] * H[a][j];
      A[i][j] = s;
    }
  for (uint8_t i = 0; i < FUSE_NX; i++)
    for (uint8_t j = 0; j < FUSE_NX; j++) {
      float s = 0.0f;
      for (uint8_t k = 0; k < FUSE_NX; k++) s += A[i][k] * fuseP[k][j];
      AP[i][j] = s;
    }
  for (uint8_t i = 0; i < FUSE_NX; i++)
    for (uint8_t j = 0; j < FUSE_NX; j++) {
      float s = 0.0f;
      for (uint8_t k = 0; k < FUSE_NX; k++) s += AP[i][k] * A[j][k];
      for (uint8_t a = 0; a < dof; a++)
        for (uint8_t b = 0; b < dof; b++) s += K[i][a] * R[a][b] * K[j][b];
      fuseP[i][j] = s;
    }
  return true;
}

// Zero-speed update, applied per IMU SAMPLE while the car is demonstrably
// parked - not per fix, because the fix is the thing that has stopped
// arriving. See FUSE_SIG_ZUPT for why there is no reject bound, and
// FUSE_ZUPT_R_M for the two witnesses.
static void fuseZeroSpeed(void) {
  if (!fuseReady || !fuseStopped) return;
  if (fuseLastFixMs == 0 || millis() - fuseLastFixMs > FUSE_ZUPT_FIX_MS) {
    fuseStopped = false;          // the evidence has gone stale; re-earn it
    return;
  }
  float H[2][FUSE_NX];
  memset(H, 0, sizeof(H));
  H[0][FX_V] = 1.0f;
  float r[2] = {-fuseX[FX_V], 0.0f};
  float R[2][2] = {{FUSE_SIG_ZUPT * FUSE_SIG_ZUPT, 0.0f}, {0.0f, 0.0f}};
  // Through fuseUpdate like every other correction, which means it also
  // clears fuseConsecGated on success. That counter is already too weak to
  // carry the position lockout on its own - which is precisely why
  // fusePosGatedRun exists - and this update never touches fusePosGatedRun,
  // so the divergence recovery is unaffected by adding a third caller here.
  if (fuseUpdate(H, r, R, 1)) fuseZuptCount++;
}

// One GPS epoch: position, Doppler speed, and course when fast enough to mean
// anything. Called from the $GPRMC branch, which is the sentence carrying all
// three self-consistently - taking position from GGA and speed from the
// previous RMC would compare channels 50 ms apart.
static void fuseUpdateGps(double lat, double lon, float speedMph,
                          float courseDeg, float altM, uint8_t fixQual) {
  if (fixQual == 0 || (lat == 0.0 && lon == 0.0)) return;
  fuseLastFixMs = millis();
  const float v = speedMph * MPH_TO_MS_F;

  // Vertical, GPS only. Done first and unconditionally, so altitude keeps
  // filtering even if the horizontal filter is mid-recovery.
  if (!fuseAltReady) {
    fuseAlt = altM;
    fuseClimb = 0.0f;
    fuseAltReady = true;
  } else {
    // dt is one GPS epoch, taken as nominal rather than timed: the altitude
    // channel is far too noisy for the difference to matter.
    const float dt = 0.05f;
    fuseAlt += fuseClimb * dt;
    const float p00 = fuseAltP[0][0] + dt * (fuseAltP[1][0] + fuseAltP[0][1])
                      + dt * dt * fuseAltP[1][1] + FUSE_Q_ALT * dt;
    const float p01 = fuseAltP[0][1] + dt * fuseAltP[1][1];
    const float p11 = fuseAltP[1][1] + FUSE_Q_CLIMB * dt;
    const float s = p00 + FUSE_SIG_ALT * FUSE_SIG_ALT;
    const float k0 = p00 / s, k1 = p01 / s;
    const float res = altM - fuseAlt;
    fuseAlt += k0 * res;
    fuseClimb += k1 * res;
    fuseAltP[0][0] = (1.0f - k0) * p00;
    fuseAltP[0][1] = (1.0f - k0) * p01;
    fuseAltP[1][0] = p01 - k1 * p00;
    fuseAltP[1][1] = p11 - k1 * p01;
  }

  if (!fuseReady) {
    fuseReset(lat, lon, v, courseDeg);
    return;
  }

  const float nGps = (float)((lat - fuseOriginLat) * fuseMetresPerLat);
  const float eGps = (float)((lon - fuseOriginLon) * fuseMetresPerLon);

  // Has the fix left a circle of FUSE_ZUPT_R_M metres in the last
  // FUSE_ZUPT_HOLD_MS? Maintained here and read by fuseZeroSpeed per IMU
  // sample, because the fix arrives at 20 Hz and the drift it exists to stop
  // accumulates at 40.
  {
    const uint32_t nowMs = millis();
    const float dn = nGps - fuseZuptAncN, de = eGps - fuseZuptAncE;
    if (speedMph > FUSE_ZUPT_MAX_MPH) {
      // The Doppler saying the car moves is unambiguous, so this does not
      // merely fail to arm - it drops the anchor outright.
      fuseZuptAnchored = false;
      fuseStopped = false;
    } else if (!fuseZuptAnchored ||
               dn * dn + de * de > FUSE_ZUPT_R_M * FUSE_ZUPT_R_M) {
      fuseZuptAncN = nGps;
      fuseZuptAncE = eGps;
      fuseZuptAncMs = nowMs;
      fuseZuptAnchored = true;
      fuseStopped = false;      // the hold starts from here, not from before
    } else {
      fuseStopped = (nowMs - fuseZuptAncMs >= FUSE_ZUPT_HOLD_MS);
    }
  }

  // Position. A filter 180 m out is not going to be argued back by a gated
  // correction - even a reopened covariance cannot make that innovation pass,
  // so it would stay lost for the rest of the session. Take the fix as truth
  // and start again from it.
  if (fusePosGatedRun > FUSE_GATE_LOCKOUT || fuseForceReinit) {
    fuseX[FX_N] = nGps;
    fuseX[FX_E] = eGps;
    // THE HEADING IS NOT RE-SEEDED HERE, which was tried. Reopening
    // P[FX_PSI] to (45 deg)^2 lets the course updates pull psi back inside a
    // second, and taking the course directly measured identically on TLM002 -
    // 99.4% of fixes usable, 1.7 m median, two restarts - either way. The
    // restart therefore stays exactly the path the lockout already used.
    fuseP[FX_N][FX_N] = 100.0f;
    fuseP[FX_E][FX_E] = 100.0f;
    fuseP[FX_V][FX_V] = 9.0f;
    fuseP[FX_PSI][FX_PSI] = (45.0f * RAD_PER_DEG_F) * (45.0f * RAD_PER_DEG_F);
    fuseP[FX_BG][FX_BG] = FUSE_P_BG_INIT;
    fuseP[FX_BA][FX_BA] = 0.25f;
    fuseConsecGated = 0;
    fusePosGatedRun = 0;
    fuseDiverged++;
    Serial.println(fuseForceReinit
      ? F("FUSE: lap engine disowned the fused position - restarting from the fix")
      : F("FUSE: position gated too long - restarting from the fix"));
    fuseForceReinit = false;
  } else {
    float H[2][FUSE_NX];
    memset(H, 0, sizeof(H));
    H[0][FX_N] = 1.0f;
    H[1][FX_E] = 1.0f;
    // Compare at the epoch the fix actually describes, by propagating the
    // state BACK over the measured lag.
    const float cs = cosf(fuseX[FX_PSI]), sn = sinf(fuseX[FX_PSI]);
    const float back = fuseX[FX_V] * fuseCal.gpsLag;
    float r[2] = {nGps - (fuseX[FX_N] - back * cs),
                  eGps - (fuseX[FX_E] - back * sn)};
    float R[2][2] = {{fuseCal.sigPos * fuseCal.sigPos, 0.0f},
                     {0.0f, fuseCal.sigPos * fuseCal.sigPos}};
    // Same reasoning as the speed bound: metres, not sigmas.
    if (r[0] * r[0] + r[1] * r[1] < FUSE_REJECT_POS * FUSE_REJECT_POS) {
      fuseUpdate(H, r, R, 2);
      fusePosGatedRun = 0;          // a position fix was actually used
    } else {
      fuseGated++;
      fuseConsecGated++;
      fusePosGatedRun++;            // only a POSITION fix clears this
    }
  }

  // Doppler speed. The sanity test is a bound in m/s, NOT on the normalised
  // innovation, and that distinction was worth finding: with a chi-square
  // threshold, a speed state 1.4 m/s out already fails at 25x the gate and the
  // update is dropped - so the one measurement that could pull it back is the
  // one thrown away, and it never recovers. Spliced NMEA reaches 3.4 million
  // mph, so a physical bound still catches everything it needs to.
  if (fabsf(v - fuseX[FX_V]) < FUSE_REJECT_SPD) {
    float H[2][FUSE_NX];
    memset(H, 0, sizeof(H));
    H[0][FX_V] = 1.0f;
    float r[2] = {v - fuseX[FX_V], 0.0f};
    float R[2][2] = {{fuseCal.sigSpd * fuseCal.sigSpd, 0.0f}, {0.0f, 0.0f}};
    fuseUpdate(H, r, R, 1);
  } else {
    fuseGated++;
  }

  if (fuseX[FX_V] >= FUSE_MIN_SPEED_FOR_COURSE) {
    float H[2][FUSE_NX];
    memset(H, 0, sizeof(H));
    H[0][FX_PSI] = 1.0f;
    float r[2] = {fuseWrap(courseDeg * RAD_PER_DEG_F - fuseX[FX_PSI]), 0.0f};
    const float sc = fuseCal.sigCrs * RAD_PER_DEG_F;
    float R[2][2] = {{sc * sc, 0.0f}, {0.0f, 0.0f}};
    fuseUpdate(H, r, R, 1);
  }
}

// ---- boot bias measurement ------------------------------------------------
// Averages the gyro and the two horizontal accelerometer channels while the car
// is demonstrably still. The rig boots stationary in practice - real logs show
// ~36 s of stillness before anything moves - and five seconds is plenty. If the
// car IS moving at boot this never completes, the compiled defaults stand, and
// the filter's own bias state picks up the difference more slowly.
static void fuseCollectStill(const int16_t* gyro, const int16_t* accel) {
  if (fuseBiasDone) return;
  // Stillness is about VARIATION, not absolute value, so each sample is tested
  // against the running mean of the samples already accepted - not against the
  // raw counts and not against the loaded bias prior.
  //
  // Both of those were tried and both are wrong. Raw counts include the bias
  // itself, so a unit with a 173-count bias spends most of its motion budget
  // standing still. Testing against fuseCal.bg looks like the fix until the
  // prior is ZERO, which is exactly what a fresh install or CAL DEFAULTS gives
  // you - then the bias fails its own test and the window never closes at all.
  // Measured here as a calibration that simply never finished.
  //
  // Against the running mean the test is independent of any prior, and the
  // bench measures p50 6, p99 14, max 105 counts of deviation while stationary.
  float gm = 0.0f;
  if (fuseStillCount > 0) {
    const float inv = 1.0f / (float)fuseStillCount;
    gm = fabsf((float)gyro[0] - fuseStillG[0] * inv)
       + fabsf((float)gyro[1] - fuseStillG[1] * inv)
       + fabsf((float)gyro[2] - fuseStillG[2] * inv);
  }   // the first sample of a window seeds the mean and is always accepted
  // LAP_MIN_SPEED_MPH, not 1.0. That constant is this receiver's MEASURED
  // stationary ceiling: parked with a 9-satellite fix, ground speed ran mean
  // 0.66, p99 2.18 and max 2.87 mph. A 1.0 mph gate therefore sits inside the
  // noise and fired constantly - and because GPS motion resets the window
  // outright, every blip destroyed the whole accumulation. THAT, not the gyro,
  // is what made the window take 21.8 s with 19 restarts on a bench whose gyro
  // deviation never exceeds 105 counts and is p99 14.
  const bool moving = gpsSpeedKnots * KNOTS_TO_MPH > LAP_MIN_SPEED_MPH;
  if (gm > FUSE_STILL_GYRO_MAX || moving) {
    // Pause, do not restart. Only a sustained run of failures - or any GPS
    // speed at all, which is unambiguous - means the car actually moved.
    if (++fuseStillStrikes >= FUSE_STILL_RESET_RUN || moving) {
      if (fuseStillCount > 0) fuseStillResets++;
      fuseStillCount = 0;
      fuseStillG[0] = fuseStillG[1] = fuseStillG[2] = 0.0f;
      fuseStillA[0] = fuseStillA[1] = fuseStillA[2] = 0.0f;
      fuseStillStrikes = 0;
    }
    return;
  }
  fuseStillStrikes = 0;
  if (fuseStillCount == 0) fuseStillStartMs = millis();
  for (uint8_t i = 0; i < 3; i++) {
    fuseStillG[i] += (float)gyro[i];
    fuseStillA[i] += (float)accel[i];
  }
  fuseStillCount++;
  if (fuseStillCount >= FUSE_STILL_SAMPLES &&
      millis() - fuseStillStartMs >= FUSE_STILL_MS) {
    const float inv = 1.0f / (float)fuseStillCount;
    // Straight into the live calibration, DELIBERATELY OVERWRITING whatever
    // CAL or CAL.TXT supplied. Gyro bias is the one calibrated quantity that
    // moves with temperature between the bench and the grid, so the freshest
    // measurement wins and an uploaded BG is only a fallback for a car that
    // boots already moving. Expect a read-back to differ here; it is the one
    // group the car is entitled to change on its own.
    for (uint8_t i = 0; i < 3; i++) fuseCal.bg[i] = fuseStillG[i] * inv;
    int16_t mean[3];
    for (uint8_t i = 0; i < 3; i++) mean[i] = (int16_t)(fuseStillA[i] * inv);

    // UP, FROM THE GRAVITY WE JUST AVERAGED. At rest the accelerometer reads
    // -g_vec, which points up, so this is a direct measurement and not an
    // estimate. Do it BEFORE the offsets below, because they are defined
    // against the triad.
    //
    // Why this is the important line in the file: the uploaded CAL UP was 61.2
    // degrees stale at Chuckwalla, which leaked -5.5 m/s^2 of gravity into
    // "forward" and took the speed state to 23,817 mph. Measuring UP here makes
    // that leak identically zero, because forward and lateral are by
    // construction perpendicular to the gravity we just measured.
    if (!fuseTriadLock) {
      const float c0 = (float)mean[0] - fuseCal.ba[0];
      const float c1 = (float)mean[1] - fuseCal.ba[1];
      const float c2 = (float)mean[2] - fuseCal.ba[2];
      const float ax = fuseCal.Ta[0][0] * c0 + fuseCal.Ta[0][1] * c1
                     + fuseCal.Ta[0][2] * c2;
      const float ay = fuseCal.Ta[1][0] * c0 + fuseCal.Ta[1][1] * c1
                     + fuseCal.Ta[1][2] * c2;
      const float az = fuseCal.Ta[2][0] * c0 + fuseCal.Ta[2][1] * c1
                     + fuseCal.Ta[2][2] * c2;
      const float n = sqrtf(ax * ax + ay * ay + az * az);
      if (n > 0.5f * FUSE_G0 && n < 1.5f * FUSE_G0) {
        // How far the card's triad had drifted, as a diagnostic - this is the
        // number that would have caught Chuckwalla before the session.
        const float dot = (ax * fuseCal.up[0] + ay * fuseCal.up[1]
                           + az * fuseCal.up[2]) / n;
        fuseTriadUpVsCal = acosf(dot > 1.0f ? 1.0f
                                 : (dot < -1.0f ? -1.0f : dot)) / RAD_PER_DEG_F;
        fuseCal.up[0] = ax / n;
        fuseCal.up[1] = ay / n;
        fuseCal.up[2] = az / n;
        fuseTriadG = n;          // the measured |g|, used as the constant
        fuseTriadBasis();
        fuseTriadClear();
        fuseTriadUpReady = true;
        // fwd/lat are not known yet. Seed them with the basis so nothing reads
        // a stale mount vector in the meantime; fuseTriadReady stays false, so
        // the filter does not use the accelerometer until forward is solved.
        for (uint8_t i = 0; i < 3; i++) {
          fuseCal.fwd[i] = fuseTriadE1[i];
          fuseCal.lat[i] = fuseTriadE2[i];
        }
        Serial.print(F("TRIAD: up measured ["));
        Serial.print(fuseCal.up[0], 4); Serial.print(' ');
        Serial.print(fuseCal.up[1], 4); Serial.print(' ');
        Serial.print(fuseCal.up[2], 4);
        Serial.print(F("], |g| "));
        Serial.print(n, 3);
        Serial.print(F(" m/s^2, "));
        Serial.print(fuseTriadUpVsCal, 2);
        Serial.println(F(" deg from CAL UP - now driving to find forward"));
      } else {
        Serial.print(F("TRIAD: |g| implausible ("));
        Serial.print(n, 2);
        Serial.println(F(" m/s^2) - keeping CAL UP"));
      }
    }

    float af, al, au;
    fuseAccelAxes(mean, &af, &al, &au);

    // HAND OVER from the bias state, do not stack on top of it. The filter has
    // been running since the first fix with no offset applied, so x[BA] has
    // already absorbed this very tilt - on the bench it reached -2.29 m/s^2
    // against an offset of -2.338. Applying the offset without crediting the
    // state subtracts the same gravity leak TWICE, which steps a_long by the
    // full 2.3 m/s^2 in the wrong direction: the measured symptom was fused
    // speed climbing to 4.4 mph on a stationary bench while the gated count
    // ran from 21 to 219.
    //
    // a_long must be continuous across this instant:
    //     before  a_long = af - BA_old
    //     after   a_long = af - off - BA_new
    // so BA_new = BA_old - off. The offset is the better measurement of the
    // two - 200 averaged samples against a state that also absorbs real
    // longitudinal acceleration - so its uncertainty drops as well.
    // With UP taken from this same gravity average, af and al are zero to
    // within the accelerometer's own noise - there is no tilt left to
    // compensate, which is the point. They are still applied, because they are
    // then exactly the residual horizontal accelerometer bias, and because
    // CAL TRIADLOCK leaves the old wrong-UP path in place where they matter.
    fuseX[FX_BA] -= af;
    fuseP[FX_BA][FX_BA] = 0.01f;
    fuseAccelOffFwd = af;
    fuseAccelOffLat = al;
    fuseBiasDone = true;
    Serial.print(F("FUSE bias: gyro "));
    Serial.print(fuseCal.bg[0], 1); Serial.print(' ');
    Serial.print(fuseCal.bg[1], 1); Serial.print(' ');
    Serial.print(fuseCal.bg[2], 1);
    Serial.print(F(" counts, accel fwd/lat "));
    Serial.print(fuseAccelOffFwd, 3); Serial.print('/');
    Serial.print(fuseAccelOffLat, 3);
    Serial.print(F(" m/s^2, |g| along up "));
    Serial.print(au, 3);
    Serial.print(F(", restarts "));
    Serial.println(fuseStillResets);
  }
}

// The filter's own position and speed, derived on demand rather than read from
// the published fused* channels. Those are refreshed once per telemetry frame
// by fuseOutputs(), so by the time the lap engine runs they can be up to 25 ms
// stale - which at 30 mph is a third of a metre of start/finish line.
static bool fuseFix(double* lat, double* lon, float* mph) {
  if (!fuseReady) return false;
  *lat = fuseOriginLat + (double)fuseX[FX_N] / fuseMetresPerLat;
  *lon = fuseOriginLon + (double)fuseX[FX_E] / fuseMetresPerLon;
  *mph = fuseX[FX_V] * MS_TO_MPH_F;
  return true;
}

// ---- published outputs ----------------------------------------------------
// Body rates are the RIGHT-HANDED vehicle-frame rates of estimator.md section
// 1: roll about +X (forward), pitch about +Y (LEFT), yaw about +Z (up). Because
// +Y points left, positive pitch is nose-DOWN and positive yaw is turning LEFT.
// These are the triad rates as they come, with no sign flip: the flip belongs
// to the heading state alone, which is a clockwise compass bearing and so runs
// opposite to a right-handed rotation about up.
static void fuseOutputs(void) {
  float gf, gl, gu;
  fuseGyroAxes(ang_rate, &gf, &gl, &gu);
  const float kd = 1.0f / RAD_PER_DEG_F;               // rad/s -> deg/s
  fusedRollRate  = gf * kd;
  fusedPitchRate = gl * kd;
  fusedYawRate   = gu * kd;

  float af, al;
  fuseAccelAtCom(accel_lin, &af, &al);
  fusedAccelLong = (af - fuseAccelOffFwd) - fuseX[FX_BA];
  fusedAccelLat  = al - fuseAccelOffLat;

  if (fuseReady) {
    fusedSpeedMph = fuseX[FX_V] * MS_TO_MPH_F;
    fusedLatDeg = fuseOriginLat + (double)fuseX[FX_N] / fuseMetresPerLat;
    fusedLonDeg = fuseOriginLon + (double)fuseX[FX_E] / fuseMetresPerLon;
  } else {
    fusedSpeedMph = 0.0f;
    fusedLatDeg = 0.0;
    fusedLonDeg = 0.0;
  }
  fusedAltM = fuseAltReady ? fuseAlt : 0.0f;
}


// ---- calibration over the radio, and on the card --------------------------
// The PC measures what a car cannot (per-axis scale, cross-axis misalignment,
// the lever arm) and sends the result here. Three rules shape the format:
//
//  1. ONE DIRECTION ONLY. Everything on the wire is counts -> SI. The PC does
//     any inversion before sending, so there is a single place to get it wrong
//     rather than one at each end.
//  2. EVERY LINE IS ACKED, and a line that fails its own checksum is refused.
//     A calibration corrupted in flight is worse than no calibration: it would
//     be accepted silently and quietly wreck every channel downstream.
//  3. IT SURVIVES A POWER CYCLE. Without that the car would need re-calibrating
//     from the pit wall after every restart, which in a race is the same as not
//     having the feature. CAL SAVE writes CAL.TXT; boot reads it back.
//
// Commands, all on Serial1:
//   CAL?             -> dump the live set as CAL lines (the same ones it eats)
//   CAL <key> <v..>  -> set one group, reply "!CAL,<key>,ok"
//   CAL SAVE         -> write CAL.TXT
//   CAL LOAD         -> re-read CAL.TXT
//   CAL DEFAULTS     -> back to the compiled set (does not touch the card)
//
// Track definition, from the GUI's Track Editor (see handleTrkCommand):
//   TRK              -> !TRK,<valid>,<name>,<n>,<spacing>,<length>,<window>,
//                       <sfLat>,<sfLon>,<sfHdg>,<sfHalfWidth>,<staged>
//   TRK NEW ...      -> begin an upload; 11 fields, see handleTrkCommand
//   TRK PT <i> ...   -> up to 8 x/y pairs, starting at point <i>
//   TRK END <crc>    -> commit if the payload CRC matches, and save to the card
//   TRK LOAD         -> re-read the card copy
//   TRK CLEAR        -> forget it and delete the card copy
//   CAL TRIADLOCK 1  -> stop learning the mount triad, keep the loaded one
//   CAL TRIADLOCK 0  -> learn it again from boot (clears the accumulator)
//   CAL TRIAD?       -> !TRIADSTAT,state,n,gain,upVsCalDeg,upNorm,
//                       fwd[3],lat[3],up[3]   (upNorm ~1 = healthy solve)
//                       state 0 = waiting, 1 = solved, 2 = locked
//
// Keys and their value counts:
//   MG 9   gyro  matrix, row major, counts -> rad/s
//   TA 9   accel matrix, row major, counts -> m/s^2
//   BG 3   gyro bias, counts          BA 3   accel bias, counts
//   FWD 3  LAT 3  UP 3                mount triad, IMU axes
//   R 3    CoM -> IMU, vehicle axes, metres
//   LAG 1  GPS latency, s
//   SIG 3  position m, speed m/s, course deg
//
// An optional "*XXXX" suffix is the same CRC16 the telemetry lines carry, over
// everything between the start of the command and the '*'.
#define CAL_FILE "CAL.TXT"

static bool calParseFloats(const char* p, float* out, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    while (*p == ' ' || *p == ',') p++;
    if (!*p) return false;
    char* end = nullptr;
    const float v = strtof(p, &end);
    if (end == p || !isfinite(v)) return false;
    out[i] = v;
    p = end;
  }
  return true;
}

// Writes "KEY v1 v2 .." to either Serial1 or an open file, so the dump and the
// saved file cannot drift apart - they are produced by the same code.
static void calEmit(Print* out, const char* key, const float* v, uint8_t n,
                    uint8_t digits) {
  out->print(F("CAL "));
  out->print(key);
  for (uint8_t i = 0; i < n; i++) {
    out->print(' ');
    out->print(v[i], digits);
  }
  out->println();
}

// Drains the radio's TX buffer, but only when dumping to it. The 128-byte ring
// is smaller than one MG line, so a dump leaves the writer spinning against the
// interrupt that empties it while the 40 Hz telemetry keeps queueing behind.
// Letting each line land before starting the next costs about a millisecond a
// line and removes the overlap entirely; without it the first and longest line
// of a dump went missing roughly one request in four.
static void calFlush(Print* out) {
  if (out == (Print*)&Serial1) Serial1.flush();
}

static void calDump(Print* out) {
  // Twelve DECIMAL places, not nine, for the two matrices. Arduino's print()
  // takes decimals rather than significant figures, and these entries are of
  // order 1e-4 and 1e-3 - at nine decimals the dump carries only five or six
  // significant figures, so a read-back would never match what was sent and
  // a save/restore cycle would quietly lose precision. Everything else is of
  // order one and needs far fewer.
  calEmit(out, "MG",  &fuseCal.Mg[0][0], 9, 12);  calFlush(out);
  calEmit(out, "TA",  &fuseCal.Ta[0][0], 9, 12);  calFlush(out);
  // Five decimals, not three. These are of order 100 counts, so three leaves
  // only six significant figures and a read-back of -113.507565 comes back as
  // -113.508 - a 4.4e-4 count difference, which is 5e-7 g and utterly
  // irrelevant physically, but it exceeds the one-part-in-a-million tolerance
  // the ground station compares with and would report BA as differing after
  // every single upload. A warning that always fires is a warning nobody reads.
  calEmit(out, "BG",  fuseCal.bg, 3, 5);          calFlush(out);
  calEmit(out, "BA",  fuseCal.ba, 3, 5);          calFlush(out);
  calEmit(out, "FWD", fuseCal.fwd, 3, 6);         calFlush(out);
  calEmit(out, "LAT", fuseCal.lat, 3, 6);         calFlush(out);
  calEmit(out, "UP",  fuseCal.up, 3, 6);          calFlush(out);
  calEmit(out, "R",   fuseCal.r, 3, 4);           calFlush(out);
  calEmit(out, "LAG", &fuseCal.gpsLag, 1, 4);     calFlush(out);
  float sig[3] = {fuseCal.sigPos, fuseCal.sigSpd, fuseCal.sigCrs};
  calEmit(out, "SIG", sig, 3, 4);                 calFlush(out);
}

// Applies one "KEY v1 v2 .." line. Returns the key on success, nullptr if the
// key is unknown or the values do not parse.
static const char* calApply(const char* line) {
  const char* p = line;
  while (*p == ' ') p++;
  struct { const char* key; uint8_t len; float* dst; uint8_t n; } MAP[] = {
    {"MG",  2, &fuseCal.Mg[0][0], 9},
    {"TA",  2, &fuseCal.Ta[0][0], 9},
    {"BG",  2, fuseCal.bg,  3},
    {"BA",  2, fuseCal.ba,  3},
    {"FWD", 3, fuseCal.fwd, 3},
    {"LAT", 3, fuseCal.lat, 3},
    {"UP",  2, fuseCal.up,  3},
    {"R",   1, fuseCal.r,   3},
    {"LAG", 3, &fuseCal.gpsLag, 1},
  };
  for (uint8_t i = 0; i < sizeof(MAP) / sizeof(MAP[0]); i++) {
    const uint8_t L = MAP[i].len;
    if (strncasecmp(p, MAP[i].key, L) != 0) continue;
    if (p[L] != ' ' && p[L] != '\0') continue;     // "LAT" must not match "LA"
    float tmp[9];
    if (!calParseFloats(p + L, tmp, MAP[i].n)) return nullptr;
    memcpy(MAP[i].dst, tmp, MAP[i].n * sizeof(float));
    return MAP[i].key;
  }
  if (strncasecmp(p, "SIG", 3) == 0 && (p[3] == ' ' || p[3] == '\0')) {
    float tmp[3];
    if (!calParseFloats(p + 3, tmp, 3)) return nullptr;
    // Guard the sigmas: a zero or negative one makes R singular and the first
    // update divides by zero, which takes the whole filter with it.
    if (tmp[0] <= 0.0f || tmp[1] <= 0.0f || tmp[2] <= 0.0f) return nullptr;
    fuseCal.sigPos = tmp[0];
    fuseCal.sigSpd = tmp[1];
    fuseCal.sigCrs = tmp[2];
    return "SIG";
  }
  return nullptr;
}

static bool calSave(void) {
  if (!sdReady && !sdBegin()) return false;
  File f = sdCreate(DIR_CONFIG, CAL_FILE);
  if (!f) return false;
  f.println(F("# tsl_daq fusion calibration. Written by CAL SAVE; read at boot."));
  f.println(F("# Matrices are counts -> SI, row major. Edit with care."));
  calDump(&f);
  f.close();
  return true;
}

// Reads CAL.TXT if it exists. Called once at boot, AFTER the compiled defaults
// are in place, so a missing or partial file degrades to those rather than to
// zeros - a zeroed triad would read every acceleration as nothing at all.
static uint8_t calLoad(void) {
  if (!sdReady && !sdBegin()) return 0;
  char* cp = sdFound(DIR_CONFIG, CAL_FILE);
  if (!SD.exists(cp)) return 0;
  File f = SD.open(cp, FILE_READ);
  if (!f) return 0;
  char line[200];
  uint8_t n = 0;
  while (f.available()) {
    uint8_t i = 0;
    while (f.available() && i < sizeof(line) - 1) {
      const char c = (char)f.read();
      if (c == '\n') break;
      if (c != '\r') line[i++] = c;
    }
    line[i] = '\0';
    const char* p = line;
    while (*p == ' ') p++;
    if (*p == '#' || !*p) continue;
    if (strncasecmp(p, "CAL ", 4) == 0) p += 4;
    if (calApply(p)) n++;
  }
  f.close();
  return n;
}

static void handleCalCommand(const char* line) {
  const char* a = line + 3;                 // past "CAL"
  if (*a == '?') {
    calDump(&Serial1);
    Serial1.println(F("!ENDCAL"));
    return;
  }
  while (*a == ' ') a++;
  if (!*a) {
    calDump(&Serial1);
    Serial1.println(F("!ENDCAL"));
    return;
  }

  // Optional NMEA-style checksum. Present means it is CHECKED, and a mismatch
  // refuses the line: a calibration corrupted in flight would otherwise be
  // accepted silently, and every channel downstream would be quietly wrong.
  char body[200];
  strncpy(body, a, sizeof(body) - 1);
  body[sizeof(body) - 1] = '\0';
  char* star = strrchr(body, '*');
  if (star && strlen(star) == 5) {
    *star = '\0';
    const uint16_t want = (uint16_t)strtoul(star + 1, nullptr, 16);
    const uint16_t got = crc16((const uint8_t*)body, (uint16_t)strlen(body));
    if (want != got) {
      Serial1.print(F("!ERR,CAL checksum "));
      Serial1.print(got, HEX);
      Serial1.print(F(" wanted "));
      Serial1.println(want, HEX);
      return;
    }
  }

  if (strncasecmp(body, "SAVE", 4) == 0) {
    Serial1.println(calSave() ? F("!CAL,SAVE,ok") : F("!ERR,CAL save failed"));
    return;
  }
  if (strncasecmp(body, "LOAD", 4) == 0) {
    const uint8_t n = calLoad();
    Serial1.print(F("!CAL,LOAD,"));
    Serial1.println(n);
    return;
  }
  if (strncasecmp(body, "TRIADLOCK", 9) == 0) {
    const char* v = body + 9;
    while (*v == ' ') v++;
    fuseTriadLock = (*v == '1' || *v == 'y' || *v == 'Y');
    if (fuseTriadLock) {
      // Stop learning and keep whatever FWD/LAT/UP is loaded. For a mount that
      // genuinely does not move, or to reproduce an old session exactly.
      fuseTriadReady = false;
      Serial1.println(F("!CAL,TRIADLOCK,1"));
      Serial.println(F("TRIAD: locked to the loaded triad, not learning"));
    } else {
      fuseTriadClear();
      fuseTriadReady = false;
      fuseTriadReseeded = false;
      Serial1.println(F("!CAL,TRIADLOCK,0"));
      Serial.println(F("TRIAD: learning, accumulator cleared"));
    }
    return;
  }
  if (strncasecmp(body, "TRIAD?", 6) == 0 ||
      strncasecmp(body, "TRIAD ?", 7) == 0) {
    Serial1.print(F("!TRIADSTAT,"));
    Serial1.print(fuseTriadLock ? 2 : (fuseTriadReady ? 1 : 0));
    Serial1.print(','); Serial1.print(fuseTriadN);
    Serial1.print(','); Serial1.print(fuseTriadGain, 3);
    Serial1.print(','); Serial1.print(fuseTriadUpVsCal, 2);
    Serial1.print(','); Serial1.print(fuseTriadUpNorm, 3);
    for (uint8_t i = 0; i < 3; i++) { Serial1.print(','); Serial1.print(fuseCal.fwd[i], 5); }
    for (uint8_t i = 0; i < 3; i++) { Serial1.print(','); Serial1.print(fuseCal.lat[i], 5); }
    for (uint8_t i = 0; i < 3; i++) { Serial1.print(','); Serial1.print(fuseCal.up[i], 5); }
    Serial1.println();
    return;
  }
  if (strncasecmp(body, "DEFAULTS", 8) == 0) {
    fuseCalDefaults();
    // The triad is learned, not configured, so a reset has to drop what was
    // learned too - otherwise CAL DEFAULTS leaves a mount vector in place that
    // nothing on the card accounts for.
    fuseTriadClear();
    fuseTriadReady = false;
    fuseTriadUpReady = false;
    fuseTriadReseeded = false;
    Serial1.println(F("!CAL,DEFAULTS,ok"));
    return;
  }
  const char* key = calApply(body);
  if (!key) {
    Serial1.println(F("!ERR,CAL bad key or value count"));
    return;
  }
  Serial1.print(F("!CAL,"));
  Serial1.print(key);
  Serial1.println(F(",ok"));
}

/* ----= Lap timing and predictive delta =--- */
// Distance into the lap comes from integrating GPS ground speed, not from
// projecting onto a centreline. That needs no track geometry beyond the
// start/finish line itself - a new venue is four numbers, not kilobytes of
// curve - and the error is small and self-limiting: Doppler speed is good to
// about 0.05 m/s, so a 90 s lap drifts ~4.5 m in 675, and it resets every lap.
// Both the reference and the current lap are measured the same way, so the
// comparison stays fair even where the absolute distance is slightly off.

#define REF_STEP_M        10.0f    // reference profile resolution
#define REF_MAX_POINTS      600    // 6 km of track at REF_STEP_M
#define LAP_MIN_SECONDS    15.0f   // ignore a "lap" shorter than this
#define LAP_ARM_METRES    100.0f   // must get this far from the line to re-arm
// A lap may set the reference or a session best only if the car crossed the
// line at least this fast at both ends: 1 m of position error is 0.45 s here
// and 1.5 s at 1.5 mph. Slower laps are still counted.
#define LAP_RECORD_MPH      5.0f
#define LAP_FIX_GAP_MS     2000    // this long without a fix: position lost
#define LAP_CROSS_GAP_MS    500    // a crossing between fixes further apart is a guess
// LAP_MIN_SPEED_MPH is defined up with the globals: the fusion still-window
// needs the same figure and is compiled before this point.

// Ground speed is sanitised before it is integrated, because the integrator has
// no way to recover from a bad sample: the error stays in lapDist for the rest
// of the lap and corrupts the delta and the prediction with it.
//
// This is not hypothetical. In the recorded testbed drive (TLM004, 23213 fixes)
// SEVEN samples - 0.03% - carried 97.3% of the total integrated distance, the
// worst reading 3411809 mph from a spliced NMEA line. Unfiltered, the 4 real
// laps still timed correctly but lapDist reached 104 km and the predicted lap
// time came out at 171 s against a true 89 s.
//
// A ceiling alone would miss a plausible-looking spike, so the sample is also
// slew-limited. Both numbers come from that log: no real fix exceeded 200 mph,
// and on clean samples the p99.9 change rate was 46 mph/s with the rejection
// rate flat between 80 and 120 - so 80 sits above real driving and below the
// junk. Limiting rather than rejecting matters: a rejected sample would stall
// the estimate through a genuine hard acceleration, whereas a limiter tracks it
// and merely caps how fast it can follow.
#define LAP_SPEED_MAX_MPH   200.0f
// Consecutive impossible fixes before the jump gate decides its own anchor is
// the problem and re-anchors. Five is ~0.25 s at 20 Hz: long enough that a
// real spike is ignored, short enough that a bad anchor cannot cost a lap.
#define LAP_BADFIX_RUN      5
// Consecutive fixes on which the fused position disagrees with the receiver by
// more than the filter's own reject radius before the lap engine stops waiting
// and asks the filter to restart from the fix. 25 fixes is ~2.5 s at 10 Hz -
// far longer than any transient, far shorter than the 491 s TLM002 spent lost.
#define LAP_FUSE_BAD_RUN    25
// How far the fused speed may sit from the Doppler and still be preferred.
// This is FUSE_REJECT_SPD (20 m/s) in mph, deliberately the same number the
// filter uses to judge the same quantity.
#define LAP_FUSE_SPD_MPH    44.7f
#define LAP_SPEED_SLEW_MPH_S 80.0f

// ---- a venue's centreline -------------------------------------------------
// There are no compiled-in centrelines any more, and no generated header to
// include. ONE venue's points live here at a time, read from its .TRK file
// into ctrkXi/ctrkYi below; every other venue's points stay on the card until
// the car turns out to be at it. That is what makes a season of circuits fit
// in 48 kB.
//
// A compiled table used to sit beside this as a fallback, in flash as float
// metres. It was deleted because a fallback that disagrees with the card is
// worse than no fallback: it loads silently, times laps, and the numbers are
// 123 m from the ones the GUI is drawing.
struct TrackMap {
  const char*    name;
  double         lat0, lon0;   // local frame origin
  double         mLat, mLon;   // metres per degree there
  const int16_t* xi;           // decimetres east of the origin
  const int16_t* yi;           // decimetres north of it
  uint16_t       n;
  float          spacing;      // metres between points
  float          length;       // closed-loop length
  // Half the projection search window, in POINTS. The GUI sets it to
  // 0.4 * the track's closest self-approach, because a wider window lets a
  // noisy fix snap onto the wrong leg where the track doubles back - which
  // moves s by hundreds of metres.
  uint16_t       halfWindow;
};

struct TrackLine {
  const char* name;
  double lat, lon;
  float  headingDeg;     // direction of travel ACROSS the line
  float  halfWidth;      // m either side of the point
};

// Both directions are separate entries: a lap run the other way is a different
// track as far as timing is concerned, and the heading is what tells them
// apart when the car crosses the same piece of tarmac.
//
// headingDeg IS THE DIRECTION OF TRAVEL, not the bearing the painted line
// runs along, and the two differ by 90 degrees. Get it wrong by more than 90
// and `along` points backwards across the line, so every pass goes + to - and
// the - to + test below can NEVER fire. There is no error message for that:
// the car simply never detects the venue, never starts a lap, and reports
// track -1 for the whole session.
//
// Chuckwalla shipped at 356.5/176.5, which is 97 degrees out - the line's own
// bearing rather than the crossing direction. MEASURED over 34 real crossings
// in four sessions (TLM015/016/017/019, both directions, reverse passes folded
// 180): 101.56 deg, circular sd 1.86. The table now carries that, and
// trackHeadingCheck() compares every entry against the centreline at boot so
// the next typo is loud.
//
// THERE IS NO COMPILED TABLE. A venue exists because /TRACKS holds a .TRK
// file for it, and that is the only way one enters this table.
//
// There used to be three sources: four compiled defaults, TRACKS.TXT laid
// over them, and each .TRK header laid over that - with the compiled
// centrelines as a fourth thing that could win when a venue's points were
// not resident. Every one of them was a chance for the car and the GUI to
// disagree in a way that looks like nothing at all, because a start/finish
// line that is wrong does not report an error: it just never fires, or fires
// in the wrong place, and the whole session has no lap times.
//
// That was not hypothetical. Read off the card the day this changed,
// TRACKS.TXT was overriding two of its own .TRK files - testbed_rev by 7.7 m
// and chuckwalla by 1.1 m and 0.889 degrees - with values that had been
// superseded in the GUI's masters weeks earlier. Nothing was wrong enough to
// notice and everything was wrong enough to matter.
//
// The cost of one source is that a card with no /TRACKS has no venues, which
// the boot banner says in as many words. That is the right failure: loud and
// at the paddock, rather than silent and at the first lap.

// Room for the venues on the card. 16 slots is 1.7 kB of SRAM now that each
// one remembers its own file; the centreline it projects onto is still the
// expensive part, and only ONE of those is resident at a time - see CTRK
// below.
#define TRACK_MAX 16

struct TrackSlot {
  TrackLine line;          // .name always points at this slot's own nameBuf
  char      nameBuf[20];
  // ---- the venue's own file on the card -----------------------------------
  // ALWAYS set: a venue is in this table because /TRACKS holds this file.
  // Everything below was read from that file's HEADER at boot and the 17 kB
  // of points was deliberately left on the card until the car turns out to be
  // at this venue. That is what makes a season's worth of circuits fit.
  char      file[13];      // 8.3, as the card spells it: "BWILL13.TRK"
  double    mapLat0, mapLon0;
  float     mapSpacing, mapLength;
  uint16_t  mapN;          // points promised by the header
  uint16_t  mapWindow;     // half the projection search, in points
  uint16_t  mapCrc;        // over the points; 0 = the file did not say
  float     secBound[2];   // sector boundaries, m into the lap; 0 = unset
  bool      mapBad;        // the file would not load - do not keep retrying
};
static TrackSlot trackSlot[TRACK_MAX];
static uint8_t   trackSlotN = 0;

// The "<name>" / "<name>_rev" convention that used to bind a venue to a
// compiled centreline is gone with the compiled centrelines. A .TRK file
// stores its points IN THE DIRECTION CARS GO, so the two directions of a
// circuit are two files and neither needs a reverse flag - which also means
// neither can be bound to the wrong one.

// Add or replace one venue. Replacing BY NAME is what makes the card file an
// override rather than an append-only list: "chuckwalla 33.75 ... 37.5 19.1"
// corrects the compiled entry instead of creating a second one that the
// auto-detect sweep would race against.
static bool trackSet(const char* name, double lat, double lon,
                     float hdg, float halfWidth) {
  if (!name || !*name) return false;
  if (!(fabs(lat) <= 90.0) || !(fabs(lon) <= 180.0)) return false;
  if (!(halfWidth >= 2.0f) || !(halfWidth <= 200.0f)) return false;
  if (!isfinite(hdg)) return false;
  int8_t at = -1;
  for (uint8_t i = 0; i < trackSlotN; i++)
    if (strcasecmp(trackSlot[i].nameBuf, name) == 0) { at = (int8_t)i; break; }
  if (at < 0) {
    if (trackSlotN >= TRACK_MAX) return false;
    at = (int8_t)trackSlotN++;
    // A fresh slot owns nothing. REPLACING one keeps its card file, so
    // re-reading a venue cannot accidentally detach its centreline - which is
    // what a re-scan does to every slot in the table.
    memset(&trackSlot[at].file, 0, sizeof(trackSlot[at].file));
    trackSlot[at].mapN = 0;
    trackSlot[at].mapCrc = 0;
    trackSlot[at].mapBad = false;
    trackSlot[at].secBound[0] = trackSlot[at].secBound[1] = 0.0f;
  }
  TrackSlot* sl = &trackSlot[at];
  strncpy(sl->nameBuf, name, sizeof(sl->nameBuf) - 1);
  sl->nameBuf[sizeof(sl->nameBuf) - 1] = '\0';
  sl->line.name = sl->nameBuf;          // never a pointer into the caller
  sl->line.lat = lat;
  sl->line.lon = lon;
  // Normalised here, once, so nothing downstream has to wonder.
  float h = fmodf(hdg, 360.0f);
  if (h < 0.0f) h += 360.0f;
  sl->line.headingDeg = h;
  sl->line.halfWidth = halfWidth;
  return true;
}

// Fixed size for the per-line crossing state, because the live venue count is
// a variable - the card decides it.
#define TRACK_SLOT_MAX TRACK_MAX
#define TRACK_NONE  0xFF

// ---- the resident card centreline -----------------------------------------
// ONE venue's points, read from its .TRK file, as int16 DECIMETRES east/north
// of that venue's own origin. 4 bytes a point against 8 for float metres,
// which is what makes a 4719-point Buttonwillow fit at all; the 0.1 m step is
// well under the +-0.5 m nearest-vertex quantisation the projection already
// carries at 1 m spacing, so it costs nothing measurable. +-3276.7 m from the
// origin is the limit, and the GUI's exporter checks it.
//
// 5200 points covers every venue in gui/tracks at 1 m spacing (Buttonwillow,
// the longest, is 4719) and costs 20.8 kB.
#define CTRK_MAX_POINTS 5200
#define CTRK_EXT        ".TRK"

static int16_t   ctrkXi[CTRK_MAX_POINTS];
static int16_t   ctrkYi[CTRK_MAX_POINTS];
static TrackMap  ctrkMap;
static uint8_t   ctrkSlot = TRACK_NONE;   // whose points are in SRAM, if any
static uint32_t  ctrkLoadMs = 0;          // how long the last load took
static uint8_t   ctrkFileN = 0;           // .TRK files found at boot

// An upload used to keep its own pair of slots, its own float copy of the
// centreline (9.6 kB of SRAM) and its own file format. It writes a .TRK now
// and the venue arrives through the same door as every other, so all of that
// is gone - including the 1200-point cap the float buffer imposed, which was
// coarser than the 1 m files on the card.

// How many venues exist right now: one per .TRK the card carries, and nothing
// else. The number comes from the card alone and changes only when the card
// or an upload does.
static uint8_t trackSlots(void) { return trackSlotN; }

static const TrackLine* trackLine(uint8_t i) {
  return (i < trackSlotN) ? &trackSlot[i].line : nullptr;
}

static const char* trackName(uint8_t i) {
  const TrackLine* t = trackLine(i);
  return t ? t->name : "?";
}

uint8_t  trackId = TRACK_NONE;      // detected or forced
bool     trackForced = false;       // GUI overrode the auto-detection

float    lapDistM = 0.0f;           // distance into the current lap
uint32_t lapStartMs = 0;
float    lapElapsedS = 0.0f;
uint32_t bestLapMs = 0;             // 0 = none yet
float    deltaBestS = 0.0f;
float    predictedLapS = 0.0f;
bool     refValid = false;
bool     refLocked = false;         // reference pinned by the GUI, not auto
// Declared here because lapComplete() sets it and the best-lap file handling
// that consumes it is defined after the lap engine - it needs TRACKS and
// refBest, which are here, and crc16, which is further up still.
extern bool bestSavePending;
extern bool refLoadPending;
extern char bestTrackName[20];
static void refService(void);
static void bestReport(void);

// Is the stored reference lap for the venue the car is at?
//
// BY NAME. A slot number is a position in a table assembled at boot from
// whatever *.TRK files are on the card, so the same number
// means a different circuit the moment a file is added, deleted or renamed -
// and BEST.DAT outlives every one of those edits. The reference is indexed by
// distance into the lap, so a mis-tagged one does not fail loudly: it hands
// the driver a confident delta against a lap that never happened here. That is
// the whole job of the tag, and a tag that can go stale cannot do it.
//
// An empty name means "any venue", which is a thing the GUI can deliberately
// upload. A name that matches nothing in the table - the venue's file has been
// taken off the card - matches no venue at all, which is the safe answer.
static bool bestHere(void) {
  if (!bestTrackName[0]) return true;
  if (trackId >= trackSlots()) return false;
  return strcasecmp(bestTrackName, trackName(trackId)) == 0;
}

static uint16_t refBest[REF_MAX_POINTS];   // elapsed ms/10 at each REF_STEP_M
static uint16_t refCur[REF_MAX_POINTS];
static uint16_t refBestCount = 0, refCurCount = 0;

static float    lineAlongPrev[TRACK_SLOT_MAX];
static uint32_t lineMsPrev[TRACK_SLOT_MAX];
static bool     lineHavePrev[TRACK_SLOT_MAX];
static bool     lapArmed = false;   // cleared on each crossing

// What the lap in progress is good for. The pit box can sit ON the line, and a
// parked car's position wanders 3-10 m, so the line may be crossed many times
// in one stop. Two rules follow, one generous and one strict (estimator.md
// section 10.1):
//   COUNT  any crossing, at any speed, once the car has been LAP_ARM_METRES
//          from the line measured BOTH ways round. A crossing counts at once.
//   RECORD (reference, session bests) only a lap that went all the way round
//          and crossed at LAP_RECORD_MPH or more at both ends.
static bool     lapAtLine = false;     // crossed, and not yet LAP_ARM_METRES away
static bool     lapStartClean = false; // began at the line, fast enough
static bool     lapMapped = false;     // distance comes from a centreline
static bool     lapLost = false;       // the fix dropped out during this lap
static uint8_t  lapSeen = 0;           // bit 0: 20-45% round; bit 1: then 55-80%
// An automatic detection can be wrong - parked beside the line, noise crosses
// it either way - so the other direction may still replace it until a full lap.
static bool     trackSettled = false;
// The latest crossing too slow to detect a track by; 0 = none. Used if the car
// then pulls away from the line, so leaving a pit box on it starts the lap.
static uint32_t linePendMs[TRACK_SLOT_MAX];

static void lapStateClear() {
  lapArmed = lapAtLine = lapStartClean = lapLost = trackSettled = false;
  lapSeen = 0;
  memset(linePendMs, 0, sizeof(linePendMs));
}

// WHEN the line was crossed, not which fix first reported it past.
//
// The crossing is a sign change in `along` between two fixes, and the car used
// to be time-stamped at the later one. That quantises every crossing by up to a
// whole fix interval: 50 ms at 20 Hz, which is 1.5 m of track at 67 mph. A lap
// time is the difference of two crossing instants and the quantisation is
// independent at each end, so it does not cancel - it is lap-to-lap noise of
// the same size as the tenths a driver is chasing.
//
// `along` is distance along the direction of travel, so between two fixes it
// moves at the car's speed and linear interpolation is exact to the extent the
// speed is constant over one fix interval. At 20 Hz, 1 g of acceleration moves
// the car 1.2 cm from the straight-line prediction, which is 0.4 ms - two
// orders of magnitude below what this removes.
//
// Both ends benefit, because lapComplete() takes this instant as the new lap's
// start as well as the old one's finish. The fix-to-millis() latency is common
// to every crossing and cancels in the difference, so it is ignored.
static uint32_t lapCrossTime(float alongPrev, float along,
                             uint32_t msPrev, uint32_t msNow) {
  const float span = along - alongPrev;
  if (!(span > 1e-6f) || msNow <= msPrev) return msNow;
  float f = -alongPrev / span;                 // alongPrev < 0 <= along
  if (!(f >= 0.0f)) f = 0.0f;
  if (f > 1.0f) f = 1.0f;
  return msPrev + (uint32_t)(f * (float)(msNow - msPrev) + 0.5f);
}

// Is a venue's start/finish bearing plausible?
//
// Measured against its own centreline's tangent at s = 0, over a CENTRED
// +/-15 m window - centred because a forward difference reads the outgoing
// tangent one way round and the incoming one the other, and where the line sits
// on a curve those differ by 10 degrees at Chuckwalla.
//
// The threshold is deliberately loose. A centreline is OSM-derived and its
// tangent at the line can genuinely be tens of degrees from what cars drive
// (24.7 at the testbed, where the line sits mid-corner), so a tight check would
// cry wolf. What matters is the SIGN: past 90 degrees `along` runs backwards
// across the line, the "- to +" test can never fire, and the car silently times
// nothing - which is how Chuckwalla lost four sessions. 45 catches that whole
// class with wide margin either side.
//
// Computed from the map rather than from a generated table, because the card
// can now replace, reorder and add venues and a positional table would be
// describing the wrong one.
#define TRACK_HEADING_TOL_DEG 45.0f

// `lat`/`lon` is the start/finish line. The tangent is taken AT THAT POINT,
// not at the table's first point: the generator rotates the table so the two
// coincide, but a line corrected on the card afterwards does not move the
// table with it, and then index 0 is some unrelated piece of track. That
// turned a correct testbed line into "-117.3 deg off" and has been producing
// two false Chuckwalla warnings at every boot.
// One centreline point. Every map is int16 DECIMETRES east/north of its own
// origin - the way the .TRK file stores it and the way it sits in SRAM, 4
// bytes a point against 8 for float metres, which is what makes a 4719-point
// Buttonwillow fit at all. The 0.1 m step is well under the +-0.5 m
// nearest-vertex quantisation the projection already carries at 1 m spacing,
// so it costs nothing measurable.
static inline float mapPx(const TrackMap* m, int32_t i) {
  return (float)m->xi[i] * 0.1f;
}
static inline float mapPy(const TrackMap* m, int32_t i) {
  return (float)m->yi[i] * 0.1f;
}

static const TrackMap* trackMapFor(uint8_t id, bool* reverse);
static void ctrkSectors(float b1, float b2);
extern float sectorBound[];

// Takes the MAP, not an index into the compiled table, so the same check runs
// against a card-loaded or an uploaded centreline. A card venue's heading can
// only be checked once its points are resident, which is where ctrkLoad()
// calls this from.
static bool trackMapTangentM(const TrackMap* m, bool rev, double lat,
                             double lon, float* out) {
  if (!m) return false;
  if (m->n < 8 || !(m->spacing > 0.0f)) return false;
  int32_t k = (int32_t)(15.0f / m->spacing + 0.5f);
  if (k < 1) k = 1;
  if (k > (int32_t)m->n / 4) k = (int32_t)m->n / 4;
  const int32_t n = (int32_t)m->n;
  // Nearest table point to the line. A full scan, once, when a venue is set.
  const float px = (float)((lon - m->lon0) * m->mLon);
  const float py = (float)((lat - m->lat0) * m->mLat);
  int32_t c = 0;
  float bestD2 = 3.4e38f;
  for (int32_t i = 0; i < n; i++) {
    const float dx = mapPx(m, i) - px, dy = mapPy(m, i) - py;
    const float d2 = dx * dx + dy * dy;
    if (d2 < bestD2) { bestD2 = d2; c = i; }
  }
  const int32_t a = ((c - k) % n + n) % n;
  const int32_t b = ((c + k) % n + n) % n;
  float brg = atan2f(mapPx(m, b) - mapPx(m, a),
                     mapPy(m, b) - mapPy(m, a)) * RAD_TO_DEG;
  if (rev) brg += 180.0f;
  brg = fmodf(brg, 360.0f);
  if (brg < 0.0f) brg += 360.0f;
  *out = brg;
  return true;
}

// Reports on ONE venue. Returns false if it is past the tolerance.
//
// "!WARN", not "!ERR". The distinction matters because the ground station is
// synchronous: it sends a command and treats the first "!ERR" it sees as that
// command's result. Sweeping every venue and shouting !ERR about each one made
// three successful TRACKS SET commands come back as three failures, each
// complaining about a venue the sender had not touched.
static bool trackHeadingCheckOne(uint8_t i) {
  if (i >= trackSlotN) return true;
  float tangent;
  bool rev = false;
  if (!trackMapTangentM(trackMapFor(i, &rev), rev,
                        trackSlot[i].line.lat, trackSlot[i].line.lon, &tangent))
    return true;                     // no centreline to check against
  float d = trackSlot[i].line.headingDeg - tangent;
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  if (fabs(d) <= TRACK_HEADING_TOL_DEG) return true;
  // Both ports: a bad table means no laps all weekend, and nobody has the
  // programming port plugged in at the track.
  Serial.print(F("WARNING: track "));
  Serial.print(trackSlot[i].nameBuf);
  Serial.print(F(" heading "));
  Serial.print(trackSlot[i].line.headingDeg, 1);
  Serial.print(F(" is "));
  Serial.print(d, 1);
  Serial.print(F(" deg from its centreline's "));
  Serial.print(tangent, 1);
  Serial.println(fabs(d) > 90.0f
                 ? F(" - SIGN INVERTED, laps cannot be detected")
                 : F(" - laps will be detected off-line"));
  Serial1.print(F("!WARN,track,"));
  Serial1.print(trackSlot[i].nameBuf);
  Serial1.print(',');
  Serial1.print(trackSlot[i].line.headingDeg, 1);
  Serial1.print(',');
  Serial1.print(tangent, 1);
  Serial1.print(',');
  Serial1.println(d, 1);
  return false;
}

static void trackHeadingCheck(void) {
  for (uint8_t i = 0; i < trackSlotN; i++) trackHeadingCheckOne(i);
}

// Where a venue sits in the table, or 0xFF. The table is rebuilt whenever the
// card is re-scanned, so an index is only ever valid between re-scans - this
// is how the file readers find the slot they just created.
static uint8_t trackIndexOf(const char* name) {
  for (uint8_t i = 0; i < trackSlotN; i++)
    if (strcasecmp(trackSlot[i].nameBuf, name) == 0) return i;
  return TRACK_NONE;
}

// TRACKS.TXT IS GONE. It used to be read here, at boot, after the compiled
// defaults and after every .TRK header - so it won every disagreement, which
// made it the de facto venue table while looking like an override. Deleted
// with trackDump/trackSave/trackApply/trackLoad and the TRACKS SAVE, LOAD,
// DEFAULTS and SET commands that drove it. A venue's start/finish line lives
// in the LINE record of its own .TRK file and nowhere else; to change one,
// upload the venue again from the Track Editor, which rewrites that file.

// Signed distance along the direction of travel, and across it.
static void lineGeometry(const TrackLine* t, double lat, double lon,
                         float* along, float* lateral) {
  const double phi = t->lat * DEG_TO_RAD;
  const double mLat = 111132.92 - 559.82 * cos(2 * phi) + 1.175 * cos(4 * phi);
  const double mLon = 111412.84 * cos(phi) - 93.5 * cos(3 * phi);
  const double east  = (lon - t->lon) * mLon;
  const double north = (lat - t->lat) * mLat;
  const double hr = t->headingDeg * DEG_TO_RAD;
  const double nE = sin(hr), nN = cos(hr);
  *along   = (float)( east * nE + north * nN);
  *lateral = (float)(-east * nN + north * nE);
}

// ---- distance into the lap, by projection onto the centreline -------------
// Replaces integrating ground speed WHERE A MAP EXISTS, and falls back to the
// integral where one does not - so an unmapped venue still times laps, which
// was the original reason for integrating in the first place.
//
// The reason to carry 39 kB of centreline at all, measured over five laps of
// TLM001_testbed_round2: integrating speed makes a lap come out 8.2 m (1.23%)
// longer or shorter depending on the line driven, so the same distance value
// lands 1.07 m apart between laps (p95 3.52 m). Projection lands 0.52 m apart
// (p95 1.44 m). A predictive delta says "at 400 m you had taken 49.7 s", so
// that disagreement is delta the driver did not cause: 0.12 s median and
// 0.40 s p95 at testbed speeds, against the tenths they are chasing.
//
// It also makes the car and the PC agree on what "400 m" means, which they did
// not before - the live tab plotted the car's integral while Lap Analysis
// projected onto the centreline.
#define TRACK_MAX_LATERAL_M 50.0f   // beyond this we are not on the track

static uint16_t trkLastIdx = 0;
static bool     trkHaveLast = false;

// Nearest point on the centreline, refined within the adjacent segments so the
// result is continuous rather than quantised to the table's 1 m spacing - the
// PC does the same, and without it the axis would step in 1 m jumps, which is
// the same size as the error the whole exercise is trying to remove.
static bool trackProject(const TrackMap* m, bool reverse,
                         double lat, double lon, float* sOut, float* latOut) {
  const float px = (float)((lon - m->lon0) * m->mLon);
  const float py = (float)((lat - m->lat0) * m->mLat);

  uint16_t best = 0;
  float bestD2 = 3.4e38f;
  if (!trkHaveLast || trkLastIdx >= m->n) {
    // No continuity to exploit: scan the whole table once. 4305 points at
    // Chuckwalla is a few hundred microseconds, and it happens on the first
    // fix and after a dropout, not every sample.
    for (uint16_t i = 0; i < m->n; i++) {
      const float dx = mapPx(m, i) - px, dy = mapPy(m, i) - py;
      const float d2 = dx * dx + dy * dy;
      if (d2 < bestD2) { bestD2 = d2; best = i; }
    }
  } else {
    // Windowed, and the window must stay comfortably inside half the track's
    // closest self-approach or a noisy fix snaps onto the wrong leg where the
    // circuit doubles back - which moves s by hundreds of metres and invents
    // laps. halfWindow is generated from the map for exactly that reason.
    const int32_t n = (int32_t)m->n;
    for (int32_t k = -(int32_t)m->halfWindow; k <= (int32_t)m->halfWindow; k++) {
      int32_t i = ((int32_t)trkLastIdx + k) % n;
      if (i < 0) i += n;
      const float dx = mapPx(m, i) - px, dy = mapPy(m, i) - py;
      const float d2 = dx * dx + dy * dy;
      if (d2 < bestD2) { bestD2 = d2; best = (uint16_t)i; }
    }
  }
  trkLastIdx = best;
  trkHaveLast = true;

  // Refine over the two segments either side of the nearest vertex.
  float bestS = (float)best * m->spacing;
  float bestDist2 = 3.4e38f;
  for (int8_t j = -1; j <= 0; j++) {
    const int32_t a = ((int32_t)best + j + (int32_t)m->n) % (int32_t)m->n;
    const int32_t b = (a + 1) % (int32_t)m->n;
    const float ax = mapPx(m, a), ay = mapPy(m, a);
    const float vx = mapPx(m, b) - ax, vy = mapPy(m, b) - ay;
    const float vv = vx * vx + vy * vy;
    if (vv <= 0.0f) continue;
    float t = ((px - ax) * vx + (py - ay) * vy) / vv;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    const float cx = ax + t * vx, cy = ay + t * vy;
    const float dx = px - cx, dy = py - cy;
    const float d2 = dx * dx + dy * dy;
    if (d2 < bestDist2) {
      bestDist2 = d2;
      bestS = ((float)a + t) * m->spacing;
    }
  }

  float s = bestS;
  if (reverse) {
    // Same geometry, run backwards. The table is only stored one way round
    // because reversing and rolling it reproduces the _rev centreline exactly.
    s = m->length - s;
    if (s >= m->length) s -= m->length;
    if (s < 0.0f) s += m->length;
  }
  *sOut = s;
  *latOut = sqrtf(bestDist2);
  return bestDist2 <= (TRACK_MAX_LATERAL_M * TRACK_MAX_LATERAL_M);
}

// Arc length along the centreline at which the start/finish line sits.
//
// It has to be COMPUTED rather than assumed zero. gen_track_tables.py rotates
// the compiled tables so index 0 is on the line, but a line corrected on the
// card afterwards does not move the table with it - and the mismatch is
// invisible, because both numbers stay perfectly well formed. That is how the
// testbed came to report a distance axis 558.3 m out of step with the GUI's.
//
// Full scan with the same segment refinement trackProject() uses, so the two
// are consistent to better than the point spacing, and NO continuity state:
// this runs once per venue, not once per fix, and must not disturb the
// windowed search trackProject() depends on.
static bool trackLineS(const TrackMap* m, bool reverse, double lat, double lon,
                       float* sOut) {
  if (!m || m->n == 0) return false;
  const float px = (float)((lon - m->lon0) * m->mLon);
  const float py = (float)((lat - m->lat0) * m->mLat);
  uint16_t best = 0;
  float bestD2 = 3.4e38f;
  for (uint16_t i = 0; i < m->n; i++) {
    const float dx = mapPx(m, i) - px, dy = mapPy(m, i) - py;
    const float d2 = dx * dx + dy * dy;
    if (d2 < bestD2) { bestD2 = d2; best = i; }
  }
  float bestS = (float)best * m->spacing;
  float bestDist2 = 3.4e38f;
  for (int8_t j = -1; j <= 0; j++) {
    const int32_t a = ((int32_t)best + j + (int32_t)m->n) % (int32_t)m->n;
    const int32_t b = (a + 1) % (int32_t)m->n;
    const float ax = mapPx(m, a), ay = mapPy(m, a);
    const float vx = mapPx(m, b) - ax, vy = mapPy(m, b) - ay;
    const float vv = vx * vx + vy * vy;
    if (vv <= 0.0f) continue;
    float t = ((px - ax) * vx + (py - ay) * vy) / vv;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    const float cx = ax + t * vx, cy = ay + t * vy;
    const float dx = px - cx, dy = py - cy;
    const float d2 = dx * dx + dy * dy;
    if (d2 < bestDist2) { bestDist2 = d2; bestS = ((float)a + t) * m->spacing; }
  }
  float sv = bestS;
  if (reverse) sv = m->length - sv;
  while (sv < 0.0f) sv += m->length;
  while (sv >= m->length) sv -= m->length;
  *sOut = sv;
  return true;
}

// ---- "<NAME>.TRK": one file a venue ---------------------------------------
//
// Format, text, one "KEY value" a line, '#' a comment, keys in any order:
//
//   VENUE   buttonwillow_13cw          name in the table; direction included
//   ORIGIN  35.48981876 -119.54476477  lat0/lon0 of the venue's local frame
//   SPACING 1.000127                   metres a point, = LENGTH / POINTS
//   LENGTH  4718.60                    closed-loop length
//   POINTS  4719
//   WINDOW  24                         half the projection search, in points
//   LINE    35.4922321 -119.5497150 2.5 25.0   lat lon travelDeg halfWidth
//   SECTORS 1572.87 3145.73            optional, metres into the lap
//   CRC     9A3F                       over the points, see below
//   XY                                 then POINTS lines of "<x> <y>"
//
// The points are DECIMETRES east/north of ORIGIN, and they must run IN THE
// DIRECTION CARS TRAVEL - the projection has no other way to know which way
// round the circuit goes.
//
// Where the line sits ALONG them does not matter: trackLineS() finds it once
// per venue and lapDist is measured from there, which is exactly what lets a
// start/finish be corrected in the Track Editor without re-fetching the
// centreline. SECTORS are therefore distances from the LINE, not from the
// first point.
//
// Text, like CAL.TXT, and for the same reason: the one time
// this data was wrong, being able to read it with the card in a laptop was
// what would have helped most. The CRC is the part text does not give you -
// CRC-16/CCITT-FALSE over the PARSED x array as little-endian int16 followed
// by the y array - and it catches a truncated file, a dropped line and a
// mis-scaled export, none of which a per-line checksum can see.
//
// ONE DIRECTION A FILE. The "<name>_rev" convention exists because a compiled
// centreline is expensive and sharing it saved flash; a card file is not, and
// the venues this was built for name their own direction (laguna_seca_ccw,
// sonoma_cw) because that is the only way they are ever run. A venue run both
// ways gets two files.

// A buffered line reader. Per-byte File::read() is a cache lookup and a
// function call for each of ~57 kB; 128 bytes at a time makes it ~450 calls.
struct CtrkReader {
  File    f;
  uint8_t buf[128];
  uint8_t have, at;
};

static int ctrkGet(CtrkReader* r) {
  if (r->at >= r->have) {
    const int n = r->f.read(r->buf, sizeof(r->buf));
    if (n <= 0) return -1;
    r->have = (uint8_t)n;
    r->at = 0;
  }
  return r->buf[r->at++];
}

// False only at end of file with nothing read, so a file without a trailing
// newline still yields its last line.
static bool ctrkLine(CtrkReader* r, char* out, uint8_t sz) {
  uint8_t i = 0;
  int c;
  bool any = false;
  while ((c = ctrkGet(r)) >= 0) {
    any = true;
    if (c == '\n') break;
    if (c != '\r' && i < sz - 1) out[i++] = (char)c;
  }
  out[i] = '\0';
  return any;
}

// The argument of "KEY ...", or nullptr if this line is some other key.
static const char* ctrkKey(const char* p, const char* k) {
  const size_t n = strlen(k);
  if (strncasecmp(p, k, n) != 0) return nullptr;
  p += n;
  if (*p != ' ' && *p != '\t') return nullptr;
  while (*p == ' ' || *p == '\t') p++;
  return p;
}

// Skips to the line after "XY". True if it found one.
static bool ctrkSeekPoints(CtrkReader* r) {
  char line[96];
  while (ctrkLine(r, line, sizeof(line))) {
    const char* p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '#' || !*p) continue;
    if (strncasecmp(p, "XY", 2) == 0) return true;
  }
  return false;
}

// Read one file's header and put its venue in the table. The points stay on
// the card. Returns true when a venue was registered.
static bool ctrkHeader(const char* fname) {
  CtrkReader r;
  r.f = SD.open(sdFound(DIR_TRACKS, fname), FILE_READ);
  if (!r.f) return false;
  r.have = r.at = 0;

  char     name[20] = "";
  double   lat0 = 0.0, lon0 = 0.0, sfLat = 0.0, sfLon = 0.0;
  float    spacing = 0.0f, length = 0.0f, sfHdg = 0.0f, sfHalf = 25.0f;
  float    sec[2] = {0.0f, 0.0f};
  long     npts = 0, win = 0;
  uint16_t crc = 0;
  bool     haveLine = false, haveXY = false;
  char     line[96];
  const char* a;

  while (ctrkLine(&r, line, sizeof(line))) {
    const char* p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '#' || !*p) continue;
    // XY ends the header whether or not every key turned up, so a file that is
    // missing one is rejected below rather than read all the way to the end.
    if (strncasecmp(p, "XY", 2) == 0) { haveXY = true; break; }
    if ((a = ctrkKey(p, "VENUE")) != nullptr) {
      uint8_t i = 0;
      while (a[i] && a[i] != ' ' && a[i] != '\t' && i < sizeof(name) - 1) {
        name[i] = a[i];
        i++;
      }
      name[i] = '\0';
    } else if ((a = ctrkKey(p, "ORIGIN")) != nullptr) {
      char* e = nullptr;
      lat0 = strtod(a, &e);
      lon0 = strtod(e, nullptr);
    } else if ((a = ctrkKey(p, "SPACING")) != nullptr) {
      spacing = strtof(a, nullptr);
    } else if ((a = ctrkKey(p, "LENGTH")) != nullptr) {
      length = strtof(a, nullptr);
    } else if ((a = ctrkKey(p, "POINTS")) != nullptr) {
      npts = strtol(a, nullptr, 10);
    } else if ((a = ctrkKey(p, "WINDOW")) != nullptr) {
      win = strtol(a, nullptr, 10);
    } else if ((a = ctrkKey(p, "CRC")) != nullptr) {
      crc = (uint16_t)strtoul(a, nullptr, 16);
    } else if ((a = ctrkKey(p, "SECTORS")) != nullptr) {
      char* e = nullptr;
      sec[0] = strtof(a, &e);
      sec[1] = strtof(e, nullptr);
    } else if ((a = ctrkKey(p, "LINE")) != nullptr) {
      char* e = nullptr;
      sfLat = strtod(a, &e);
      const char* q = e;
      sfLon = strtod(q, &e);
      if (e == q) continue;
      q = e;
      sfHdg = strtof(q, &e);
      if (e == q) continue;
      q = e;
      const float hw = strtof(q, &e);
      if (e != q) sfHalf = hw;
      haveLine = true;
    }
  }
  r.f.close();

  if (!*name || !haveXY || !haveLine) {
    Serial.print(F("WARNING: "));
    Serial.print(fname);
    Serial.println(F(" has no usable header (VENUE, LINE and XY are needed)"));
    return false;
  }
  if (npts < 8 || npts > CTRK_MAX_POINTS) {
    // Said rather than silently dropped: a venue the car cannot hold is a
    // decision about CTRK_MAX_POINTS, not a corrupt file.
    Serial.print(F("WARNING: "));
    Serial.print(fname);
    Serial.print(F(" has "));
    Serial.print(npts);
    Serial.print(F(" points; this build holds "));
    Serial.println(CTRK_MAX_POINTS);
    return false;
  }
  if (!(spacing > 0.1f) || !(length > 50.0f)) {
    Serial.print(F("WARNING: "));
    Serial.print(fname);
    Serial.println(F(" has no usable SPACING/LENGTH - ignored"));
    return false;
  }
  if (!trackSet(name, sfLat, sfLon, sfHdg, sfHalf)) {
    Serial.print(F("WARNING: no room for "));
    Serial.print(name);
    Serial.print(F(" from "));
    Serial.println(fname);
    return false;
  }
  // Clamped, not rejected: a window outside this range is a bad number in one
  // field, and the venue is still worth having with a sane one. The GUI
  // derives it from the track's closest self-approach.
  if (win < 4) win = 4;
  if (win > npts / 4) win = npts / 4;

  const uint8_t at = trackIndexOf(name);
  if (at >= trackSlotN) return false;       // cannot happen; not indexed on it
  TrackSlot* sl = &trackSlot[at];
  strncpy(sl->file, fname, sizeof(sl->file) - 1);
  sl->file[sizeof(sl->file) - 1] = '\0';
  sl->mapLat0 = lat0;
  sl->mapLon0 = lon0;
  sl->mapSpacing = spacing;
  sl->mapLength = length;
  sl->mapN = (uint16_t)npts;
  sl->mapWindow = (uint16_t)win;
  sl->mapCrc = crc;
  sl->secBound[0] = sec[0];
  sl->secBound[1] = sec[1];
  sl->mapBad = false;
  if (!crc) {
    Serial.print(F("NOTE: "));
    Serial.print(fname);
    Serial.println(F(" carries no CRC - its points cannot be verified"));
  }
  return true;
}

// Every "*.TRK" the card carries, at boot: /TRACKS first, then the root for a
// card that predates the layout. The 8.3 name is all the SD library reports
// and all this needs - ctrkHeader and ctrkLoad resolve it to a directory
// again, so a venue does not care which of the two it came from.
static uint8_t ctrkScan(void) {
  ctrkFileN = 0;
  if (!sdReady && !sdBegin()) return 0;
  SD.mkdir((char*)DIR_TRACKS);
  const char* where[2] = {DIR_TRACKS, "/"};
  for (uint8_t w = 0; w < 2; w++) {
    File dir = SD.open(where[w]);
    if (!dir) continue;
    for (;;) {
      File e = dir.openNextFile();
      if (!e) break;
      char fname[13] = "";
      const char* nm = e.name();
      const size_t L = nm ? strlen(nm) : 0;
      bool want = !e.isDirectory() && L > 4 && L < sizeof(fname)
                  && strcasecmp(nm + L - 4, CTRK_EXT) == 0;
      if (want) strcpy(fname, nm);
      // Closed before the header is read: one File at a time keeps the SD
      // library's single block cache doing one thing.
      e.close();
      // The same name in both places is ONE venue, and /TRACKS is the copy
      // that wins. Registering the root copy as well would put one track in
      // the table twice and leave "TRACK <n>" with two different answers.
      if (want && w == 1 && SD.exists(sdIn(DIR_TRACKS, fname))) want = false;
      if (want && ctrkHeader(fname)) ctrkFileN++;
    }
    dir.close();
  }
  return ctrkFileN;
}

// Rebuild the venue table from the card, which is the whole of it.
//
// trackSlotN is reset FIRST. trackSet() replaces by name, so without the
// reset a venue whose file has been deleted would keep its slot for ever -
// the table would only ever grow, and "TRACKS LOAD" after pulling a file off
// the card would report success and change nothing.
//
// The venue being timed is carried across BY NAME, because slot indices move
// when the file list changes and an index is the one thing that must not
// survive a re-scan. ctrkSlot is an index too, which is why it is dropped
// rather than remapped: the points in SRAM are still some venue's, but not
// necessarily the one that slot now means.
static uint8_t trackRescan(void) {
  char was[20] = "";
  const bool wasForced = trackForced;
  if (trackId < trackSlotN) {
    strncpy(was, trackSlot[trackId].nameBuf, sizeof(was) - 1);
    was[sizeof(was) - 1] = '\0';
  }
  trackSlotN = 0;
  ctrkSlot = TRACK_NONE;
  trkHaveLast = false;
  for (uint8_t k = 0; k < TRACK_SLOT_MAX; k++) lineHavePrev[k] = false;
  const uint8_t got = ctrkScan();
  trackId = was[0] ? trackIndexOf(was) : TRACK_NONE;
  if (trackId >= trackSlotN) {
    trackId = TRACK_NONE;
    trackForced = false;
  } else {
    trackForced = wasForced;
  }
  return got;
}

// Read one venue's points into SRAM and make them the resident centreline.
// Blocking, measured, and normally done standing still in the paddock.
static bool ctrkLoad(uint8_t slot) {
  if (slot >= trackSlotN) return false;
  TrackSlot* sl = &trackSlot[slot];
  if (!sl->file[0] || sl->mapBad) return false;
  if (!sdReady && !sdBegin()) return false;
  const uint32_t t0 = millis();
  // Dropped BEFORE the read, not after: a half-filled buffer must never be
  // reachable as a centreline. The projection would snap across the cliff
  // between the new points and the old ones and invent laps.
  if (ctrkSlot == slot) ctrkSlot = TRACK_NONE;

  CtrkReader r;
  r.f = SD.open(sdFound(DIR_TRACKS, sl->file), FILE_READ);
  if (!r.f) return false;
  r.have = r.at = 0;
  uint16_t got = 0;
  if (ctrkSeekPoints(&r)) {
    char line[96];
    while (got < sl->mapN && ctrkLine(&r, line, sizeof(line))) {
      const char* p = line;
      while (*p == ' ' || *p == '\t') p++;
      if (*p == '#' || !*p) continue;
      char* e = nullptr;
      const long xv = strtol(p, &e, 10);
      if (e == p) break;
      p = e;
      const long yv = strtol(p, &e, 10);
      if (e == p) break;
      if (xv < -32768L || xv > 32767L || yv < -32768L || yv > 32767L) break;
      ctrkXi[got] = (int16_t)xv;
      ctrkYi[got] = (int16_t)yv;
      got++;
    }
  }
  r.f.close();

  bool ok = (got == sl->mapN);
  if (!ok) {
    Serial.print(F("WARNING: "));
    Serial.print(sl->file);
    Serial.print(F(" gave "));
    Serial.print(got);
    Serial.print(F(" of "));
    Serial.print(sl->mapN);
    Serial.println(F(" points"));
  }
  if (ok && sl->mapCrc) {
    const uint16_t bytes = (uint16_t)(got * sizeof(int16_t));
    const uint16_t c = crc16_upd(crc16((const uint8_t*)ctrkXi, bytes),
                                 (const uint8_t*)ctrkYi, bytes);
    ok = (c == sl->mapCrc);
    if (!ok) {
      Serial.print(F("WARNING: "));
      Serial.print(sl->file);
      Serial.println(F(" failed its CRC - centreline not used"));
    }
  }
  if (!ok) {
    // Once. A venue whose file cannot be read must not cost a card read on
    // every fix for the rest of the session.
    sl->mapBad = true;
    return false;
  }

  const double phi = sl->mapLat0 * DEG_TO_RAD;
  ctrkMap.name = sl->nameBuf;
  ctrkMap.lat0 = sl->mapLat0;
  ctrkMap.lon0 = sl->mapLon0;
  ctrkMap.mLat = 111132.92 - 559.82 * cos(2 * phi) + 1.175 * cos(4 * phi);
  ctrkMap.mLon = 111412.84 * cos(phi) - 93.5 * cos(3 * phi);
  ctrkMap.xi = ctrkXi;                  // decimetres; see mapPx()
  ctrkMap.yi = ctrkYi;
  ctrkMap.n = got;
  ctrkMap.spacing = sl->mapSpacing;
  ctrkMap.length = sl->mapLength;
  ctrkMap.halfWindow = sl->mapWindow;
  ctrkSlot = slot;
  ctrkLoadMs = millis() - t0;

  if (sl->secBound[1] > sl->secBound[0] && sl->secBound[0] > 0.0f)
    ctrkSectors(sl->secBound[0], sl->secBound[1]);

  Serial.print(F("venue "));
  Serial.print(sl->nameBuf);
  Serial.print(F(" from "));
  Serial.print(sl->file);
  Serial.print(F(": "));
  Serial.print(got);
  Serial.print(F(" points, "));
  Serial.print(sl->mapLength, 1);
  Serial.print(F(" m, read in "));
  Serial.print(ctrkLoadMs);
  Serial.println(F(" ms"));
  // The heading is checked HERE for a card venue, because this is the first
  // moment there is a centreline to check it against - and it is the one value
  // in the lap engine that fails silently when it is wrong.
  trackHeadingCheckOne(slot);
  return true;
}

// Which venue's centreline belongs in SRAM, decided from the current fix.
// Called once per fix; does nothing almost every time.
static void ctrkConsider(double lat, double lon) {
  if (!ctrkFileN) return;
  uint8_t want = TRACK_NONE;
  // A venue the car has COMMITTED to wins outright, whether it was detected by
  // crossing its line or forced from the ground station. Proximity is only the
  // guess made before either of those has happened - and it has to be, because
  // two directions of the same circuit have the same start/finish coordinates
  // and only the crossing can say which one is being run.
  if (trackId != TRACK_NONE && trackId < trackSlotN
      && trackSlot[trackId].file[0]) {
    want = trackId;
  } else {
    // Generous on purpose: the paddock at Buttonwillow is 600 m from the line
    // and a tow vehicle at the far end of Willow Springs is further. 20 km
    // still cannot confuse two venues - the closest pair in gui/tracks is
    // 180 km apart.
    double best = 20000.0 * 20000.0;
    const double mLon = 111320.0 * cos(lat * DEG_TO_RAD);
    for (uint8_t i = 0; i < trackSlotN; i++) {
      if (!trackSlot[i].file[0] || trackSlot[i].mapBad) continue;
      const double dN = (trackSlot[i].line.lat - lat) * 111132.0;
      const double dE = (trackSlot[i].line.lon - lon) * mLon;
      const double d2 = dN * dN + dE * dE;
      if (d2 < best) { best = d2; want = i; }
    }
  }
  if (want == TRACK_NONE || want == ctrkSlot) return;
  if (trackSlot[want].mapBad) return;
  ctrkLoad(want);
}

// The 8.3 file name for a venue. The SAME rule as gui/export_trk.py's
// short_name(), so the car and the GUI cannot write two files for one venue.
//
// Words share the eight characters between them, at least two each, and the
// trailing direction is kept whole: "big_willow_cw" -> "BIGWILCW",
// "chuckwalla_rev" -> "CHUCKREV", "laguna_seca_ccw" -> "LAGSECCW". Readable in
// a directory listing is the point - that is how you check at a glance that
// the right venues are on the card.
static void ctrkFileName(const char* name, char* out, uint8_t sz) {
  char tok[4][20];
  uint8_t ntok = 0, tl = 0;
  for (const char* p = name; ; p++) {
    if (*p == '_' || *p == '-' || *p == '\0') {
      if (tl) { tok[ntok][tl] = '\0'; if (++ntok == 4) break; tl = 0; }
      if (!*p) break;
    } else if (ntok < 4 && tl < 19 && isalnum((unsigned char)*p)) {
      tok[ntok][tl++] = (char)toupper((unsigned char)*p);
    }
  }
  char suffix[8] = "";
  if (ntok) {
    const char* last = tok[ntok - 1];
    while (*last >= '0' && *last <= '9') last++;      // "13CW" -> "CW"
    if (strcmp(last, "CW") == 0 || strcmp(last, "CCW") == 0
        || strcmp(last, "REV") == 0) {
      strncpy(suffix, tok[ntok - 1], sizeof(suffix) - 1);
      suffix[sizeof(suffix) - 1] = '\0';
      ntok--;
    }
  }
  int budget = 8 - (int)strlen(suffix);
  if (budget < 1) budget = 1;
  char stem[12];
  uint8_t at = 0;
  if (!ntok) {
    strncpy(stem, "VENUE", sizeof(stem) - 1);
    stem[sizeof(stem) - 1] = '\0';
    at = (uint8_t)strlen(stem);
    if (at > (uint8_t)budget) { at = (uint8_t)budget; stem[at] = '\0'; }
  } else {
    int share[4];
    for (uint8_t i = 0; i < ntok; i++) {
      share[i] = budget / ntok;
      if (share[i] < 2) share[i] = 2;
    }
    for (;;) {
      int sum = 0, big = 0;
      for (uint8_t i = 0; i < ntok; i++) {
        sum += share[i];
        if (share[i] > share[big]) big = (int)i;
      }
      if (sum <= budget) {
        if (sum < budget) share[0] += budget - sum;
        break;
      }
      share[big]--;
    }
    for (uint8_t i = 0; i < ntok; i++) {
      for (int k = 0; k < share[i] && tok[i][k] && at < 8; k++)
        stem[at++] = tok[i][k];
    }
    stem[at] = '\0';
  }
  snprintf(out, sz, "%.8s%s" CTRK_EXT, stem, suffix);
  // snprintf's own truncation would cut the extension, not the stem.
  char* dot = strrchr(out, '.');
  if (!dot || strcasecmp(dot, CTRK_EXT) != 0) {
    uint8_t keep = (sz > 13) ? 8 : (uint8_t)(sz - 5);
    out[keep] = '\0';
    strncat(out, CTRK_EXT, sz - strlen(out) - 1);
  }
}

// The map for a track slot, or nullptr if that venue has none.
static const TrackMap* trackMapFor(uint8_t id, bool* reverse) {
  // ALWAYS false. A .TRK stores its points in the direction cars go, so a
  // reverse lap is a separate file rather than the same geometry run
  // backwards. The parameter stays because the projection takes it, and
  // because writing it here is how that promise is kept in one place.
  *reverse = false;
  if (id >= trackSlotN) return nullptr;
  const TrackSlot* sl = &trackSlot[id];
  // Only while this venue's points are the ones in SRAM. There is no longer
  // anything to fall through to: a venue whose file is on the card but not
  // resident integrates ground speed until the car arrives at it, which is
  // what the lap engine did before any centreline existed and is honest
  // about being an approximation. A compiled table used to be preferred to
  // that, and would answer with geometry nothing else agreed with.
  if (sl->file[0] && !sl->mapBad && ctrkSlot == id) return &ctrkMap;
  return nullptr;
}

// Where a venue's centreline comes from, in one word.
//
// "card" means this venue's points are the ones in SRAM; "file" means its
// file is on the card but another venue is resident, so it integrates ground
// speed until the car arrives at it. Every venue is one or the other now -
// "flash" (a compiled default) and "upload" (the radio's own slot pair) are
// gone with the sources behind them. "none" is left for the case that should
// not happen, a slot with no file, so the listing cannot lie about it.
//
// One function, two listings: !TRACKDEF had this inline and !VENUE needs the
// same answer, and two copies of it would eventually disagree about a slot.
static const __FlashStringHelper* trackSource(uint8_t i) {
  if (i >= trackSlotN || !trackSlot[i].file[0]) return F("none");
  return ctrkSlot == i ? F("card") : F("file");
}

/* ----= "VENUES": the venue names, in spare airtime =--- */
// See the patch note: this exists so the Lap Timing dropdown can be filled
// without a burst that competes with live telemetry at the moment of connect.
// One line every Nth tick, the same bound fillService() uses and for the same
// reason - the present must never be dropped to describe the past.
#define VENUE_TICK_DIVISOR  4         // 40/4 = 10 names a second
static uint8_t venueTxAt = 0xFF;      // next slot to send; 0xFF = idle

// One venue, one short line. Its own index and the total travel with it, so a
// ground station can tell a lost line from a short table.
static void venueLine(uint8_t i, uint8_t n) {
  Serial1.print(F("!VENUE,"));
  Serial1.print(i);
  Serial1.print(',');
  Serial1.print(n);
  Serial1.print(',');
  Serial1.print(trackName(i));
  Serial1.print(',');
  Serial1.println(trackSource(i));
}

// Called once per telemetry tick, next to fillService().
static void venueService(void) {
  if (venueTxAt == 0xFF) return;
  static uint8_t tick = 0;
  if (++tick < VENUE_TICK_DIVISOR) return;
  tick = 0;
  const uint8_t n = trackSlots();
  // n is read every tick on purpose: TRACKS LOAD can rebuild the table while
  // a listing is in flight, and stopping at the new count is better than
  // reading past it.
  if (venueTxAt >= n) {
    Serial1.print(F("!ENDVENUES,"));
    Serial1.println(n);
    venueTxAt = 0xFF;
    return;
  }
  venueLine(venueTxAt, n);
  venueTxAt++;
}

static void lapStoreSample() {
  uint16_t i = (uint16_t)(lapDistM / REF_STEP_M);
  if (i < REF_MAX_POINTS) {
    uint32_t cs = (uint32_t)(lapElapsedS * 100.0f);     // centiseconds
    refCur[i] = (cs > 65535) ? 65535 : (uint16_t)cs;
    if (i + 1 > refCurCount) refCurCount = i + 1;
  }
}

// Predictive delta: where was the reference at this distance, and what does
// that project the lap finishing at?
static void lapUpdatePrediction() {
  if (!refValid || bestLapMs == 0 || refBestCount == 0) {
    deltaBestS = 0.0f;
    predictedLapS = 0.0f;
    return;
  }
  // refBest[i] is the elapsed time at the FAR EDGE of bin i - lapStoreSample()
  // writes refCur[dist / REF_STEP_M] once per fix, so the last fix in a bin
  // wins. Reading it directly compares the car against a point up to one bin
  // AHEAD of where it is, which reads optimistic early in the bin and snaps
  // back at the boundary: a sawtooth of one bin's travel time, measured p95
  // 0.315 s at Chuckwalla and worst 4.101 s in the slowest testbed corner.
  //
  // Interpolating between the previous bin's edge and this one removes it -
  // p95 0.034 s and 0.129 s on the same laps - for four lines and no RAM.
  // Better than shrinking REF_STEP_M to 1 m, which costs 16.8 kB, needs
  // REF_MAX_POINTS x10, and leaves 41% of Chuckwalla's bins with no fix in
  // them at all.
  const float dBin = lapDistM / REF_STEP_M;
  uint16_t i = (uint16_t)dBin;
  if (i >= refBestCount) i = refBestCount - 1;
  const float bEdge = refBest[i] / 100.0f;
  const float aEdge = (i == 0) ? 0.0f : (refBest[i - 1] / 100.0f);
  float frac = dBin - (float)i;
  if (frac < 0.0f) frac = 0.0f;
  if (frac > 1.0f) frac = 1.0f;
  // A zero before the first bin is the start of the lap; a zero anywhere else
  // is a bin no fix landed in, and interpolating out of a hole would invent a
  // delta. Fall back to the edge value there.
  const float refAtHere = (i > 0 && aEdge <= 0.0f)
                          ? bEdge : (aEdge + (bEdge - aEdge) * frac);
  deltaBestS = lapElapsedS - refAtHere;
  // The rest of the lap is assumed to match the reference, which is the whole
  // point of a *predictive* time: it answers "if I keep this up".
  predictedLapS = (bestLapMs / 1000.0f) + deltaBestS;
}

// ---- sectors ---------------------------------------------------------------
// Two boundaries, as distances into the lap, giving three sectors. They come
// from the Lap Analysis tab, which expresses them as a percentage of lap
// length; the GUI converts to metres before sending, because the car knows its
// own lap length and a percentage would silently mean something different if a
// centreline were ever re-fetched at a slightly different length.
//
// Stored with the reference in BEST.DAT, so they belong to the track the way
// the reference does and survive a power cycle with it.
#define SECTOR_COUNT 3
float sectorBound[SECTOR_COUNT - 1] = {0.0f, 0.0f};   // metres, 0 = unset

// Elapsed milliseconds at each boundary crossing, and where the lap was last
// seen - a crossing is a transition, so it needs the previous distance.
static uint32_t sectorAtMs[SECTOR_COUNT - 1] = {0, 0};
static bool     sectorSeen[SECTOR_COUNT - 1] = {false, false};
static float    sectorPrevDist = 0.0f;
static uint32_t sectorPrevMs = 0;
static bool     sectorHavePrev = false;

static void sectorReset() {
  for (uint8_t i = 0; i < SECTOR_COUNT - 1; i++) {
    sectorAtMs[i] = 0;
    sectorSeen[i] = false;
  }
  sectorPrevMs = 0;
  sectorHavePrev = false;
}

// A venue's own sector boundaries, from its .TRK file, applied when its
// centreline loads.
//
// This is the right owner for them. They used to come only from BEST.DAT,
// which held ONE reference lap for the whole car, so the boundaries in it
// belonged to whichever venue was driven last - and a Buttonwillow sector 1
// applied at Laguna Seca splits the lap at a number that means nothing. The
// GUI still sends SEC to move them, and that still wins until the next load.
static void ctrkSectors(float b1, float b2) {
  if (!(b1 > 0.0f) || !(b2 > b1)) return;
  if (sectorBound[0] == b1 && sectorBound[1] == b2) return;
  sectorBound[0] = b1;
  sectorBound[1] = b2;
  sectorReset();
  Serial.print(F("sectors from the venue file: "));
  Serial.print(b1, 1);
  Serial.print(F(" / "));
  Serial.print(b2, 1);
  Serial.println(F(" m"));
}

// Called once per fix, after lapDistM has been updated.
//
// The boundary instant is INTERPOLATED between the bracketing fixes, for the
// same reason the start/finish crossing is - see lapCrossTime(). A sector time
// is a difference of two such instants, so taking the later fix at each end
// leaves up to a whole fix interval of noise in it, and an optimal lap built by
// summing each sector's fastest is three of those errors stacked up.
static void sectorUpdate(float dist, uint32_t elapsedMs) {
  if (sectorHavePrev) {
    for (uint8_t i = 0; i < SECTOR_COUNT - 1; i++) {
      const float b = sectorBound[i];
      // A boundary at 0 is unset. Crossing is a strict transition, so a car
      // sitting exactly on a boundary does not re-trigger it every fix.
      if (b > 0.0f && !sectorSeen[i] && sectorPrevDist < b && dist >= b) {
        const float span = dist - sectorPrevDist;
        float f = (span > 1e-4f) ? ((b - sectorPrevDist) / span) : 0.0f;
        if (!(f >= 0.0f)) f = 0.0f;
        if (f > 1.0f) f = 1.0f;
        sectorAtMs[i] = sectorPrevMs
                        + (uint32_t)(f * (float)(elapsedMs - sectorPrevMs) + 0.5f);
        sectorSeen[i] = true;
      }
    }
  }
  sectorPrevDist = dist;
  sectorPrevMs = elapsedMs;
  sectorHavePrev = true;
}

// ---- the session's lap table ----------------------------------------------
// The car keeps its own copy rather than relying on the ground station having
// heard every "!LAP" line. Over a radio it will not have: one lost line is one
// missing row in the pit wall's table, with nothing to say it is missing. The
// "LAPS" command dumps the table, so the GUI can fill in on connect and after
// any dropout, and the push on completion is only for immediacy.
#define LAP_LOG_MAX 64
struct LapRec {
  uint32_t lapMs;
  uint32_t sec[SECTOR_COUNT];      // 0 = that sector was never completed
  bool     record;                 // may be a best: full lap, fast at the line
};
static LapRec  lapLog[LAP_LOG_MAX];
static uint16_t lapLogCount = 0;   // laps recorded, may exceed LAP_LOG_MAX
static uint16_t lapLogFirst = 0;   // lap number of lapLog[0]

static void lapLogAdd(uint16_t number, const LapRec* rec) {
  if (lapLogCount >= LAP_LOG_MAX) {
    // Oldest out. A session longer than 64 laps keeps the recent ones, which
    // are the ones anyone is looking at.
    for (uint16_t i = 1; i < LAP_LOG_MAX; i++) lapLog[i - 1] = lapLog[i];
    lapLogCount = LAP_LOG_MAX - 1;
    lapLogFirst++;
  }
  if (lapLogCount == 0) lapLogFirst = number;
  lapLog[lapLogCount++] = *rec;
}

// "!LAP,<number>,<lapMs>,<s1>,<s2>,<s3>,<record>" - record is 1 if the lap may be
// a best, 0 if it is only counted. Every time in MILLISECONDS, which is
// the thousandth of a second the pit wall asked for and is what millis() gives
// natively. A sector that was not completed is sent as 0 rather than omitted,
// so the field count never varies.
static void lapEmit(Print* out, const char* tag, uint16_t number,
                    const LapRec* r) {
  out->print(tag);
  out->print(number);
  out->print(',');
  out->print(r->lapMs);
  for (uint8_t i = 0; i < SECTOR_COUNT; i++) {
    out->print(',');
    out->print(r->sec[i]);
  }
  out->println(r->record ? F(",1") : F(",0"));
}

static void handleLapsCommand() {
  Serial1.print(F("!LAPS,"));
  Serial1.println(lapLogCount);
  for (uint16_t i = 0; i < lapLogCount; i++) {
    lapEmit(&Serial1, "!LAPREC,", (uint16_t)(lapLogFirst + i), &lapLog[i]);
    // The radio's TX ring is smaller than a long burst of these; letting each
    // line land before starting the next is what stopped a CAL dump losing its
    // first and longest line about one request in four.
    Serial1.flush();
  }
  Serial1.println(F("!ENDLAPS"));
}

// "SEC <b1> <b2>" in metres into the lap, or "SEC" to report. Boundaries must
// increase and sit inside the lap; anything else is refused rather than stored,
// because a boundary past the finish line would simply never be crossed and the
// sector would read zero for the rest of the session with no clue why.
static uint32_t refUpAwayMs = 0;       // when a REF for another venue ended; 0 = none
static bool refUpSectors(float b1, float b2);
static void handleSecCommand(const char* line) {
  const char* a = line + 3;
  while (*a == ' ') a++;

  // Same optional checksum as CAL and REF, and it is CHECKED. strtof happens
  // to stop at the '*' so an unverified line would parse and appear to work -
  // which is the failure to avoid, not the one to rely on. A corrupted
  // boundary mis-splits every lap of the session with nothing to show for it.
  char body[64];
  strncpy(body, a, sizeof(body) - 1);
  body[sizeof(body) - 1] = '\0';
  char* star = strrchr(body, '*');
  if (star && strlen(star) == 5) {
    *star = '\0';
    const uint16_t want = (uint16_t)strtoul(star + 1, nullptr, 16);
    const uint16_t got = crc16((const uint8_t*)body, (uint16_t)strlen(body));
    if (want != got) {
      Serial1.println(F("!ERR,SEC checksum"));
      return;
    }
  }
  a = body;

  if (*a) {
    char* end = nullptr;
    const float b1 = strtof(a, &end);
    if (end == a) { Serial1.println(F("!ERR,SEC needs two distances")); return; }
    const char* p = end;
    const float b2 = strtof(p, &end);
    if (end == p) { Serial1.println(F("!ERR,SEC needs two distances")); return; }
    if (!(b1 > 0.0f) || !(b2 > b1)) {
      Serial1.println(F("!ERR,SEC boundaries must increase from zero"));
      return;
    }
    if (refUpSectors(b1, b2)) return;
    // A crossing of the old boundary says nothing about the new one.
    if (sectorBound[0] != b1 || sectorBound[1] != b2) sectorReset();
    sectorBound[0] = b1;
    sectorBound[1] = b2;
    bestSavePending = true;       // they belong to the track, so persist them
  }
  Serial1.print(F("!SEC,"));
  Serial1.print(sectorBound[0], 1);
  Serial1.print(',');
  Serial1.println(sectorBound[1], 1);
}


// ---- "TRK": install a venue from the ground station ------------------------
// A track is four numbers for the start/finish line plus a centreline, and
// both used to be compiled in. That is a terrible place for them. The line is
// the one value in the lap engine that fails SILENTLY when it is wrong - a
// heading more than 90 degrees out inverts the sign of `along` and the
// crossing test can never fire - and Chuckwalla shipped exactly that way
// through four sessions and 34 real crossings before anyone measured it.
//
// An upload used to land in its own pair of slots, keep its own 9.6 kB float
// copy of the centreline and persist to its own binary file (TRACK.DAT). It
// now WRITES /TRACKS/<name>.TRK and re-scans the card, so what arrives is an
// ordinary card venue - indistinguishable from one copied over with a card
// reader, and subject to the same header parse and the same CRC on the way
// back in. Points stage in ctrkXi/ctrkYi, the arrays a resident venue uses,
// so the receive buffer costs nothing extra and the cap is CTRK_MAX_POINTS
// instead of the 1200 the float buffer could hold. 1200 was coarser than the
// files on the card, which meant an uploaded venue and a copied one had
// different geometry.
//
// The wire format is the project's usual: plain text lines, each optionally
// ending "*XXXX" with a CRC-16/CCITT-FALSE over the body. The per-line CRC
// catches corruption; a SECOND CRC, accumulated over every point line and
// checked at TRK END, catches the things a per-line check cannot - a line that
// never arrived, or two that arrived out of order.
//
//   TRK NEW <name> <lat0> <lon0> <spacing> <n> <length> <halfWindow>
//           <sfLat> <sfLon> <sfHdg> <sfHalfWidth>
//   TRK PT <idx> <x> <y> <x> <y> ...        DECIMETRES as integers, up to
//                                           8 pairs, idx = the first
//   TRK END <crc16 of the PT bodies> [<sec1> <sec2>]
//   TRK                 what is staged, and what the card holds for it
//   TRK CLEAR <name>    delete that venue's file and re-scan
//
// mLat/mLon are NOT on the wire. They are derived on the car from lat0 with
// the same expansion lineGeometry() uses, which is the same one the GUI uses
// to make x and y - so deriving them cannot disagree with the sender, whereas
// transmitting them could.
//
// SECTORS ride on TRK END rather than arriving as a separate SEC command
// afterwards. The file is written at END, so a boundary that turned up after
// that would live in the live globals and not in the one source - which is
// the exact shape of the problem this change exists to remove.

// TRK NEW's header is held aside until TRK END validates the payload, so a
// failed upload cannot leave half a definition behind.
static double   upTrkPending[4];          // lat0, lon0, sfLat, sfLon
static float    upTrkPendF[4];            // spacing, length, sfHdg, sfHalfWidth
static uint16_t upTrkPendHw = 0;
static char     upTrkPendName[20];

// TRK NEW's ten numeric fields AS TEXT, in the order they arrive:
//
//   0 lat0   1 lon0   2 spacing   3 n   4 length
//   5 halfWindow   6 sfLat   7 sfLon   8 sfHdg   9 sfHalfWidth
//
// Kept because the car must not RE-FORMAT them. ArduinoCore-sam's printFloat()
// rounds by adding 0.5/10^digits and then pulls digits out with a repeated
// `remainder *= 10.0`; after eight of those the accumulated error is about the
// size of the eighth digit, so ORIGIN printed at %.8f can disagree with the
// correctly-rounded text the GUI sent - and gui/export_trk.py writes that same
// text when it exports the same venue with a card reader.
//
// Two writers of one file format have to produce one file, or "diff the card
// against gui/tracks/sd" stops being a test of whether the card is current;
// and with /TRACKS the only venue source, that is the only test there is. So
// each number is parsed AND kept: parsed to validate it and to use it, kept to
// write back exactly as it arrived.
#define UPTRK_RAW_MAX 180
#define UPTRK_FIELDS  10
static char     upTrkPendRaw[UPTRK_RAW_MAX];
static char*    upTrkPendTok[UPTRK_FIELDS];
static uint8_t  upTrkPendTokN = 0;

static uint16_t upTrkWant = 0;            // points TRK NEW promised
static uint16_t upTrkHave = 0;            // points accepted so far
static uint16_t upTrkCrc = 0xFFFF;        // running CRC over the PT bodies
static bool     upTrkStaging = false;

// The staged venue, written to /TRACKS as a .TRK file. Returns the 8.3 name
// it used, or nullptr.
static const char* ctrkWriteStaged(const char* secText) {
  static char fname[13];
  if (!sdReady && !sdBegin()) return nullptr;
  const uint16_t np = upTrkWant;
  if (np < 8) return nullptr;
  // The CRC belongs in the header, so it is computed before anything is
  // written, over the points exactly as ctrkLoad will reconstruct them: all of
  // x as little-endian int16, then all of y. That is the same byte sequence
  // ctrkLoad checks, so a file written here and rejected there means the CARD
  // is at fault - not two formulas disagreeing.
  const uint16_t bytes = (uint16_t)(np * sizeof(int16_t));
  const uint16_t crc = crc16_upd(crc16((const uint8_t*)ctrkXi, bytes),
                                 (const uint8_t*)ctrkYi, bytes);
  // Every field the GUI sent, written back as the GUI wrote it. If a
  // re-scan of this venue has lost the staged text - it cannot, but a future
  // caller might - refuse rather than invent a header.
  if (upTrkPendTokN < UPTRK_FIELDS) return nullptr;
  ctrkFileName(upTrkPendName, fname, sizeof(fname));
  // A copy of this name left at the root is SHADOWED, not deleted: ctrkScan
  // prefers /TRACKS and skips the root duplicate, so the stale file is inert.
  // Deleting it would be the wrong risk to take - an 8.3 name collision with
  // something hand-made would destroy a file the car never wrote.
  File f = sdCreate(DIR_TRACKS, fname);
  if (!f) return nullptr;
  // LF, NOT println(). ArduinoCore-sam's Print::println() writes "\r\n"
  // (Print.cpp), and gui/export_trk.py writes "\n" - which by itself made the
  // two files differ on every line.
  #define TRKEOL() f.write('\n')
  f.print(F("# "));
  f.print(upTrkPendName);
  f.print(F(" - uploaded over the radio from the GUI's Track Editor."));
  TRKEOL();
  f.print(F("# LINE is lat lon TRAVELDEG HALFWIDTH, and TRAVELDEG is the"));
  TRKEOL();
  f.print(F("# direction CARS GO ACROSS the line, not the bearing the paint"));
  TRKEOL();
  f.print(F("# runs along. Those differ by 90, and more than 90 degrees of"));
  TRKEOL();
  f.print(F("# error times no laps at all."));
  TRKEOL();
  f.print(F("VENUE "));   f.print(upTrkPendName);        TRKEOL();
  // Verbatim, from the command. See upTrkPendTok.
  f.print(F("ORIGIN "));  f.print(upTrkPendTok[0]);
  f.print(' ');           f.print(upTrkPendTok[1]);      TRKEOL();
  f.print(F("SPACING ")); f.print(upTrkPendTok[2]);      TRKEOL();
  f.print(F("LENGTH "));  f.print(upTrkPendTok[4]);      TRKEOL();
  f.print(F("POINTS "));  f.print(np);                   TRKEOL();
  f.print(F("WINDOW "));  f.print(upTrkPendHw);          TRKEOL();
  f.print(F("LINE "));    f.print(upTrkPendTok[6]);
  f.print(' ');           f.print(upTrkPendTok[7]);
  f.print(' ');           f.print(upTrkPendTok[8]);
  f.print(' ');           f.print(upTrkPendTok[9]);      TRKEOL();
  if (secText[0]) {
    f.print(F("SECTORS ")); f.print(secText);            TRKEOL();
  } else {
    f.print(F("# no sectors for this venue: the whole lap is sector 1"));
    TRKEOL();
  }
  char hex[8];
  snprintf(hex, sizeof(hex), "%04X", crc);
  f.print(F("CRC ")); f.print(hex);                      TRKEOL();
  f.print(F("# decimetres east/north of ORIGIN, in the direction of travel"));
  TRKEOL();
  f.print(F("XY"));                                      TRKEOL();
  for (uint16_t k = 0; k < np; k++) {
    f.print((long)ctrkXi[k]);
    f.print(' ');
    f.print((long)ctrkYi[k]);
    TRKEOL();
  }
  #undef TRKEOL
  f.close();
  return fname;
}

// What the car has for the venue last named by an upload. Field 1 is 1 when
// the card holds that venue, which is the only thing "loaded" can mean now
// that the card is the only place a venue can be.
static void upTrkReport(void) {
  Serial1.print(F("!TRK,"));
  const uint8_t at = upTrkPendName[0] ? trackIndexOf(upTrkPendName)
                                      : TRACK_NONE;
  if (at >= trackSlotN) {
    Serial1.print(F("0,,0,0,0,0,0,0,0,0,"));
    Serial1.println(upTrkStaging ? upTrkHave : 0);
    return;
  }
  const TrackSlot* sl = &trackSlot[at];
  Serial1.print('1'); Serial1.print(',');
  Serial1.print(sl->nameBuf); Serial1.print(',');
  Serial1.print(sl->mapN); Serial1.print(',');
  Serial1.print(sl->mapSpacing, 4); Serial1.print(',');
  Serial1.print(sl->mapLength, 2); Serial1.print(',');
  Serial1.print(sl->mapWindow); Serial1.print(',');
  Serial1.print(sl->line.lat, 7); Serial1.print(',');
  Serial1.print(sl->line.lon, 7); Serial1.print(',');
  Serial1.print(sl->line.headingDeg, 2); Serial1.print(',');
  Serial1.print(sl->line.halfWidth, 1); Serial1.print(',');
  Serial1.println(upTrkStaging ? upTrkHave : 0);
}

static void handleTrkCommand(const char* line) {
  const char* a = line + 3;
  while (*a == ' ') a++;

  // Same optional "*XXXX" as CAL, SEC and REF, and CHECKED. strtof stops at
  // the '*' on its own, so an unverified line would parse and appear to work,
  // which is the failure to avoid rather than the one to rely on.
  char body[200];
  strncpy(body, a, sizeof(body) - 1);
  body[sizeof(body) - 1] = '\0';
  char* star = strrchr(body, '*');
  if (star && strlen(star) == 5) {
    *star = '\0';
    const uint16_t want = (uint16_t)strtoul(star + 1, nullptr, 16);
    const uint16_t got = crc16((const uint8_t*)body, (uint16_t)strlen(body));
    if (want != got) {
      Serial1.println(F("!ERR,TRK checksum"));
      return;
    }
  }
  a = body;

  if (!*a || *a == '?') { upTrkReport(); return; }

  if (strncasecmp(a, "CLEAR", 5) == 0) {
    // A NAME is required. The old bare "TRK CLEAR" dropped whatever happened
    // to be in the upload slots, which was unambiguous because there was only
    // ever one. It would now mean "delete a venue off the card", and that is
    // not a thing to do on an implied target.
    const char* p = a + 5;
    while (*p == ' ') p++;
    if (!*p) { Serial1.println(F("!ERR,TRK CLEAR needs a venue name")); return; }
    char nm[20];
    uint8_t i = 0;
    while (p[i] && p[i] != ' ' && i < sizeof(nm) - 1) { nm[i] = p[i]; i++; }
    nm[i] = '\0';
    const uint8_t at = trackIndexOf(nm);
    if (at >= trackSlotN || !trackSlot[at].file[0]) {
      Serial1.println(F("!ERR,TRK CLEAR no such venue on the card"));
      return;
    }
    char fn[13];
    strncpy(fn, trackSlot[at].file, sizeof(fn) - 1);
    fn[sizeof(fn) - 1] = '\0';
    upTrkStaging = false;
    upTrkWant = upTrkHave = 0;
    if (!(sdReady || sdBegin())) {
      Serial1.println(F("!ERR,TRK CLEAR no card"));
      return;
    }
    sdForget(DIR_TRACKS, fn);
    const uint8_t got = trackRescan();
    Serial1.print(F("!TRK,CLEAR,"));
    Serial1.print(fn);
    Serial1.print(',');
    Serial1.println(got);
    return;
  }

  if (strncasecmp(a, "NEW", 3) == 0) {
    const char* p = a + 3;
    while (*p == ' ') p++;
    char name[20];
    uint8_t i = 0;
    while (p[i] && p[i] != ' ' && i < sizeof(name) - 1) { name[i] = p[i]; i++; }
    name[i] = '\0';
    p += i;
    if (!*name) { Serial1.println(F("!ERR,TRK NEW needs a name")); return; }
    // The numeric tail, kept as the sender wrote it. Copied BEFORE anything is
    // parsed, because strtod walks `p` as it goes.
    if (strlen(p) >= UPTRK_RAW_MAX) {
      Serial1.println(F("!ERR,TRK NEW line too long"));
      return;
    }
    strcpy(upTrkPendRaw, p);
    upTrkPendTokN = 0;
    for (char* q = upTrkPendRaw; *q && upTrkPendTokN < UPTRK_FIELDS; ) {
      while (*q == ' ' || *q == '\t') q++;
      if (!*q) break;
      upTrkPendTok[upTrkPendTokN++] = q;
      while (*q && *q != ' ' && *q != '\t') q++;
      if (*q) *q++ = '\0';
    }
    if (upTrkPendTokN < UPTRK_FIELDS) {
      Serial1.println(F("!ERR,TRK NEW needs 11 fields"));
      return;
    }
    // Parsed through one loop and one array rather than ten named locals, so
    // "a field is missing" is one test instead of ten.
    double v[10];
    for (uint8_t k = 0; k < 10; k++) {
      char* e = nullptr;
      v[k] = strtod(p, &e);
      if (e == p) { Serial1.println(F("!ERR,TRK NEW needs 11 fields")); return; }
      p = e;
    }
    const double lat0 = v[0], lon0 = v[1];
    const float spacing = (float)v[2];
    const long  n = (long)v[3];
    const float length = (float)v[4];
    const long  hw = (long)v[5];
    const double sfLat = v[6], sfLon = v[7];
    const float sfHdg = (float)v[8], sfHw = (float)v[9];
    // Refused rather than clamped. Every one of these would produce a track
    // that looks loaded and times nothing, which is the state this whole
    // command exists to make impossible to reach by accident.
    if (n < 8 || n > CTRK_MAX_POINTS) {
      Serial1.print(F("!ERR,TRK point count 8.."));
      Serial1.println(CTRK_MAX_POINTS);
      return;
    }
    if (!(spacing > 0.1f) || !(length > 50.0f) || !(sfHw >= 2.0f)
        || !(sfHw <= 200.0f) || !(sfHdg >= 0.0f) || !(sfHdg < 360.0f)
        || !(fabs(lat0) <= 90.0) || !(fabs(lon0) <= 180.0)
        || !(fabs(sfLat) <= 90.0) || !(fabs(sfLon) <= 180.0)) {
      Serial1.println(F("!ERR,TRK NEW values out of range"));
      return;
    }
    if (hw < 2 || hw >= n / 2) {
      // The projection search window must stay well inside half the track's
      // closest self-approach, or a noisy fix snaps onto the wrong leg where
      // the circuit doubles back and s jumps by hundreds of metres.
      Serial1.println(F("!ERR,TRK halfWindow must be 2..n/2"));
      return;
    }
    // The points stage into the RESIDENT centreline's arrays, so whatever was
    // in them stops being a centreline right here rather than at TRK END. A
    // half-overwritten table must never be reachable: the projection would
    // snap across the cliff between the new points and the old ones and
    // invent laps. The venue it belonged to is still on the card and is
    // re-read the next time the car is near it.
    ctrkSlot = TRACK_NONE;
    trkHaveLast = false;
    upTrkStaging = true;
    upTrkWant = (uint16_t)n;
    upTrkHave = 0;
    upTrkCrc = 0xFFFF;
    upTrkPending[0] = lat0; upTrkPending[1] = lon0;
    upTrkPending[2] = sfLat; upTrkPending[3] = sfLon;
    upTrkPendF[0] = spacing; upTrkPendF[1] = length;
    upTrkPendF[2] = sfHdg; upTrkPendF[3] = sfHw;
    upTrkPendHw = (uint16_t)hw;
    strncpy(upTrkPendName, name, sizeof(upTrkPendName) - 1);
    upTrkPendName[sizeof(upTrkPendName) - 1] = '\0';
    Serial1.print(F("!TRK,NEW,"));
    Serial1.println(upTrkWant);
    return;
  }

  if (strncasecmp(a, "PT", 2) == 0) {
    if (!upTrkStaging) { Serial1.println(F("!ERR,TRK PT before NEW")); return; }
    const char* p = a + 2;
    char* end = nullptr;
    const long idx = strtol(p, &end, 10);
    if (end == p) { Serial1.println(F("!ERR,TRK PT needs an index")); return; }
    if (idx != (long)upTrkHave) {
      // Say where we actually are so the sender can resume rather than restart.
      Serial1.print(F("!ERR,TRK PT out of order, next "));
      Serial1.println(upTrkHave);
      return;
    }
    p = end;
    uint16_t added = 0;
    while (upTrkHave < upTrkWant) {
      // DECIMETRES, as integers, which is the unit the file stores and the
      // projection reads. Nothing is rounded here: the sender quantised once
      // and this stores what it was given.
      //
      // It used to receive "%.2f" metres and round them itself, which is one
      // number rounded twice. Measured over all eight venues, that put 51 to
      // 769 points a venue one decimetre away from what gui/export_trk.py
      // writes for the SAME venue - and the CRC with them, so an uploaded
      // file and an exported file could never be compared. With one source on
      // the card, that comparison is the only way to tell a current card from
      // a stale one.
      const long qx = strtol(p, &end, 10);
      if (end == p) break;
      p = end;
      const long qy = strtol(p, &end, 10);
      if (end == p) { Serial1.println(F("!ERR,TRK PT odd field count")); return; }
      p = end;
      if (qx < -32768L || qx > 32767L || qy < -32768L || qy > 32767L) {
        Serial1.print(F("!ERR,TRK PT point "));
        Serial1.print(upTrkHave);
        Serial1.println(F(" is over 3276.7 m from the origin"));
        return;
      }
      ctrkXi[upTrkHave] = (int16_t)qx;
      ctrkYi[upTrkHave] = (int16_t)qy;
      upTrkHave++;
      added++;
    }
    if (!added) { Serial1.println(F("!ERR,TRK PT no points")); return; }
    // The payload CRC runs over the TEXT, not over the parsed floats. Text is
    // exactly what was sent; re-deriving a float on two machines and expecting
    // the same bits is a bet there is no reason to take.
    upTrkCrc = crc16_upd(upTrkCrc, (const uint8_t*)a, (uint16_t)strlen(a));
    Serial1.print(F("!TRK,PT,"));
    Serial1.println(upTrkHave);
    return;
  }

  if (strncasecmp(a, "END", 3) == 0) {
    if (!upTrkStaging) { Serial1.println(F("!ERR,TRK END before NEW")); return; }
    const char* p = a + 3;
    char* end = nullptr;
    const unsigned long want = strtoul(p, &end, 16);
    if (end == p) { Serial1.println(F("!ERR,TRK END needs a CRC")); return; }
    p = end;
    // Sectors are optional, and absent means "the whole lap is sector 1"
    // rather than "keep whatever was there", because what was there belongs
    // to a different venue.
    // Kept as text, like the header fields above, and for the same reason -
    // "1843.20 3278.30" has to land in the file as the GUI wrote it. Parsed
    // only to check both are present and ordered.
    char secText[40] = "";
    {
      const char* q = p;
      char* e2 = nullptr;
      const float a0 = strtof(q, &e2);
      if (e2 != q) {
        const char* r = e2;
        const float a1 = strtof(r, &e2);
        if (e2 != r && a0 > 0.0f && a1 > a0) {
          while (*p == ' ') p++;
          strncpy(secText, p, sizeof(secText) - 1);
          secText[sizeof(secText) - 1] = '\0';
          // Trim anything after the two numbers, and any trailing space.
          char* z = secText + strlen(secText);
          while (z > secText && (z[-1] == ' ' || z[-1] == '\t')) *--z = '\0';
        }
      }
    }
    if (upTrkHave != upTrkWant) {
      Serial1.print(F("!ERR,TRK END have "));
      Serial1.print(upTrkHave);
      Serial1.print(F(" of "));
      Serial1.println(upTrkWant);
      return;
    }
    if ((uint16_t)want != upTrkCrc) {
      Serial1.print(F("!ERR,TRK END payload CRC, got "));
      Serial1.println(upTrkCrc, HEX);
      upTrkStaging = false;
      return;
    }
    upTrkStaging = false;
    const char* fn = ctrkWriteStaged(secText);
    if (!fn) {
      Serial1.println(F("!ERR,TRK END could not write the file"));
      return;
    }
    // Re-scanned, then read back. The read-back is the point: it parses the
    // header this just wrote and checks the points against the CRC in it, so
    // a bad card is caught here - at the pit wall, with the sender still
    // listening - and not at the first lap.
    const uint8_t got = trackRescan();
    const uint8_t at = trackIndexOf(upTrkPendName);
    const bool back = (at < trackSlotN) && ctrkLoad(at);
    Serial1.print(F("!TRK,OK,"));
    Serial1.print(upTrkPendName);
    Serial1.print(',');
    Serial1.print(upTrkWant);
    Serial1.print(',');
    Serial1.print(at);
    Serial1.print(',');
    Serial1.print(fn);
    Serial1.print(',');
    Serial1.print(got);
    Serial1.print(',');
    Serial1.println(back ? F("verified") : F("WROTE BUT COULD NOT READ BACK"));
    Serial.print(F("venue uploaded: "));
    Serial.print(upTrkPendName);
    Serial.print(F(" -> " DIR_TRACKS "/"));
    Serial.print(fn);
    Serial.print(F(", slot "));
    Serial.print(at);
    Serial.println(back ? F(", read back ok") : F(", READ BACK FAILED"));
    return;
  }

  Serial1.println(F("!ERR,TRK ?"));
}

// ---- this session's bests, for the phone ------------------------------------
// Since power-on or the phone's NEWSESSION, at one venue: going to another starts
// again. Only laps that
// began at the start/finish line count. A lap begun by forcing the track starts
// wherever the car happened to be, and would leave a false fastest sector.
static uint32_t sessBestMs = 0;
static uint32_t sessSecMs[SECTOR_COUNT] = {0, 0, 0};   // fastest; 0 = none yet
static uint32_t lastSecMs[SECTOR_COUNT] = {0, 0, 0};   // the previous lap's
static uint8_t  lastMark[SECTOR_COUNT] = {0, 0, 0};    // and sectorMark() of each
static float    sessBound[SECTOR_COUNT - 1] = {0.0f, 0.0f};
static char     sessTrack[20] = "";
static bool     lapFromLine = false;

// Forget what no longer applies: everything at a new venue, the sector times
// when the boundaries move.
static void sessCheck() {
  if (trackId == TRACK_NONE) return;
  const bool moved = strcasecmp(sessTrack, trackName(trackId)) != 0;
  if (moved) {
    strncpy(sessTrack, trackName(trackId), sizeof(sessTrack) - 1);
    sessBestMs = 0;
  }
  if (moved || sessBound[0] != sectorBound[0] || sessBound[1] != sectorBound[1]) {
    memcpy(sessBound, sectorBound, sizeof(sessBound));
    memset(sessSecMs, 0, sizeof(sessSecMs));
    memset(lastSecMs, 0, sizeof(lastSecMs));
    memset(lastMark, 0, sizeof(lastMark));
  }
}

// A new session asked for: the bests start again. The lap in progress began in
// the old session, so it does not count towards the new one.
static void sessReset() {
  sessBestMs = 0;
  memset(sessSecMs, 0, sizeof(sessSecMs));
  memset(lastSecMs, 0, sizeof(lastSecMs));
  memset(lastMark, 0, sizeof(lastMark));
  lapFromLine = false;
}

// Reference lap's elapsed ms at a distance; 0 = it does not say. Interpolated
// between the nearest bins that hold a time, since a bin can be empty.
static uint32_t refMsAt(float dist) {
  float aD = 0.0f, aT = 0.0f;
  for (uint16_t i = 0; i < refBestCount; i++) {
    if (!refBest[i]) continue;
    const float d = (i + 1) * REF_STEP_M;       // the bin's far edge
    const float t = refBest[i] * 10.0f;
    if (d >= dist) return (uint32_t)(aT + (t - aT) * (dist - aD) / (d - aD) + 0.5f);
    aD = d;
    aT = t;
  }
  return 0;
}

// The reference lap's three sectors; all 0 if there is none for this venue.
static void refSectors(uint32_t* ref) {
  memset(ref, 0, SECTOR_COUNT * sizeof(uint32_t));
  if (trackId == TRACK_NONE || !refValid || !refBestCount || !bestHere()) return;
  if (!(sectorBound[0] > 0.0f) || !(sectorBound[1] > sectorBound[0])) return;
  const uint32_t r1 = refMsAt(sectorBound[0]);
  const uint32_t r2 = refMsAt(sectorBound[1]);
  if (!r1 || r2 <= r1 || bestLapMs <= r2) return;
  ref[0] = r1; ref[1] = r2 - r1; ref[2] = bestLapMs - r2;
}

// 2 = faster than the reference, 1 = the session's fastest, 0 = neither.
// Against the reference in tenths, as shown: its sectors are only good to
// about 0.05 s, and equal numbers must not be called faster.
static uint8_t sectorMark(uint32_t ms, uint32_t ref, uint32_t best) {
  if (!ms) return 0;
  if (ref && (ms + 50) / 100 < (ref + 50) / 100) return 2;
  return (!best || ms <= best) ? 1 : 0;
}

// `ref` is the reference the lap was driven against, which it may since have
// replaced. A sector that touches the line needs a clean crossing there.
static void sessAddLap(const LapRec* r, const uint32_t* ref, bool full,
                       bool endClean) {
  sessCheck();
  for (uint8_t i = 0; i < SECTOR_COUNT; i++) {
    lastSecMs[i] = lapFromLine ? r->sec[i] : 0;
    const bool ok = full && (i > 0 || lapStartClean)
                    && (i < SECTOR_COUNT - 1 || endClean);
    lastMark[i] = ok ? sectorMark(lastSecMs[i], ref[i], sessSecMs[i]) : 0;
    if (ok && lastSecMs[i] && (!sessSecMs[i] || lastSecMs[i] < sessSecMs[i]))
      sessSecMs[i] = lastSecMs[i];
  }
  if (r->record && lapFromLine && (!sessBestMs || r->lapMs < sessBestMs)) sessBestMs = r->lapMs;
}

#if TLM_MIRROR3
// "!SECT,<running>,<ref s1,s2,s3>,<s1,s2,s3>,<marks 1,2,3>,<ref lap>,<best>,<optimal>*<CRC>",
// times in ms, 0 = none (telemetry-framing.md section 8). Sent when it changes
// and once a second. Checksummed because a damaged digit would still look like
// a lap time.
static void phoneSectors(bool repeat) {
  sessCheck();
  const bool split = sectorBound[0] > 0.0f && sectorBound[1] > sectorBound[0];
  uint32_t ref[SECTOR_COUNT], now[SECTOR_COUNT];
  uint8_t mark[SECTOR_COUNT];
  refSectors(ref);
  const uint32_t refLap = (trackId != TRACK_NONE && refValid && refBestCount
                           && bestHere()) ? bestLapMs : 0;
  // Sectors not finished on this lap keep the previous lap's time, or the last
  // sector's would vanish the moment it is set.
  memcpy(now, lastSecMs, sizeof(now));
  memcpy(mark, lastMark, sizeof(mark));
  uint8_t running = 255;
  if (split && trackId != TRACK_NONE && lapFromLine) {
    running = sectorSeen[1] ? 2 : (sectorSeen[0] ? 1 : 0);
    if (running >= 1) now[0] = sectorSeen[0] ? sectorAtMs[0] : 0;
    if (running == 2) now[1] = sectorSeen[0] ? sectorAtMs[1] - sectorAtMs[0] : 0;
    for (uint8_t i = 0; i < running; i++)
      mark[i] = (i > 0 || lapStartClean)
                ? sectorMark(now[i], ref[i], sessSecMs[i]) : 0;
  }
  const uint32_t optimal = (sessSecMs[0] && sessSecMs[1] && sessSecMs[2])
                           ? sessSecMs[0] + sessSecMs[1] + sessSecMs[2] : 0;
  static char sent[128] = "";
  char line[128];
  snprintf(line, sizeof(line), "!SECT,%u,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%lu,%lu,%lu",
           (unsigned)running, (unsigned long)ref[0], (unsigned long)ref[1],
           (unsigned long)ref[2], (unsigned long)now[0], (unsigned long)now[1],
           (unsigned long)now[2], (unsigned)mark[0], (unsigned)mark[1],
           (unsigned)mark[2], (unsigned long)refLap,
           (unsigned long)sessBestMs, (unsigned long)optimal);
  if (!repeat && strcmp(line, sent) == 0) return;
  strcpy(sent, line);
  char crc[8];
  snprintf(crc, sizeof(crc), "*%04X",
           (unsigned)crc16((const uint8_t*)line, (uint16_t)strlen(line)));
  Serial3.print(line);
  Serial3.println(crc);
}
#endif

// Start timing a lap at a crossing. `clean`: fast enough to time a record.
static void lapBegin(uint32_t atMs, bool clean) {
  lapFromLine = true;
  lapStartClean = clean;
  lapArmed = false;
  lapAtLine = true;
  lapLost = false;
  lapSeen = 0;
  sectorReset();
  lapStartMs = atMs;
  lapDistM = 0.0f;
  lapElapsedS = 0.0f;
  refCurCount = 0;
  memset(refCur, 0, sizeof(refCur));
}

static void lapComplete(uint32_t nowMs, bool endClean) {
  // All the way round? Without a centreline, all that can be said is that the
  // position was never lost.
  const bool full = lapMapped ? (lapSeen == 3) : !lapLost;
  const bool record = full && lapStartClean && endClean;
  float lapS = (nowMs - lapStartMs) / 1000.0f;
  // Only if the tick has not run since the track was detected (a download is
  // on): this lap must be compared with the stored reference, not replace it.
  if (refLoadPending) refService();
  uint32_t refWas[SECTOR_COUNT];      // before this lap can replace it
  refSectors(refWas);
  if (lapS >= LAP_MIN_SECONDS && refCurCount > 0) {
    // A faster lap, or the first at a venue with no reference. Each venue has its
    // own (refService() loads it), so nothing is lost by taking this one. A
    // reference for elsewhere can still be held if the card would not read.
    const bool foreign = (bestLapMs != 0) && (trackId != TRACK_NONE)
                         && !bestHere();
    bool better = (bestLapMs == 0) || foreign || (lapS * 1000.0f < bestLapMs);
    // The lock protects a reference. With none here there is nothing to protect.
    if (better && record && (!refLocked || foreign || bestLapMs == 0)) {
      bestLapMs = (uint32_t)(lapS * 1000.0f);
      memcpy(refBest, refCur, sizeof(refBest));
      refBestCount = refCurCount;
      refValid = true;
      // Straight onto the card, so a faster lap survives a power cycle - but
      // written on the next tick, not here: see bestSavePending.
      bestSavePending = true;
      // Earned here, so it belongs here - recorded by NAME, which survives
      // the table being rebuilt around it.
      strncpy(bestTrackName, trackName(trackId), sizeof(bestTrackName));
      bestTrackName[sizeof(bestTrackName) - 1] = '\0';
      Serial.print(F("new best lap "));
      Serial.print(lapS, 3);
      Serial.print(F(" s at "));
      Serial.println(trackName(trackId));
      bestReport();
    }
    lapCount++;
    // Milliseconds straight from the clock, not via the float seconds: the pit
    // wall wants thousandths, and lapS has already lost precision on its way
    // through a float.
    lapTimeMs = nowMs - lapStartMs;
    LapRec rec;
    rec.lapMs = lapTimeMs;
    // Cumulative crossings to per-sector durations. A sector that was never
    // crossed stays 0 - which happens on an out-lap joined mid-way, and is
    // exactly the case that should not be reported as a fast sector.
    const uint32_t c1 = sectorSeen[0] ? sectorAtMs[0] : 0;
    const uint32_t c2 = sectorSeen[1] ? sectorAtMs[1] : 0;
    rec.sec[0] = sectorSeen[0] ? c1 : 0;
    rec.sec[1] = (sectorSeen[0] && sectorSeen[1] && c2 >= c1) ? (c2 - c1) : 0;
    rec.sec[2] = (sectorSeen[1] && lapTimeMs >= c2) ? (lapTimeMs - c2) : 0;
    rec.record = record;
    lapLogAdd(lapCount, &rec);
    lapEmit(&Serial1, "!LAP,", lapCount, &rec);
    sessAddLap(&rec, refWas, full, endClean);
    if (full) trackSettled = true;
  }
  lapBegin(nowMs, endClean);
}

// Commit to a venue at a crossing of its line.
static void trackDetected(uint8_t i, uint32_t atMs, bool clean) {
  trackId = i;
  Serial.print(F("track detected: "));
  Serial.println(trackName(i));
  Serial1.print(F("!TRACK,"));
  Serial1.print(i);
  Serial1.print(',');
  Serial1.println(trackName(i));
  linePendMs[i] = 0;
  refLoadPending = true;               // on the next tick, not at the line
  lapBegin(atMs, clean);
}

// Called once per GPS fix.
static void lapEngine() {
  if (gpsLatDeg == 0.0 && gpsLonDeg == 0.0) return;
  // AND NOT WITHOUT A LOCK. The receiver emits 2400.0000N / 12100.0000E with
  // fixQual 0 before it has one, and that parses as a perfectly good position
  // off the coast of Taiwan - the same placeholder that has had to be screened
  // out of every PC-side analysis of these logs. Timing a lap against it is
  // meaningless, and anchoring the jump test below on it is worse.
  if (gpsFixQual == 0) return;
  const uint32_t now = millis();

  // Is the right venue's centreline in SRAM? Normally answered in the paddock
  // on the first fix of the day, standing still, long before a lap. Costs a
  // distance comparison per venue file and nothing else until the answer
  // changes.
  ctrkConsider(gpsLatDeg, gpsLonDeg);

  // LAP TIMING RUNS IN TWO LAYERS, and which is underneath is the whole
  // point. LAYER 1 is the receiver: it is evaluated on every fix, it depends
  // on nothing else in this firmware, and it alone decides whether there is a
  // usable position at all. LAYER 2 is the six-state filter, laid on top and
  // believed only while it agrees with layer 1. Lap timing therefore cannot
  // be worse than plain GPS, which is the floor it has to have - on TLM002
  // the filter settled 124 m out within seconds of a cold-boot start, stayed
  // 118-148 m out for all 491 s, and the lap engine inherited that completely
  // and silently: lapTrack read -1 for the whole log and three laps the raw
  // fixes cross cleanly were never timed.
  //
  // Layer 2 is kept because the refinement is real - the fused trace sits
  // 1.78 m from the centreline against the raw 1.96 m - and not because it
  // can be shown to change a lap time. On TLM000 with a healthy filter the
  // two agree on all eight crossings to a mean of 0.053 s, and there is no
  // ground truth to say which is nearer. That is a reason to keep the better
  // estimate, not a reason to bet the session on it.
  //
  // ---- LAYER 1: the receiver ----------------------------------------------
  // A FIX THAT CANNOT BE TRUE IS REJECTED HERE, explicitly. The filter's
  // innovation gate used to drop spliced-NMEA position spikes as a side
  // effect of being in the path; now that it is no longer load-bearing, the
  // test is its own and is countable. Spliced sentences in these logs have
  // reached 45345 degrees of heading and 3.4 million mph, and position comes
  // apart the same way.
  static double lapLastLat = 0.0, lapLastLon = 0.0;
  static uint32_t lapLastFixMs = 0;
  static uint8_t lapBadRun = 0;
  const double prevRawLat = lapLastLat, prevRawLon = lapLastLon;
  bool prevRawOk = (lapLastFixMs != 0);
  if (lapLastFixMs != 0 && now > lapLastFixMs) {
    const float dt = (now - lapLastFixMs) / 1000.0f;
    if (dt < 10.0f) {                       // after a long gap, anything goes
      const double phi = gpsLatDeg * DEG_TO_RAD;
      const double mLat = 111132.92 - 559.82 * cos(2 * phi);
      const double mLon = 111412.84 * cos(phi);
      const double dN = (gpsLatDeg - lapLastLat) * mLat;
      const double dE = (gpsLonDeg - lapLastLon) * mLon;
      // What the car could have covered flat out, plus the fix noise.
      const float limit = LAP_SPEED_MAX_MPH * MPH_TO_MS_F * dt + 15.0f;
      if (dN * dN + dE * dE > (double)limit * limit) {
        lapBadFix++;
        // A SHORT run is a spike and the old anchor is still the good one. A
        // SUSTAINED run means the ANCHOR is what is wrong, and refusing every
        // fix against a bad reference is a one-way door - the same shape of
        // mistake as the filter's position gate, which sat 125 m out for a
        // whole session because nothing could clear it. So fall through and
        // re-anchor rather than reject the world.
        if (++lapBadRun < LAP_BADFIX_RUN) return;
        Serial.println(F("LAP: fix gate re-anchoring - the reference was bad"));
        prevRawOk = false;                  // the old anchor was the bad one
      }
    }
  }
  lapBadRun = 0;
  lapLastLat = gpsLatDeg;
  lapLastLon = gpsLonDeg;
  lapLastFixMs = now;

  const float dopplerMph = gpsSpeedKnots * KNOTS_TO_MPH;
  double useLat = gpsLatDeg, useLon = gpsLonDeg;
  float  useMph = dopplerMph;

  // ---- LAYER 2: the filter, while it agrees with layer 1 ------------------
  static bool   lapFusedOn = false;         // which source the last fix used
  static bool   lapFusedPrevOk = false;     // and whether it left a position
  static double lapFusedPrevLat = 0.0, lapFusedPrevLon = 0.0;
  static uint8_t lapFuseBadRun = 0;
  bool wantFused = false;
  double fLat = 0.0, fLon = 0.0;
  float fMph = 0.0f;
  if (fuseFix(&fLat, &fLon, &fMph)) {
    const double phi = gpsLatDeg * DEG_TO_RAD;
    const double mLat = 111132.92 - 559.82 * cos(2 * phi);
    const double mLon = 111412.84 * cos(phi);
    const double dN = (fLat - gpsLatDeg) * mLat;
    const double dE = (fLon - gpsLonDeg) * mLon;
    // The filter's own reject radius, applied to the filter. A fused position
    // further from the fix than the filter would tolerate the fix being from
    // it is not a refinement of that fix.
    //
    // WITH HYSTERESIS, because one radius sampled at 10 Hz means a position
    // sitting on it hands over every fix. Give it up at the full radius; take
    // it back only well inside. Between the two the receiver keeps the job and
    // nothing is counted against the filter - 20 m out and closing is a filter
    // converging, not a lost one.
    const double d2 = dN * dN + dE * dE;
    const double hard = (double)FUSE_REJECT_POS * FUSE_REJECT_POS;
    const double back = (double)(FUSE_REJECT_POS * 0.6f)
                        * (FUSE_REJECT_POS * 0.6f);
    if (d2 < (lapFusedOn ? hard : back)) {
      wantFused = true;
      useLat = fLat;
      useLon = fLon;
      lapFuseBadRun = 0;
      // Speed is judged SEPARATELY. A filter can hold position while its speed
      // state is off - and on TLM002 it read 22.3 mph against a true 39.2 -
      // and the crossing test depends on speed only through a 3 mph threshold,
      // so there is no reason to discard a good position over it.
      if (fabsf(fMph - dopplerMph) < LAP_FUSE_SPD_MPH) useMph = fMph;
    } else if (d2 > hard) {
      fuseLapFellBack++;
      // AND MAKE IT RECOVER. Waiting for the filter to notice is what failed
      // on TLM002: it was 125 m out while still accepting fixes, so its own
      // gate counter never climbed. The receiver settles the argument.
      if (++lapFuseBadRun >= LAP_FUSE_BAD_RUN) {
        lapFuseBadRun = 0;
        fuseForceReinit = true;
        Serial.println(F("LAP: fused position disowned - asking for a restart"));
      }
    }
  }

  // THE HANDOVER. The crossing test is a sign change in lineAlongPrev[], so a
  // source switch - up to 25 m in one step - reads exactly like a crossing,
  // and would mint a lap time that never happened or swallow a real one. The
  // previous position of BOTH sources is kept so the stored along-distance can
  // be recomputed in the new source's frame: a handover then costs nothing. If
  // the previous position in that frame is not available, the sample is
  // dropped instead, which costs at most one fix.
  if (wantFused != lapFusedOn) {
    const bool haveP = wantFused ? lapFusedPrevOk : prevRawOk;
    const double pLat = wantFused ? lapFusedPrevLat : prevRawLat;
    const double pLon = wantFused ? lapFusedPrevLon : prevRawLon;
    for (uint8_t i = 0; i < trackSlots(); i++) {
      if (!lineHavePrev[i]) continue;
      const TrackLine* L = trackLine(i);
      if (!L || !haveP) { lineHavePrev[i] = false; continue; }
      float along, lateral;
      lineGeometry(L, pLat, pLon, &along, &lateral);
      lineAlongPrev[i] = along;
    }
    Serial.print(F("LAP: timing on the "));
    Serial.println(wantFused ? F("fused position") : F("receiver"));
    lapFusedOn = wantFused;
  }
  lapFusedPrevOk = wantFused;
  lapFusedPrevLat = fLat;
  lapFusedPrevLon = fLon;

  static float lastGoodMph = 0.0f;
  static uint32_t slewMs = 0;
  float speedMph = useMph;
  if (!(speedMph >= 0.0f) || speedMph > LAP_SPEED_MAX_MPH) {
    speedMph = lastGoodMph;                 // NaN or absurd: hold
  } else if (slewMs) {
    float sdt = (now - slewMs) / 1000.0f;
    if (sdt > 0.0f && sdt < 2.0f) {
      const float maxStep = LAP_SPEED_SLEW_MPH_S * sdt;
      if (speedMph > lastGoodMph + maxStep) speedMph = lastGoodMph + maxStep;
      else if (speedMph < lastGoodMph - maxStep) speedMph = lastGoodMph - maxStep;
    }
  }
  slewMs = now;
  lastGoodMph = speedMph;

  // Distance into the lap. By PROJECTION onto the centreline when the venue
  // has a map - see trackProject() for why that is worth 39 kB of flash - and
  // by integrating ground speed when it does not.
  //
  // The integral stays as the fallback rather than being deleted: it is the
  // reason this system could time laps at a venue nobody had mapped, and that
  // is still true. It is also what runs before the first crossing identifies
  // the track.
  static uint32_t lastMs = 0;
  static uint32_t lastProjMs = 0;
  static uint8_t  lastProjTrack = TRACK_NONE;
  // The MAP, not just the slot. A slot's centreline can change under it now:
  // a card venue has none until its file is read, and a reload replaces the
  // resident points without the id moving.
  static const TrackMap* lastProjMap = nullptr;
  bool projected = false;
  // A fix lost while driving may have hidden any part of the lap, so the next
  // crossing counts. Not when parked: that would add a lap per dropout.
  static float gapMph = 0.0f;
  if (lastMs && now - lastMs > LAP_FIX_GAP_MS
      && (gapMph >= LAP_RECORD_MPH || speedMph >= LAP_RECORD_MPH)) {
    lapLost = true;
    lapArmed = true;
    lapAtLine = false;
  }
  gapMph = speedMph;
  float lapLenM = 0.0f;                 // 0 = no centreline
  if (trackId != TRACK_NONE) {
    bool rev = false;
    const TrackMap* map = trackMapFor(trackId, &rev);
    if (map) {
      lapLenM = map->length;
      // Break the windowed search's continuity when it cannot be trusted. The
      // window is only ~12 m wide at the testbed, so half a second without a
      // fix at racing speed puts the car outside it - and a windowed search
      // that starts from a stale index does not fail loudly, it snaps onto
      // whatever is nearest and reports a confident wrong distance.
      if (lastProjTrack != trackId || map != lastProjMap
          || (lastProjMs && now - lastProjMs > 500)) {
        trkHaveLast = false;
      }
      lastProjMs = now;
      lastProjTrack = trackId;
      lastProjMap = map;
      // Where the line sits on this centreline. Once per venue, not per fix.
      static uint8_t lineSTrack = TRACK_NONE;
      static const TrackMap* lineSMap = nullptr;
      static float   lineSVal = 0.0f;
      if (trackId != lineSTrack || map != lineSMap) {
        const TrackLine* L = trackLine(trackId);
        lineSVal = 0.0f;
        if (L) trackLineS(map, rev, L->lat, L->lon, &lineSVal);
        lineSTrack = trackId;
        lineSMap = map;
        Serial.print(F("LAP: start/finish sits at s = "));
        Serial.print(lineSVal, 1);
        Serial.print(F(" m on "));
        Serial.print(trackName(trackId));
        Serial.println(F("'s centreline; lapDist is measured from there"));
      }
      float sProj, latProj;
      if (trackProject(map, rev, useLat, useLon, &sProj, &latProj)) {
        // FROM THE LINE, not from wherever the table begins, so the car's
        // distance axis is the same axis the GUI indexes a reference on.
        float dl = sProj - lineSVal;
        while (dl < 0.0f) dl += map->length;
        while (dl >= map->length) dl -= map->length;
        // Just crossed and drifted back: still at the start of this lap, not
        // at the end of it. Taken as the end it re-armed the line, crossed
        // both sector boundaries at once and wrote the reference's last bin.
        if (lapAtLine && dl > map->length - LAP_ARM_METRES) dl = 0.0f;
        lapDistM = dl;
        projected = true;
      }
      // Off the track by more than TRACK_MAX_LATERAL_M - in the paddock, say -
      // leaves lapDistM alone rather than reporting a confident projection
      // onto a piece of tarmac the car is nowhere near.
    }
  }
  if (!projected && lastMs && speedMph > LAP_MIN_SPEED_MPH) {
    // Doppler speed never reads exactly zero - it jitters - and because that
    // noise is one-sided it integrates: parked on the bench the car logged
    // 16 m in a few minutes, which passes LAP_ARM_METRES on its own and arms a
    // lap that never happened. Discarding everything below 3 mph costs nothing
    // on a timed lap and makes a stationary car read a stationary zero.
    float dt = (now - lastMs) / 1000.0f;
    if (dt > 0.0f && dt < 2.0f) {
      lapDistM += speedMph * 0.44704f * dt;      // mph -> m/s
    }
  }
  lastMs = now;
  lapElapsedS = (now - lapStartMs) / 1000.0f;
  lapMapped = lapLenM > 0.0f;
  if (lapDistM > LAP_ARM_METRES
      && (!lapMapped || lapDistM < lapLenM - LAP_ARM_METRES)) {
    lapArmed = true;
    lapAtLine = false;
  }
  if (projected) {
    const float part = lapDistM / lapLenM;
    if (part > 0.20f && part < 0.45f) lapSeen |= 1;
    if (part > 0.55f && part < 0.80f && (lapSeen & 1)) lapSeen |= 2;
  }

  // Which lines are we testing? Until a track is known, all of them. Once one
  // is, its own - and until a full lap has settled an automatic detection, the
  // same tarmac driven the other way, which replaces it.
  if (trackId == TRACK_NONE) trackSettled = false;
  for (uint8_t i = 0; i < trackSlots(); i++) {
    const TrackLine* L = trackLine(i);
    if (!L) continue;
    bool candidate = (trackId == TRACK_NONE);
    if (!candidate && i != trackId && !trackSettled && !trackForced) {
      const TrackLine* own = trackLine(trackId);
      candidate = own && cosf((L->headingDeg - own->headingDeg) * DEG_TO_RAD) < 0.0f;
    }
    if (i != trackId && !candidate) {
      lineHavePrev[i] = false;            // or it would be stale when next used
      linePendMs[i] = 0;
      continue;
    }
    float along, lateral;
    lineGeometry(L, useLat, useLon, &along, &lateral);
    const bool within = fabs(lateral) < L->halfWidth;
    // Far off in a straight line arms it too: the projection can stick near
    // the line after an odd path, and a missed lap is worse than an extra one.
    if (i == trackId
        && along * along + lateral * lateral > LAP_ARM_METRES * LAP_ARM_METRES) {
      lapArmed = true;
      lapAtLine = false;
    }
    if (lineHavePrev[i]) {
      const bool crossed = lineAlongPrev[i] < 0.0f && along >= 0.0f && within;
      const uint32_t tCross = crossed ? lapCrossTime(lineAlongPrev[i], along,
                                                     lineMsPrev[i], now) : 0;
      const bool clean = speedMph >= LAP_RECORD_MPH
                         && now - lineMsPrev[i] <= LAP_CROSS_GAP_MS;
      if (candidate) {
        // The first line crossed in its own direction of travel identifies
        // both the venue and which way round it is being run. At speed, at
        // once; slower, only when the car then pulls away from the line.
        if (crossed) linePendMs[i] = tCross;
        else if (along < 0.0f) linePendMs[i] = 0;
        if (crossed && speedMph > LAP_MIN_SPEED_MPH) {
          trackDetected(i, tCross, clean);
        } else if (linePendMs[i] && !crossed && within && along < 50.0f
                   && along > lineAlongPrev[i] && speedMph >= LAP_RECORD_MPH) {
          trackDetected(i, linePendMs[i], false);
        }
      } else if (crossed) {
        // No speed gate: at 1.5 mph it cost two real laps in TLM043. The
        // arming, not the speed, is what a parked car cannot get past.
        if (lapArmed) lapComplete(tCross, clean);
        else if (!trackSettled && !trackForced) lapBegin(tCross, clean);
      }
    }
    lineAlongPrev[i] = along;
    lineMsPrev[i] = now;
    lineHavePrev[i] = true;
  }

  if (trackId != TRACK_NONE) {
    // Recomputed because a crossing in the loop above moved lapStartMs, and
    // the first sample of the new lap belongs to the new lap's clock. Before
    // interpolation this was overwritten harmlessly by the next fix; now that
    // lapStartMs is a sub-fix instant it is cheaper to just be right.
    lapElapsedS = (now - lapStartMs) / 1000.0f;
    lapStoreSample();
    lapUpdatePrediction();
    sectorUpdate(lapDistM, now - lapStartMs);
  }
}


// ---- reference laps on the card --------------------------------------------
// ONE A VENUE since 2026-12-29: /TRACKS/<NAME>.REF beside <NAME>.TRK. The SD
// library only does 8.3 names, hence the bare extension. One is in RAM at a time
// (refBest[]), loaded when its venue is detected or forced. /CONFIG/BEST.DAT, the
// single reference before that, now only holds one uploaded for "any venue",
// which is used where a venue has none of its own.
//
// Binary, because it is written just after a start/finish crossing, and 600
// formatted integers cost far more time there than 600 raw ones.
#define REF_EXT     ".REF"
#define BEST_FILE   "BEST.DAT"
// "BL05". Raised whenever the struct changes or lapDistM is measured another way:
// an old profile would be misaligned by metres, not obviously wrong.
#define BEST_MAGIC  0x424C3035UL

struct BestHeader {
  uint32_t magic;
  char     track[20];                 // the VENUE'S OWN NAME; empty = "any venue"
  uint32_t lapMs;
  uint16_t count;                     // how many REF_STEP_M points follow
  uint16_t crc;                       // over the points; 0 = not given (older)
  float    sector[SECTOR_COUNT - 1];  // boundaries, metres into the lap
};

// Both are served on the next telemetry tick, not inside lapComplete() or
// trackDetected(). The crossing is the worst moment to block: the card can hold
// up the loop for 0.1 s, at the one point where the timing matters most.
bool bestSavePending = false;
bool refLoadPending = false;

// Whose reference refBest[] holds, by name, or "" for "any". It is only compared
// against where that is the venue - see bestHere(): the profile is indexed by
// distance into the lap, so elsewhere it would give a confident delta against a
// lap that never happened.
char bestTrackName[20] = "";

// Directory and file for a venue's reference, "" = the one for any venue. False
// if the card has no such venue.
static bool refWhere(const char* name, const char** dir, char* file) {
  if (!*name) {
    *dir = DIR_CONFIG;
    strcpy(file, BEST_FILE);
    return true;
  }
  const uint8_t at = trackIndexOf(name);
  if (at >= trackSlotN) return false;
  const size_t n = strlen(trackSlot[at].file);
  if (n < 5 || n > 12) return false;                   // "X.TRK" to 8.3
  *dir = DIR_TRACKS;
  strcpy(file, trackSlot[at].file);
  strcpy(file + n - 4, REF_EXT);
  return true;
}

// Reads one file's header, and its points if `points` is given. `points` is only
// touched once the header has been found good. False if missing or damaged.
static bool refReadFile(const char* dir, const char* file, BestHeader* h,
                        uint16_t* points) {
  if (!sdReady && !sdBegin()) return false;
  char* path = sdFound(dir, file);
  if (!SD.exists(path)) return false;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  bool ok = f.read((uint8_t*)h, sizeof(*h)) == (int)sizeof(*h)
            && h->magic == BEST_MAGIC
            && h->count > 0 && h->count <= REF_MAX_POINTS
            && h->lapMs >= (uint32_t)(LAP_MIN_SECONDS * 1000.0f);
  if (ok && points) {
    const uint16_t n = (uint16_t)(h->count * sizeof(uint16_t));
    ok = f.read((uint8_t*)points, n) == (int)n
         && (h->crc == 0 || h->crc == crc16((const uint8_t*)points, n));
  }
  f.close();
  h->track[sizeof(h->track) - 1] = '\0';
  if (!ok) {
    Serial.print(file);
    Serial.println(F(" unreadable or not a reference - ignored"));
  }
  return ok;
}

// A venue's own reference, or "" for the any-venue one. The name inside must
// agree: a file copied from the other direction must not be used for this one.
static bool refRead(const char* name, BestHeader* h, uint16_t* points) {
  const char* dir;
  char file[13];
  if (!refWhere(name, &dir, file) || !refReadFile(dir, file, h, nullptr)) return false;
  if (strcasecmp(h->track, name) != 0) {
    if (*name) {
      Serial.print(file);
      Serial.print(F(" is for "));
      Serial.print(h->track[0] ? h->track : "any venue");
      Serial.println(F(" - ignored"));
    }
    return false;
  }
  return !points || refReadFile(dir, file, h, points);
}

static bool refWrite(const char* name, uint32_t lapMs, const uint16_t* points,
                     uint16_t count, const float* sec) {
  const char* dir;
  char file[13];
  if (!count || !lapMs || !refWhere(name, &dir, file)) return false;
  if (!sdReady && !sdBegin()) return false;
  File f = sdCreate(dir, file);
  if (!f) return false;
  const uint16_t n = (uint16_t)(count * sizeof(uint16_t));
  BestHeader h;
  memset(&h, 0, sizeof(h));            // h.track must be NUL-padded, not junk
  h.magic = BEST_MAGIC;
  strncpy(h.track, name, sizeof(h.track) - 1);
  h.lapMs = lapMs;
  h.count = count;
  h.crc = crc16((const uint8_t*)points, n);
  for (uint8_t i = 0; i < SECTOR_COUNT - 1; i++) h.sector[i] = sec[i];
  bool ok = f.write((const uint8_t*)&h, sizeof(h)) == sizeof(h);
  ok = ok && f.write((const uint8_t*)points, n) == n;
  f.close();
  return ok;
}

// No reference in RAM. The files are untouched.
static void refDrop(void) {
  bestLapMs = 0;
  refValid = false;
  refBestCount = 0;
  bestTrackName[0] = '\0';
}

// Takes up what refRead() has just put in refBest[].
static void refAdopt(const BestHeader* h) {
  bestLapMs = h->lapMs;
  refBestCount = h->count;
  refValid = true;
  memcpy(bestTrackName, h->track, sizeof(bestTrackName));
  // The venue's own file decides the sectors; these only fill in for one that
  // names none.
  const uint8_t at = trackIndexOf(bestTrackName);
  const bool given = at < trackSlotN && trackSlot[at].secBound[0] > 0.0f;
  if (!given && isfinite(h->sector[0]) && isfinite(h->sector[1])
      && h->sector[0] > 0.0f && h->sector[1] > h->sector[0]
      && (sectorBound[0] != h->sector[0] || sectorBound[1] != h->sector[1])) {
    sectorBound[0] = h->sector[0];
    sectorBound[1] = h->sector[1];
    sectorReset();
  }
}

// Writes the reference in RAM to its venue's file if that is still owed.
static void refFlush(void) {
  if (!bestSavePending) return;
  bestSavePending = false;
  // SEC asks for a save too, and may come before there is a reference.
  if (refBestCount == 0 || bestLapMs == 0) {
    Serial.println(F("sectors noted; nothing to save until a reference lap exists"));
    return;
  }
  const bool ok = refWrite(bestTrackName, bestLapMs, refBest, refBestCount, sectorBound);
  Serial.print(F("reference lap for "));
  Serial.print(bestTrackName[0] ? bestTrackName : "ANY venue");
  Serial.println(ok ? F(" saved") : F(" save FAILED"));
}

// Tells the pit about a reference: "!BEST,<s>,<locked|auto>,<venue|any|none>,<points>"
static void bestLine(uint32_t lapMs, const char* name, uint16_t count) {
  Serial1.print(F("!BEST,"));
  Serial1.print(lapMs / 1000.0, 3);
  Serial1.print(refLocked ? F(",locked") : F(",auto"));
  Serial1.print(',');
  Serial1.print((!lapMs || !count) ? "none" : (*name ? name : "any"));
  Serial1.print(',');
  Serial1.println(count);
}

static void bestReport(void) { bestLine(bestLapMs, bestTrackName, refBestCount); }

// Saves what is owed, then loads the detected venue's reference. Its own first,
// then one for any venue, else none.
static void refService(void) {
  refFlush();
  if (!refLoadPending) return;
  refLoadPending = false;
  if (trackId >= trackSlotN) return;
  // Already held: uploaded, or driven, since it was last on the card.
  if (refValid && bestTrackName[0] && bestHere()) return;
  BestHeader h;
  const bool any = refValid && !bestTrackName[0];
  if (refRead(trackName(trackId), &h, nullptr)) {
    refDrop();                         // the read goes over what was held
    if (refRead(trackName(trackId), &h, refBest)) refAdopt(&h);
  }
  if (!refValid || !(any || bestHere())) {
    refDrop();
    if (refRead("", &h, refBest)) refAdopt(&h);
  }
  Serial.print(F("reference lap for "));
  Serial.print(trackName(trackId));
  if (refValid) {
    Serial.print(F(": "));
    Serial.print(bestLapMs / 1000.0f, 3);
    Serial.println(bestTrackName[0] ? F(" s") : F(" s, the one for ANY venue"));
  } else {
    Serial.println(F(": none yet"));
  }
  bestReport();
}

// Deletes the reference of the venue the car is at, or the one held if it is at
// none. Other venues keep theirs.
static void refClear(void) {
  char name[20];
  strncpy(name, trackId < trackSlotN ? trackName(trackId) : bestTrackName, sizeof(name));
  name[sizeof(name) - 1] = '\0';
  const bool any = refValid && !bestTrackName[0];
  bestSavePending = false;
  refLoadPending = false;
  refDrop();
  if (!sdReady && !sdBegin()) return;
  const char* dir;
  char file[13];
  if (name[0] && refWhere(name, &dir, file)) sdForget(dir, file);
  // BEST.DAT too if it was in use, or refBoot() would bring this one back from it.
  BestHeader h;
  if (refReadFile(DIR_CONFIG, BEST_FILE, &h, nullptr)
      && (h.track[0] ? strcasecmp(h.track, name) == 0 : any))
    sdForget(DIR_CONFIG, BEST_FILE);
}

// At boot. An any-venue reference is held until a venue is known. A BEST.DAT from
// before references were per venue is copied to its venue's file, once: a file
// already there is newer. trackId is NOT set from it: the first crossing would
// then complete a lap timed from power-on instead of starting one.
static void refBoot(void) {
  BestHeader h;
  if (refReadFile(DIR_CONFIG, BEST_FILE, &h, refBest)) {
    const char* dir;
    char file[13];
    if (!h.track[0]) {
      refAdopt(&h);
      Serial.println(F("reference lap for ANY venue loaded from " BEST_FILE));
    } else if (!refWhere(h.track, &dir, file)) {
      Serial.print(F(BEST_FILE " is for "));
      Serial.print(h.track);
      Serial.println(F(", which this card has no venue file for"));
    } else if (!SD.exists(sdFound(dir, file))) {
      const bool ok = refWrite(h.track, h.lapMs, refBest, h.count, h.sector);
      Serial.print(F(BEST_FILE " copied to " DIR_TRACKS "/"));
      Serial.print(file);
      Serial.println(ok ? F("") : F(" FAILED"));
    }
  }
  if (!sdReady && !sdBegin()) return;
  Serial.print(F("Reference laps:"));
  uint8_t n = 0;
  for (uint8_t i = 0; i < trackSlotN; i++) {
    if (!refRead(trackName(i), &h, nullptr)) continue;
    Serial.print(' ');
    Serial.print(trackName(i));
    Serial.print(' ');
    Serial.print(h.lapMs / 1000.0f, 3);
    n++;
  }
  Serial.println(n ? F("") : F(" none"));
}

// ---- "REF": upload a reference lap from the ground station ----------------
// The GUI picks a lap out of a recorded log and sends its time-versus-distance
// profile here. Four rules, and the first is the one that makes it correct at
// all:
//
//  1. THE PC MUST MEASURE DISTANCE THE WAY THE CAR DOES. The reference is
//     indexed by lapDistM, and since 2026-10-06 that is CENTRELINE ARC LENGTH
//     wherever the venue has a map - so the GUI sends its own projection onto
//     the same centreline. Only where the car has no map does it integrate
//     ground speed, gated at LAP_MIN_SPEED_MPH, and the PC must then integrate
//     too (laptiming.integrated_distance). The two axes disagree by metres
//     over a lap: mixing them biases every delta by that difference, which is
//     the error the "both measured the same way" note on the lap engine warns
//     about. (This rule said the opposite until 2026-10-14; the car changed
//     axis in October and the comment did not.)
//  2. Every line is checksummed and acknowledged, as CAL is. A reference
//     corrupted in flight would produce a plausible delta against a lap that
//     never existed.
//  3. Each venue has its own (refService), so an upload replaces only that one's.
//  4. It is write-only. There is deliberately no command to read the profile
//     back, so the car cannot be asked to spend airtime re-sending 1.2 kB of
//     data the PC already has.
//
//   REF BEGIN <trackId> <lapMs> <count>   -> !REF,BEGIN,ok
//   REF <start> <v0> <v1> ...             -> !REF,<start>,ok
//   REF END                               -> !REF,END,<count>
//   REF CLEAR                             -> !REF,CLEAR,ok
//
// Values are centiseconds of elapsed time at each REF_STEP_M of lap distance,
// which is exactly what refBest[] holds.
static uint16_t refUpBuf[REF_MAX_POINTS];
static uint16_t refUpCount = 0;
static uint32_t refUpLapMs = 0;
static uint8_t  refUpTrack = TRACK_NONE;
static bool     refUpActive = false;

// The upload just received, to its venue's file.
static bool refUpWrite(const float* sec) {
  return refUpTrack < trackSlotN
         && refWrite(trackName(refUpTrack), refUpLapMs, refUpBuf, refUpCount, sec);
}

// The GUI sends the venue's sectors (SEC) straight after its reference. If that
// was for a venue the car is not at, they go in that file: applied here they
// would split this venue's laps in the wrong places. True if taken.
static bool refUpSectors(float b1, float b2) {
  const bool mine = refUpAwayMs != 0 && (int32_t)(millis() - refUpAwayMs) < 10000
                    && !refUpActive;
  refUpAwayMs = 0;
  if (!mine) return false;
  const float sec[SECTOR_COUNT - 1] = {b1, b2};
  if (!refUpWrite(sec)) {
    Serial1.println(F("!ERR,SEC could not write the file"));
    return true;
  }
  Serial1.print(F("!SEC,"));
  Serial1.print(b1, 1);
  Serial1.print(',');
  Serial1.println(b2, 1);
  return true;
}

static void handleRefCommand(const char* line) {
  const char* a = line + 3;                      // past "REF"
  while (*a == ' ') a++;

  char body[200];
  strncpy(body, a, sizeof(body) - 1);
  body[sizeof(body) - 1] = '\0';
  char* star = strrchr(body, '*');
  if (star && strlen(star) == 5) {
    *star = '\0';
    const uint16_t want = (uint16_t)strtoul(star + 1, nullptr, 16);
    const uint16_t got = crc16((const uint8_t*)body, (uint16_t)strlen(body));
    if (want != got) {
      Serial1.println(F("!ERR,REF checksum"));
      return;
    }
  }

  if (strncasecmp(body, "CLEAR", 5) == 0) {
    refUpActive = false;
    refClear();
    Serial1.println(F("!REF,CLEAR,ok"));
    return;
  }

  if (strncasecmp(body, "BEGIN", 5) == 0) {
    const char* p = body + 5;
    char* end = nullptr;
    const long trk = strtol(p, &end, 10);
    if (end == p) { Serial1.println(F("!ERR,REF BEGIN needs track lapMs count")); return; }
    p = end;
    const long ms = strtol(p, &end, 10);
    if (end == p) { Serial1.println(F("!ERR,REF BEGIN needs track lapMs count")); return; }
    p = end;
    const long n = strtol(p, &end, 10);
    if (end == p || n <= 0 || n > REF_MAX_POINTS) {
      Serial1.println(F("!ERR,REF BEGIN count out of range"));
      return;
    }
    if (ms < (long)(LAP_MIN_SECONDS * 1000.0f)) {
      Serial1.println(F("!ERR,REF BEGIN lap too short"));
      return;
    }
    // Bounded by trackSlots(), the live venue count. An id past it falls
    // through to TRACK_NONE, which means "compare against this reference at
    // every venue" - the one way the car ends up holding a reference that is
    // not for any particular track, and not something to arrive at by
    // accident. "TRACK <n>" has always bounded itself the same way.
    if (trk < 0 || trk == (long)TRACK_NONE) {
      // Deliberately untagged: "compare against this wherever you are". The
      // GUI sends 255 for it, so it must stay a legal thing to ask for.
      refUpTrack = TRACK_NONE;
    } else if (trk < (long)trackSlots()) {
      refUpTrack = (uint8_t)trk;
    } else {
      // Named a venue this car does not have. Silently falling back to
      // TRACK_NONE was the old behaviour and it is the wrong one: an id meant
      // for one venue would become a reference used at EVERY venue.
      Serial1.println(F("!ERR,REF BEGIN no such track"));
      return;
    }
    refUpLapMs = (uint32_t)ms;
    refUpCount = (uint16_t)n;
    memset(refUpBuf, 0, sizeof(refUpBuf));
    refUpActive = true;
    Serial1.println(F("!REF,BEGIN,ok"));
    return;
  }

  if (strncasecmp(body, "END", 3) == 0) {
    if (!refUpActive) { Serial1.println(F("!ERR,REF END without BEGIN")); return; }
    // Monotonicity is the one property a time-versus-distance profile cannot
    // be without: elapsed time only ever increases along a lap. A profile that
    // goes backwards would hand the driver a delta that improves while they
    // lose time, so reject it here rather than display it.
    for (uint16_t i = 1; i < refUpCount; i++) {
      if (refUpBuf[i] < refUpBuf[i - 1]) {
        Serial1.print(F("!ERR,REF not monotonic at "));
        Serial1.println(i);
        refUpActive = false;
        return;
      }
    }
    refUpActive = false;
    // For a venue the car is not at: straight to that venue's file. The
    // reference in use stays, and a card that will not take it is an error now,
    // while the sender is listening.
    if (refUpTrack != TRACK_NONE && trackId != TRACK_NONE && refUpTrack != trackId) {
      if (!refUpWrite(trackSlot[refUpTrack].secBound)) {
        Serial1.println(F("!ERR,REF END could not write the file"));
        return;
      }
      refUpAwayMs = millis() | 1UL;
    } else {
      refFlush();                      // an earlier upload's save may still wait
      refUpAwayMs = 0;
      memcpy(refBest, refUpBuf, sizeof(refBest));
      refBestCount = refUpCount;
      bestLapMs = refUpLapMs;
      refValid = true;
      // By name: the slot number was good in REF BEGIN, but does not last.
      strncpy(bestTrackName, refUpTrack == TRACK_NONE ? "" : trackName(refUpTrack),
              sizeof(bestTrackName));
      bestTrackName[sizeof(bestTrackName) - 1] = '\0';
      bestSavePending = true;          // persist it, off the critical path
    }
    Serial1.print(F("!REF,END,"));
    Serial1.println(refUpCount);
    Serial.print(F("reference lap uploaded: "));
    Serial.print(refUpLapMs / 1000.0f, 3);
    Serial.print(F(" s, "));
    Serial.print(refUpCount);
    Serial.print(F(" points, for "));
    Serial.println(refUpTrack == TRACK_NONE ? "ANY venue" : trackName(refUpTrack));
    return;
  }

  // "REF <start> <v..>" - a chunk of values.
  if (!refUpActive) {
    Serial1.println(F("!ERR,REF chunk without BEGIN"));
    return;
  }
  const char* p = body;
  char* end = nullptr;
  const long start = strtol(p, &end, 10);
  if (end == p || start < 0 || start >= refUpCount) {
    Serial1.println(F("!ERR,REF chunk index"));
    return;
  }
  p = end;
  uint16_t i = (uint16_t)start;
  uint16_t got = 0;
  while (i < refUpCount) {
    while (*p == ' ' || *p == ',') p++;
    if (!*p) break;
    const long v = strtol(p, &end, 10);
    if (end == p) break;
    refUpBuf[i++] = (v < 0) ? 0 : ((v > 65535) ? 65535 : (uint16_t)v);
    got++;
    p = end;
  }
  if (got == 0) {
    Serial1.println(F("!ERR,REF chunk empty"));
    return;
  }
  Serial1.print(F("!REF,"));
  Serial1.print(start);
  Serial1.println(F(",ok"));
}


/* ----= HUD Methods =--- */
#if HUD_ENABLED
// Is the HUD actually plugged in, and on which bus? begin() fires a long burst
// of I2C writes in initializeHUD231(), and this rig already has history with a
// stalled I2C bus, so probe for the first driver IC before committing.
//
// It must be on Wire1 (the pins silkscreened SDA1/SCL1). Pins 20/21 belong to
// the software I2C once the IMU is running, so a HUD there would time out on
// every write; it is still probed for, to say so rather than "not detected".
TwoWire* hudBus = nullptr;

// Frees the HUD's bus the way i2cBusRecover() does the MPU's: up to nine clocks
// and a STOP. True if both lines are then high. Leaves the pins as plain
// inputs; Wire1.begin() (also in myHUD.begin()) takes them back.
static bool hudBusFree() {
  pinMode(PIN_WIRE1_SDA, INPUT_PULLUP);
  pinMode(PIN_WIRE1_SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(PIN_WIRE1_SCL) == LOW) return false;    // nothing can be clocked
  if (digitalRead(PIN_WIRE1_SDA) == HIGH) return true;
  pinMode(PIN_WIRE1_SCL, OUTPUT);
  for (int i = 0; i < 9 && digitalRead(PIN_WIRE1_SDA) == LOW; i++) {
    digitalWrite(PIN_WIRE1_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_WIRE1_SCL, HIGH);
    delayMicroseconds(5);
  }
  // STOP: SDA low while SCL is low, then SCL up, then SDA up
  digitalWrite(PIN_WIRE1_SCL, LOW);
  delayMicroseconds(5);
  pinMode(PIN_WIRE1_SDA, OUTPUT);
  digitalWrite(PIN_WIRE1_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_WIRE1_SCL, HIGH);
  delayMicroseconds(5);
  pinMode(PIN_WIRE1_SDA, INPUT_PULLUP);
  pinMode(PIN_WIRE1_SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  return digitalRead(PIN_WIRE1_SDA) == HIGH && digitalRead(PIN_WIRE1_SCL) == HIGH;
}

static bool hudProbe() {
  hudBusFree();
  Wire1.begin();
  Wire1.beginTransmission(HUD_ADDR_PRIMARY);
  if (Wire1.endTransmission() == 0) {
    hudBus = &Wire1;
    return true;
  }
  Wire.beginTransmission(HUD_ADDR_PRIMARY);   // Wire is already up for the MPU
  if (Wire.endTransmission() == 0)
    Serial.println(F("HUD found on 20/21, which the IMU reads own - move it to SDA1/SCL1"));
  return false;
}

// Driver-facing display, refreshed from the 10Hz HUD loop.
//
//   flag icon   green  -> off
//               yellow -> on, steady
//               red    -> blinking at 2Hz
//   call icon   pit requested -> on, steady ("the pit wall wants you")
//   radar gun   pit requested -> blinking at 2Hz, as a pit-lane speed reminder
//
// Red has to blink because the icons are FIXED COLOUR: AdjustIconLevel()'s
// level is brightness (0-31), and which R/G/B subpixels an icon covers is set
// by the glass, so the flag cannot be tinted to match the real flag. Blink is
// the only way left to separate red from yellow.
//
// Every write is gated on a change. The library pushes bytes over I2C on each
// call, and at 10Hz three unconditional updates would be 30 pointless
// transfers a second on a bus shared with nothing else but still worth not
// loading.
/* ----= HUD segment layer =---
 *
 * Drives the display through AdjustIconLevel() alone - the library's only
 * register-level accessor - instead of its per-feature wrapper methods.
 *
 * Why: of the 231 icons on this glass, only 122 are reachable through any
 * named method. Every digit segment is locked behind the private DispNumber(),
 * which is why setRadarDistance() could not blank a field (it always prints
 * something in the last digit) and why nothing could write a free-form number.
 * The tables below are the library's own private data, copied out: a standard
 * 7-segment font and the icon number of each segment. That is data, not logic,
 * and with it every icon on the display is addressable.
 *
 * What is NOT reimplemented: AdjustIconLevel() itself, the 231-row IconData
 * table and the I2C transfer. That is ~2300 lines of 5-bit RGB bump packing
 * across multiple driver chips, and it corrupts nothing - its output is visible
 * on the glass. Replacing it would be risk without benefit.
 * Dropping the wrappers was the part that mattered.
 */
#define HUD_DIGIT_LEVEL 30      // IconData levels for every digit segment are 30

// Segment order is S0,S1,S2,S3,S4,S5,S6 to match the font bit order.
// The compass heading's two digits. Needed because setHeading() cannot blank
// the field - setHeading(0) writes a literal "0", and a delta of zero is a
// real reading that must not be confused with "no reference loaded". The
// hundreds "1" bar is icons 6 and 7, which the public S01_BAR(0) clears.
static const uint16_t HUD_S02[7] = { 10, 16, 14, 13, 12, 11, 15 };  // head 10s
static const uint16_t HUD_S03[7] = { 19, 25, 23, 22, 21, 20, 24 };  // head 1s
static const uint16_t HUD_S04[7] = { 33, 39, 37, 36, 35, 34, 38 };  // dest 100s
static const uint16_t HUD_S05[7] = { 41, 47, 45, 44, 43, 42, 46 };  // dest 10s
static const uint16_t HUD_S06[7] = { 49, 55, 53, 52, 51, 50, 54 };  // dest 1s
static const uint16_t HUD_S07[7] = { 59, 65, 63, 62, 61, 60, 64 };  // radar 100s
static const uint16_t HUD_S08[7] = { 66, 72, 70, 69, 68, 67, 71 };  // radar 10s
static const uint16_t HUD_S09[7] = { 73, 79, 77, 76, 75, 74, 78 };  // radar 1s
static const uint16_t HUD_S16[7] = { 216, 222, 220, 219, 218, 217, 221 }; // spd 10s
static const uint16_t HUD_S17[7] = { 223, 229, 227, 226, 225, 224, 228 }; // spd 1s
#define HUD_S15_BAR  215        // the speedometer's hundreds "1"
// The two decimal points of the destination field. Not exposed by any library
// method - setDestinationDistance()'s `Mode` argument only suppresses leading
// zeros - so they were found in the icon table: every digit segment is three
// bumps, and icons 40 and 48 are SINGLE-bump icons sitting exactly between the
// digit groups. 40 reads "8.88", 48 reads "88.8".
#define HUD_DP_HUNDREDS 40
#define HUD_DP_TENS     48
#define HUD_ICON_K01  56        // the destination field's unit letters
#define HUD_ICON_M01  57
#define HUD_ICON_H01  58

// The speedometer's unit legend cannot show "mph".
//
// It is a single icon (230) covering 33 LED bumps, and it behaves as
// all-or-nothing: lighting the full bump range 350..382 shows "km/h", while
// ANY partial range shows nothing at all. Tested by sweeping the number of
// leading bumps left dark from 0 to 33 - the legend appeared only at 0. So the
// glyphs are not separable by bump range, whatever those 33 bumps represent,
// and "m/h" is not obtainable.
//
// The legend is therefore left dark. The speedometer reads mph by convention;
// lighting "km/h" over an mph number would be worse than no label at all.

// Standard 7-segment font; index 10 is blank.
static const uint8_t HUD_FONT[11] = {
  0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x00
};

static void hudDigit(const uint16_t* seg, uint8_t glyph) {
  const uint8_t bits = HUD_FONT[glyph > 10 ? 10 : glyph];
  for (uint8_t i = 0; i < 7; i++) {
    myHUD.AdjustIconLevel(seg[i], (bits & (1 << i)) ? HUD_DIGIT_LEVEL : 0);
  }
}

// Three-digit field with leading-zero suppression. A NEGATIVE value blanks the
// whole field, which the library could not do: setRadarDistance(0) prints "0".
// Lap time as SS.T in the destination field: seconds within the minute, plus
// tenths, with the decimal point lit.
//
// Three digits is all this field has, so something has to go, and the minute is
// the right thing to drop - it is the one part of a lap time a driver already
// knows. A 1:16.9 lap reads "16.9".
//
// Note the middle digit is shown even when it is zero, unlike hudField3's
// leading-zero suppression: with a decimal point lit, a blank there turns
// "0.4" into ".4", which reads as four tenths of nothing.
static void hudLapTime(uint32_t ms) {
  if (ms == 0) {
    // No lap completed yet. Blank, rather than a confident "0.0" that a driver
    // glancing down would read as a real time.
    hudDigit(HUD_S04, 10);
    hudDigit(HUD_S05, 10);
    hudDigit(HUD_S06, 10);
    myHUD.AdjustIconLevel(HUD_DP_TENS, 0);
    return;
  }
  const uint32_t tenths = (ms + 50) / 100;        // round to the nearest tenth
  const uint8_t secs = (uint8_t)((tenths / 10) % 60);
  const uint8_t d10 = (uint8_t)(secs / 10);
  hudDigit(HUD_S04, d10 ? d10 : 10);
  hudDigit(HUD_S05, (uint8_t)(secs % 10));
  hudDigit(HUD_S06, (uint8_t)(tenths % 10));
  myHUD.AdjustIconLevel(HUD_DP_TENS, HUD_DIGIT_LEVEL);
}

static void hudField3(const uint16_t* hundreds, const uint16_t* tens,
                      const uint16_t* units, int value) {
  if (value < 0) {
    hudDigit(hundreds, 10);
    hudDigit(tens, 10);
    hudDigit(units, 10);
    return;
  }
  if (value > 999) value = 999;
  const uint8_t d100 = (uint8_t)(value / 100);
  const uint8_t d10 = (uint8_t)((value / 10) % 10);
  hudDigit(hundreds, d100 ? d100 : 10);
  hudDigit(tens, (d100 || d10) ? d10 : 10);
  hudDigit(units, (uint8_t)(value % 10));
}

// Speedometer: two digits plus a bar for the hundreds, so 0..199.
static void hudSpeed(int mph) {
  if (mph < 0) {
    myHUD.AdjustIconLevel(HUD_S15_BAR, 0);
    hudDigit(HUD_S16, 10);
    hudDigit(HUD_S17, 10);
    return;
  }
  if (mph > 199) mph = 199;
  myHUD.AdjustIconLevel(HUD_S15_BAR, mph >= 100 ? HUD_DIGIT_LEVEL : 0);
  const uint8_t d10 = (uint8_t)((mph / 10) % 10);
  hudDigit(HUD_S16, (mph >= 100 || d10) ? d10 : 10);
  hudDigit(HUD_S17, (uint8_t)(mph % 10));
}

// Blank the compass heading outright: both digits and the hundreds bar.
static void hudBlankHeading(void) {
  myHUD.S01_BAR(0);
  hudDigit(HUD_S02, 10);
  hudDigit(HUD_S03, 10);
}

// Blank the three radar-distance digits outright.
//
// setRadarDistance() cannot do this. Internally it calls DispNumber(table, 10)
// to clear a digit, but only for LEADING zeros - the last digit always gets
// BCDcode[0], so asking for 0 displays a literal "0" rather than nothing.
// DispNumber and the segment tables are private, and radarDetector() only
// drives icons 81-88 (the gun body and the meter bars), which is why the digits
// survived the gun being switched off.
//
// AdjustIconLevel() is public, and the digits are just icons: S07 = 59..65,
// S08 = 66..72, S09 = 73..79, seven segments each. Driving all of them to level
// 0 is the only way to get an empty field.
static void hudBlankRadarDigits() {
  hudField3(HUD_S07, HUD_S08, HUD_S09, -1);
}

// ---- "no motion please": the gyro-bias calibration, on the glass ----------
// The whole display lit means HOLD STILL, and the eight segments of the compass
// ring count the five seconds down. Two things make that worth the wiring:
//
//  * The window RESTARTS whenever the car moves (fuseCollectStill resets its
//    counter), so without an indication the driver has no way to know the clock
//    went back to zero - they would get out of the car believing it calibrated.
//    The ring refilling says "you moved" more clearly than any words.
//  * It doubles as the segment self-test it replaced. Everything is lit for at
//    least HUD_CAL_MIN_MS, so a dead segment or a half-seated ribbon still
//    shows up at boot, and the driver is looking at the display anyway.
#endif  // HUD_ENABLED
#define HUD_CAL_MIN_MS   2000    // never a flash, even if the bias lands early
#define HUD_CAL_MAX_MS  30000    // moving at boot: give up and show real data

#if HUD_ENABLED
static bool     hudCalActive = false;
static uint32_t hudCalStartMs = 0;
static uint8_t  hudCalRingShown = 0xFF;

// First `lit` of the compass ring's eight segments. Driven through the
// library's CC1..CC8 rather than by icon number: the ring is icons 1, 3, ..., 8,
// ..., 30, which is not an arithmetic sequence, and guessing it wrong would
// light part of the compass arrows instead.
static void hudCC(uint8_t n, bool on) {
  switch (n) {
    case 1: myHUD.CC1(on); break;
    case 2: myHUD.CC2(on); break;
    case 3: myHUD.CC3(on); break;
    case 4: myHUD.CC4(on); break;
    case 5: myHUD.CC5(on); break;
    case 6: myHUD.CC6(on); break;
    case 7: myHUD.CC7(on); break;
    case 8: myHUD.CC8(on); break;
    default: break;
  }
}

static void hudRing(uint8_t lit) {
  for (uint8_t n = 1; n <= 8; n++) hudCC(n, lit >= n);
}

/* ---- delta to best, on the compass ---------------------------------------
 * The ring carries the SIGN and the magnitude band; the heading digits carry
 * the magnitude in whole seconds. Exactly ONE segment is lit, and it moves away
 * from north as the gap opens - clockwise when the driver is ahead of their
 * best, anticlockwise when behind. South stays dark as the divider, which is
 * what keeps "three segments round" unambiguous at a glance.
 *
 * Bands: under 0.5 s is north, then 0.5-2, 2-4, and 4 or more.
 *
 * The digits are WHOLE SECONDS because this field has no decimal point. Every
 * icon from 0 to 31 is accounted for by the library's own tables - the three
 * digits, the eight ring segments, the eight arrows and the leading "1" - so
 * unlike the destination field there is no spare single-bump icon to press into
 * service. Tenths would have to be shown as a bare "25", which reads as
 * twenty-five seconds. The ring supplies the resolution the digits cannot.
 */
#define HUD_DELTA_B1 0.5f
#define HUD_DELTA_B2 2.0f
#define HUD_DELTA_B3 4.0f

// Clockwise from north. CC1 is ASSUMED to be north, with the numbering running
// clockwise - the obvious convention, and the only one consistent with the
// display having exactly one north, one south and three segments a side.
//
// It is NOT established by anything the vendor supplied. The icon table's bump
// numbers are wiring order, not geometry: they interleave the ring segments with
// the compass arrows and the digit segments, and CC6 even precedes D06 where the
// first half runs the other way round. The "RING" command sweeps the segments
// one per second so this can be settled by looking at the glass, and this table
// is the only thing to change if the order turns out to differ.
static const uint8_t HUD_RING_CW[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
#define HUD_RING_SOUTH 4        // index into HUD_RING_CW; stays dark always

// Lights exactly one segment by its clockwise index, or none for idx < 0.
static void hudRingOne(int8_t idx) {
  for (uint8_t i = 0; i < 8; i++) hudCC(HUD_RING_CW[i], (int8_t)i == idx);
}

// Clockwise index for a delta in seconds. Positive delta = slower than best.
static int8_t hudDeltaIndex(float delta) {
  const float a = fabsf(delta);
  uint8_t band = 0;
  if (a >= HUD_DELTA_B3)      band = 3;
  else if (a >= HUD_DELTA_B2) band = 2;
  else if (a >= HUD_DELTA_B1) band = 1;
  if (band == 0) return 0;                       // north: on the pace
  // Ahead goes clockwise (1, 2, 3); behind goes anticlockwise (7, 6, 5). South
  // is index 4 and is never returned, by construction.
  return (delta < 0.0f) ? (int8_t)band : (int8_t)(8 - band);
}

#endif  // HUD_ENABLED

/* ---- the conditions behind the glass, shared with the phone channels ---- */

// Has the car driven off instead of holding still for the calibration?
//
// The test is INTEGRATED DISTANCE, not instantaneous speed. A speed
// threshold fires on a single spliced-NMEA sample - these logs have carried
// 3.4 million mph - and abandoning the calibration on one bad sample is
// precisely the mistake the no-motion gate itself had to be rebuilt to
// avoid. Measured: a 5 mph speed test aborted on a stationary bench.
// lapDistM comes from a slew-limited, speed-gated integral, so reaching
// 20 m takes real travel: two seconds at 20 mph, and unreachable parked.
static bool calDroveOff() { return lapDistM > 20.0f; }

// Eighths of the still window left, 8 = not started or just restarted.
//
// Counts what the DRIVER experiences, which is the elapsed five seconds - not
// the sample count, which closes earlier on a faster IMU. Whichever of the two
// is further from done wins, so it never reads "nearly there" while the other
// condition is still short.
static uint8_t calEighthsLeft() {
  if (fuseStillCount == 0) return 8;
  const uint32_t ms = millis() - fuseStillStartMs;
  const uint32_t msLeft = (ms >= FUSE_STILL_MS) ? 0 : (FUSE_STILL_MS - ms);
  const uint16_t nLeft = (fuseStillCount >= FUSE_STILL_SAMPLES)
                         ? 0
                         : (uint16_t)(FUSE_STILL_SAMPLES - fuseStillCount);
  const uint8_t byTime = (uint8_t)((msLeft * 8 + FUSE_STILL_MS - 1)
                                   / FUSE_STILL_MS);
  const uint8_t byCount = (uint8_t)((nLeft * 8 + FUSE_STILL_SAMPLES - 1)
                                    / FUSE_STILL_SAMPLES);
  return (byTime > byCount) ? byTime : byCount;
}

// calHold: the same phase and the same ways out as the HUD's, but without
// needing a HUD to be plugged in. Never 0 while the driver should hold still.
static uint8_t phoneCalHold() {
  static bool over = false;               // once over, over until a reboot
  static uint32_t startMs = millis();     // the first telemetry tick
  if (!over && (fuseBiasDone || calDroveOff()
                || millis() - startMs > HUD_CAL_MAX_MS)) over = true;
  if (over) return 0;
  const uint8_t left = calEighthsLeft();
  return left ? left : 1;
}

// Percent still to collect before the accelerometer is used, 0 = in use.
static uint8_t accelWaitPct() {
  if (fuseTriadReady || fuseTriadLock) return 0;
  uint32_t done = fuseTriadN;
  if (done > (uint32_t)TRIAD_MIN_N) done = (uint32_t)TRIAD_MIN_N;
  int togo = (int)(100UL - (done * 100UL) / (uint32_t)TRIAD_MIN_N);
  if (togo < 1) togo = 1;      // 0 would read as done; readiness also needs
  if (togo > 100) togo = 100;  // the gain, which this cannot show
  return (uint8_t)togo;
}

// Is there a delta to best worth showing?
//
// lapStartMs != 0 means a lap is actually RUNNING - the car has crossed the
// line, or the track was forced from the pit wall. Without that test a car
// sitting on the grid with a loaded reference shows a large and steadily
// growing "behind" figure, because lapElapsedS counts from power-on and the
// delta is measured against the reference at zero distance. True in a
// literal sense and useless to a driver who has not started yet.
static bool deltaIsLive() {
  return refValid && bestLapMs != 0 && refBestCount != 0
         && trackId != TRACK_NONE && lapStartMs != 0 && bestHere();
}

#if HUD_ENABLED
// What the glass shows now, so only changes are written. The seeds mean
// "unknown" and force a write.
static uint8_t  flagShown, callShown, radarShown, radarDistShown, speedShown;
static int16_t  lapShown;              // the compass digits; -1 = blank
static int8_t   hudDopplerShown, hudLettersShown, ringShown;
static uint32_t lapTimeShown;
static uint16_t lapNumShown;

static void hudForget() {
  flagShown = callShown = radarShown = radarDistShown = speedShown = 0xFF;
  lapShown = -2;
  hudDopplerShown = hudLettersShown = -1;
  ringShown = -2;
  lapTimeShown = 0xFFFFFFFF;
  lapNumShown = 0xFFFF;
}

/* ---- a HUD that stops answering ------------------------------------------
 * The library gives up on a write after 1 ms and then skips the rest
 * (myHUD.fault), so a loose wire cannot hold up loop(). Every HUD_RETRY_MS the
 * bus is freed and the display started again; it is then cleared a few icons
 * per tick and every field redrawn.
 */
#define HUD_RETRY_MS   5000
#define HUD_TICK_US    8000    // start no more writes after this long in a tick
#define HUD_ICONS      231
static uint16_t hudClearNext = HUD_ICONS;    // next icon to clear; HUD_ICONS = none

// True when the display can be written on this tick.
static bool hudAnswering() {
  static bool told = false;
  static uint32_t triedMs = 0;
  const uint32_t t0 = micros();
  if (myHUD.fault) {
    if (!told) {
      told = true;
      triedMs = millis();
      // Both lines idle high; one that stays at 0 is held low or not connected
      Serial.print(F("HUD: not answering, check its wiring - SDA1="));
      Serial.print(digitalRead(PIN_WIRE1_SDA));
      Serial.print(F(" SCL1="));
      Serial.print(digitalRead(PIN_WIRE1_SCL));
      Serial.println(F(" - trying again every 5 s"));
    }
    if (millis() - triedMs < HUD_RETRY_MS) return false;
    triedMs = millis();
    if (!hudBusFree()) return false;
    myHUD.begin(*hudBus);                    // clears the fault, about 15 ms
    if (myHUD.fault) return false;
    told = false;
    hudCalActive = false;                    // show data, not the hold-still pattern
    hudClearNext = 0;
    hudForget();
    Serial.println(F("HUD: answering again"));
    return false;
  }
  if (hudClearNext >= HUD_ICONS) return true;
  while (hudClearNext < HUD_ICONS && micros() - t0 < HUD_TICK_US)
    myHUD.AdjustIconLevel(hudClearNext++, 0);
  return false;
}

static void updateHud() {
  if (!hudReady || !hudAnswering()) return;
  const uint32_t hudT0 = micros();
  // Whatever has not been drawn when the time is up is drawn on the next tick
  #define HUD_TIME_UP() (micros() - hudT0 >= HUD_TICK_US)

  if (hudCalActive) {
    const uint32_t held = millis() - hudCalStartMs;
    const bool done = fuseBiasDone && held >= HUD_CAL_MIN_MS;
    // Driving away ABANDONS the indication. The window resets on any GPS
    // motion, so without this the display would stay fully lit - and therefore
    // useless - for up to HUD_CAL_MAX_MS while the car is moving, hiding the
    // speedometer and the flags at exactly the wrong moment. The driver has
    // decided not to wait; honour that and show them their data. The bias then
    // stays at the loaded prior, the same fallback as a timeout.
    const bool droveOff = calDroveOff();
    const bool gaveUp = droveOff || held > HUD_CAL_MAX_MS;
    if (!done && !gaveUp) {
      // Nothing else writes to the glass while this is up: a speed or lap
      // readout appearing under a fully lit display would just look like a
      // fault.
      const uint8_t lit = calEighthsLeft();
      if (lit != hudCalRingShown) {
        hudRing(lit);
        hudCalRingShown = lit;
      }
      return;
    }
    // Finished, one way or the other. Clear once and fall through, so the
    // normal fields are written on this same tick rather than after a blank
    // one. The "what is shown" caches below are still at their 0xFF seeds,
    // because nothing above has run yet, so every field gets written.
    hudCalActive = false;
    hudCalRingShown = 0xFF;
    myHUD.clearAll();
    hudBlankRadarDigits();           // clearAll leaves the numeric fields set
    Serial.println(done
        ? F("HUD: gyro bias captured - normal display")
        : (droveOff
            ? F("HUD: moving - gyro bias cal abandoned, showing data")
            : F("HUD: no 5 s still window within 30 s - showing data")));
  }

  const bool blink = ((millis() / 250UL) % 2UL) == 0UL;   // 250ms on/off = 2Hz

  uint8_t flagWanted = 0;
  if (raceFlag == FLAG_YELLOW_CMD)   flagWanted = 1;
  else if (raceFlag == FLAG_RED_CMD) flagWanted = blink ? 1 : 0;
  if (flagWanted != flagShown) {
    myHUD.flag(flagWanted);
    flagShown = flagWanted;
  }

  // setCallIcon(3) lights all three elements - outline, handset and "Call" -
  // which is the most visible of its four states.
  uint8_t callWanted = pitRequested ? 3 : 0;
  if (callWanted != callShown) {
    myHUD.setCallIcon(callWanted);
    callShown = callWanted;
  }

  // One trustworthy speed for everything below. gpsSpeedKnots is whatever the
  // last parse left behind, so without a fix it is either stale or the
  // receiver's unconstrained guess - see the speedometer note further down.
  float mphNow = 0.0f;
  if (gpsFixQual > 0 && gpsSpeedKnots > 0.0f) {
    mphNow = gpsSpeedKnots * KNOTS_TO_MPH;
    if (mphNow < HUD_SPEED_FLOOR_MPH) mphNow = 0.0f;
  }

  // Radar group carries the pit lane limit: the number under the gun icon, and
  // the gun itself solid while the driver is under the limit, flashing at 2 Hz
  // once over it. A speeding penalty is worth a shouting indicator.
  //
  // radarDetector(): 0 = off, 1 = gun only, 2-8 = gun plus distance meter. 8
  // is needed for the numeric field to be used at all, so "flashing" toggles
  // the whole radar group rather than the gun alone - the digits are driven by
  // setRadarDistance() but the group has to be lit for them to show.
  //
  // The distance units stay BLANK (0): the only other option this display
  // offers is "m", and labelling a speed in metres would be worse than no
  // label.
  uint8_t radarWanted = 0;
  // Defaults to 0, NOT to radarDistShown. Seeding it from the last written
  // value meant the digits were never rewritten when the pit call was
  // withdrawn: radarDetector(0) blanked the gun but the number stayed on
  // screen showing a limit that no longer applied.
  uint8_t radarDistWanted = 0;
  if (pitRequested && pitSpeedMph > 0) {
    radarDistWanted = pitSpeedMph;
    const bool over = mphNow > (float)pitSpeedMph;
    radarWanted = over ? (blink ? 8 : 0) : 8;
  } else if (pitRequested) {
    // Pit called with no limit set: gun only, flashing.
    radarWanted = blink ? 1 : 0;
  }
  // The pit limit NEVER blinks - only the gun does. The number has to stay
  // readable precisely when the driver is over the limit and glancing at it.
  if (radarDistWanted != radarDistShown) {
    hudField3(HUD_S07, HUD_S08, HUD_S09,
              radarDistWanted ? (int)radarDistWanted : -1);
    radarDistShown = radarDistWanted;
  }
  if (radarWanted != radarShown) {
    myHUD.radarDetector(radarWanted);
    radarShown = radarWanted;
  }

  if (HUD_TIME_UP()) return;
  // Speed in mph on the speedometer segments, and the lap number on the compass
  // heading segments. Both fields cap at 199 (S1_2_3_Limit / S15_16_17_Limit),
  // which is plenty for mph and wraps the lap count at 200.
  // Gated on gpsFixQual, which it was NOT before - and that is why the
  // speedometer flickered with no lock. gpsSpeedKnots is only overwritten when
  // a sentence carries a speed field, so with no fix it holds either the last
  // value from before the lock was lost or the receiver's unconstrained
  // estimate, and the display jittered through single-digit mph with the car
  // stationary.
  //
  // Also floored: even WITH a good fix, Doppler speed never reads exactly zero.
  // Measured on this receiver, parked with 9 satellites, it ranges to 2.87 mph
  // (p99 2.18). Showing a driver 2 mph while stopped is worse than showing 0,
  // so anything under the floor reads zero - the same 3 mph threshold the lap
  // engine uses for its distance integrator.
  uint8_t speedWanted = (uint8_t)(mphNow > 199.0f ? 199.0f : mphNow);
  if (speedWanted != speedShown) {
    hudSpeed((int)speedWanted);
    speedShown = speedWanted;
  }

  if (HUD_TIME_UP()) return;
  // Last lap time in the destination distance field, from the fused solution -
  // see lapEngine(). This replaced the gyro percent-of-full-scale readout that
  // supported the turntable calibration; that figure is still on the radio as
  // fusedRollRate/PitchRate/YawRate, so the procedure is not blocked by losing
  // the glass.
  //
  // Unit letters stay dark: the field offers only k, m and h (icons 56-58), and
  // none of those is a unit of time.
  //
  // UNLESS the filter is still on Doppler alone. Until the triad is solved
  // fusePredict() holds aLong at zero - see there for why - so the
  // accelerometer is contributing nothing, and that deserves to be on the
  // glass rather than only in the telemetry. The countdown is the percentage
  // of TRIAD_MIN_N still to collect, and it only moves while the car is above
  // 10 mph and actually accelerating or turning, so a number that sits still
  // is telling the driver to go and drive.
  //
  // k, m and h lit together: the field's only three letters, otherwise dark
  // for ever, which is what makes them free to mean "on Doppler".
  const uint8_t accelTogo = accelWaitPct();
  const bool hudAccelFused = accelTogo == 0;

  // THE DIGITS ARE THE LAP TIME'S, whenever there is one. Lap timing does not
  // wait for the triad - the crossing test runs on fuseFix(), which needs only
  // the first GPS fix, and lapCrossTime() interpolates the instant between the
  // two fixes either side of the line - so a real lap time must never be
  // covered by a progress number. The countdown only borrows the field while
  // it would otherwise be blank, which is before lap 1 and nowhere else.
  const bool showCountdown = (!hudAccelFused && lapTimeMs == 0);
  if (showCountdown) {
    const int togo = accelTogo;
    if ((int8_t)togo != hudDopplerShown) {
      hudField3(HUD_S04, HUD_S05, HUD_S06, togo);
      myHUD.AdjustIconLevel(HUD_DP_TENS, 0);   // a percentage, not a lap time
      hudDopplerShown = (int8_t)togo;
      lapTimeShown = 0xFFFFFFFF;               // force a redraw when it ends
    }
  } else if (lapTimeMs != lapTimeShown) {
    hudLapTime(lapTimeMs);
    lapTimeShown = lapTimeMs;
    hudDopplerShown = -1;
  }

  if (HUD_TIME_UP()) return;
  // THE LETTERS ARE THE STATUS, independently of what the digits carry. k, m
  // and h together are the only annunciator on this glass that is otherwise
  // permanently dark, so they are free to mean something: lit = the filter is
  // running on Doppler alone, dark = the accelerometer is in. Keeping them
  // separate from the digits is what lets a driver read their lap time and
  // still know the accelerometer has not arrived yet.
  const int8_t lettersWant = hudAccelFused ? 0 : 1;
  if (lettersWant != hudLettersShown) {
    const uint8_t lvl = lettersWant ? HUD_DIGIT_LEVEL : 0;
    myHUD.AdjustIconLevel(HUD_ICON_K01, lvl);
    myHUD.AdjustIconLevel(HUD_ICON_M01, lvl);
    myHUD.AdjustIconLevel(HUD_ICON_H01, lvl);
    hudLettersShown = lettersWant;
  }

  if (HUD_TIME_UP()) return;
  // Delta to best on the compass, falling back to the lap count before there
  // is a reference to compare against. The DARK RING is what distinguishes
  // them: a lit segment always means the number is a delta, so the two can
  // never be confused for one another.
  const bool deltaLive = deltaIsLive();
  int8_t ringWanted = -1;                        // -1 = ring dark
  int16_t headWanted = -1;                       // -1 = field blank
  if (deltaLive) {
    ringWanted = hudDeltaIndex(deltaBestS);
    float a = fabsf(deltaBestS);
    if (a > 199.0f) a = 199.0f;                  // the field's own limit
    headWanted = (int16_t)(a + 0.5f);
  }
  // No fallback to the lap count any more. The lap number has a field of its
  // own below the direction arrows, so the compass is free to mean one thing:
  // blank here says there is no reference to compare against at this venue,
  // which is a statement worth being able to read directly rather than
  // inferring from an unlit ring.
  if (ringWanted != ringShown) {
    hudRingOne(ringWanted);
    ringShown = ringWanted;
  }
  if (headWanted != lapShown) {
    if (headWanted < 0) hudBlankHeading();
    else myHUD.setHeading((uint8_t)headWanted);
    lapShown = headWanted;
  }

  if (HUD_TIME_UP()) return;
  // Lap number, in the turn-distance digits beneath the direction arrows.
  //
  // It needs a field of its own. The compass heading above shows it only when
  // there is no delta to show instead - so loading a reference lap, which is
  // when a driver most wants to know which lap they are on, took the lap
  // number off the glass.
  //
  // nav_Group(1) is deliberately not called: it lights icons 103-130 and
  // 155-181, which is every turn arrow at once. Driving the three digits on
  // their own leaves the arrows dark. Mode 1 suppresses leading zeros, so lap
  // 7 reads "7" and not "007", and the units are blanked because a lap number
  // is not a distance.
  const uint16_t lapNumWanted = (uint16_t)(lapCount % 1000);   // field max 999
  if (lapNumWanted != lapNumShown) {
    myHUD.setTurnDistance(lapNumWanted, 1);
    myHUD.turnDistanceUnits(0);
    lapNumShown = lapNumWanted;
  }
}

// Light every segment on the HUD and leave it lit.
//
// This used to block for HUD_SELFTEST_MS and then clear. It no longer clears
// itself: the lit display IS the "no motion please" indication for the gyro-bias
// calibration, and updateHud() takes it down when the bias is captured - see
// HUD_CAL_MIN_MS. So the segment test and the driver instruction are one phase
// rather than two consecutive full-brightness flashes with a flicker between
// them, and setup() no longer sits in a delay() while the display is up.
//
// The lit phase lasts at least five seconds in practice, since that is how much
// stillness the calibration needs, so it tests the segments for longer than the
// two it used to.
//
// Run once at boot so a dead segment, a half-seated ribbon or a display that is
// not talking at all is obvious before the car moves, rather than being
// discovered mid-session when a flag fails to appear. The values here are the
// "all segments on" cases documented in the demo block below - 9 for the
// compass groups, 3 for call and TPMS, 8 for the radar meter, and the maxima
// for each numeric field.
static void hudSelfTest() {
  if (!hudReady) return;

  myHUD.clearAll();

  // Compass
  myHUD.compassCircle(9);
  myHUD.compassArrows(9);
  myHUD.setHeading(188);

  // Radar
  myHUD.radarDetector(8);
  myHUD.setRadarDistance(888, 0);
  myHUD.radarDistanceUnits(1);

  // Flag and destination
  myHUD.flag(1);
  myHUD.setDestinationDistance(888, 2);
  myHUD.destinationDistanceUnits(3);
  myHUD.H01(1);
  // Both decimal points of the destination field. No library method lights
  // these, so without this the one the lap-time readout depends on would be
  // the only thing on the glass the self-test never checked.
  myHUD.AdjustIconLevel(HUD_DP_HUNDREDS, HUD_DIGIT_LEVEL);
  myHUD.AdjustIconLevel(HUD_DP_TENS, HUD_DIGIT_LEVEL);

  // Road / tunnel
  myHUD.leftTunnel(1);
  myHUD.middleTunnel(1);
  myHUD.rightTunnel(1);

  // Navigation
  myHUD.nav_Group(1);
  myHUD.setTurnDistance(888, 1);
  myHUD.turnDistanceUnits(2);

  // Call, TPMS, speedometer
  myHUD.setCallIcon(3);
  myHUD.tirePressureAlert(3);
  myHUD.setTirePressure(88, 1);
  myHUD.setSpeedometer(188);
  myHUD.speedometerUnits(1);

  // Hand over to updateHud(), which keeps this lit until the gyro bias has
  // been measured and then clears it.
  //
  // The glass no longer matches what updateHud() last drew: make its first
  // real update write every field.
  hudForget();
  hudCalActive = true;
  hudCalStartMs = millis();
  hudCalRingShown = 8;               // compassCircle(9) above lit all eight
  Serial.println(F("HUD: all segments lit - hold still for the gyro bias cal"));
}

#endif  // HUD_ENABLED

/* ----= Original HUD demo, kept for the icon reference =----
void updateHudDemo(){
  myHUD.clearAll(); // Clears all of the segments

  //************************* Compass Group ***********************
  myHUD.compassCircle(9); // 0 = All Off; 1-8 = All Off Except Selected; 9 = All On; 10-17 = All On Except Selected
  myHUD.compassArrows(9); // 0 = All Off; 1-8 = All Off Except Selected; 9 = All On; 10-17 = All On Except Selected
  myHUD.setHeading(188);  // Max 199

  //************************* Radar Detector Group ***********************
  myHUD.radarDetector(8); // 0 = No Radar Gun Icon; 1 = Radar Gun Only; 2-8 = Distance Meter
  myHUD.setRadarDistance(888,0); // Max 999    
  myHUD.radarDistanceUnits(1); // 0 = Blank; 1 = "m" 

  //************************ Destination/Waypoint Group ***********************
  myHUD.flag(1); // 0 = Blank; 1 = flag icon 
  myHUD.setDestinationDistance(888,2); // Max 999
  myHUD.destinationDistanceUnits(3); // 0 = Blank; 1 = "h"; 2 = "m"; 3 = "km"
  myHUD.H01(1); // 0 = Blank; 1 = "h"

  //************************ Exit Group *************************
  myHUD.leftTunnel(1); // 0 = Blank; 1 = Tunnel; Also try leftRoad();
  myHUD.middleTunnel(1); // 0 = Blank; 1 = Tunnel; Also try middleRoad();
  myHUD.rightTunnel(1); // 0 = Blank; 1 = Tunnel; Also try rightRoad();

  //************************* Navigation Group *************************
  myHUD.nav_Group(1); // 0 = Entire Nav Group Off; 1 = Entire Nav Group On
  myHUD.setTurnDistance(888,1); // Max 999
  myHUD.turnDistanceUnits(2); // 0 = Blank; 1 = "m"; 2 = "km"
  // Turn Groups:
  // nav_KeepLeft(1);
  // nav_TurnLeft(1);
  // nav_HardLeft(1);
  // nav_UTurnLeft(1);
  // nav_ContinueStraight(1);
  // nav_KeepRight(1);
  // nav_TurnRight(1);
  // nav_HardRight(1);
  // nav_UTurnRight(1);

  //************************* Call Group *************************
  myHUD.setCallIcon(3); // 0 = Blank; 1 = Outline; 2 = Outline + Phone Icon; 3 = All Segments

  //************************* TPMS Group *************************
  myHUD.tirePressureAlert(3); // 0 = Blank; 1 = "TPMS"; 2 = "TIRE"; 3 = All Segments
  myHUD.setTirePressure(88,1); // Max 99

  //************************* Speedometer Group *************************
  myHUD.setSpeedometer(188); // Max 199
  myHUD.speedometerUnits(1); // 0 = Blank; 1 = "km/h"
}*/

//void clearHud(){
//  myHUD.clearAll();
//}


/* ----= Stop and start logging, new session =--- */
static bool     logStopped = false;   // stopped on request, not by a fault
static uint16_t sessCount = 0;        // new sessions since power-on

// "LOG 0" and 'X' from the pit, "LOG 0" from the phone. Leaves the card safe to
// lose power; sensors, filters, telemetry and lap timing run on. A download is
// ended first: it holds the log paused, and ending it later would start the
// logging again.
static void logStop() {
  if (tlmPaused) sdEndTransfer();
  if (fillActive) fillEnd(F("cancelled"));
  if (sdReady) {
    logDrain();           // the queued lines belong in this file
    sdReady = false;      // stop the TLM loop writing BEFORE closing
    logFile.close();
    Serial.print(F("SD log closed ("));
    Serial.print(sdLogFileName);
    Serial.println(F(")"));
  }
  refFlush();                     // otherwise written on the next tick
  // The card may still be programming its last block (up to 250 ms by the spec).
  const uint32_t t0 = millis();
  while (SD.cardBusy() && millis() - t0 < 500) {}
  logStopped = true;
  Serial.println(F("logging stopped - safe to power off"));
}

// "LOG 1" from the pit or the phone: always a NEW file, unless already logging.
// Null on success, else why not. Opening a file holds up loop() for a moment.
static const __FlashStringHelper* logStart() {
  if (tlmPaused) sdEndTransfer();
  if (sdReady) return nullptr;
  if (!sdBegin()) return F("no card");
  if (!sdOpenNewLogFile()) return F("open failed");
  sdWriteFailures = 0;
  sdLastFlushMillis = millis();
  sdReady = true;
  logStopped = false;
  imuLastSampleMs = millis();     // loop() was held up, not the IMU
  Serial.print(F("SD logging started ("));
  Serial.print(sdLogFileName);
  Serial.println(F(")"));
  return nullptr;
}

// Tells the pit, in the words its LOG command always answered with.
static void logReport(const __FlashStringHelper* why) {
  if (sdReady) {
    Serial1.print(F("!LOG,1,"));
    Serial1.println(sdLogFileName);
  } else if (why) {
    Serial1.print(F("!LOG,0,"));
    Serial1.println(why);
  } else {
    Serial1.println(F("!LOG,0"));
  }
}

// From the phone (NEWSESSION): a new log file and fresh session bests. Keeps the
// reference lap, the lap number, the calibration and the filters' state.
static const __FlashStringHelper* newSession() {
  logStop();
  logStopped = false;             // if the start fails, that is a fault
  sessReset();
  const __FlashStringHelper* why = logStart();
  sessCount++;
  Serial.print(F("new session "));
  Serial.println(sessCount);
  return why;
}

/* ----= Ground-station Commands =--- */
// Dispatched from the Serial1 command reader in loop(). close()
// syncs the data, directory entry and FAT, and logStop() waits for the card to go
// idle, so once this acknowledges, power can be cut at any moment.
// Acknowledge on the radio link so the pit wall can show the car's actual
// state rather than assuming the command arrived. Deliberately NOT a '$' line,
// so the GUI's CSV parser ignores it and the MATLAB pipeline is unaffected.
//
// Carries the pit speed as well as the flag and pit state: the ground station
// echoes back what the CAR believes, so a limit that never arrived shows as
// un-acknowledged instead of silently looking applied.
static void sendCommandAck(char cmd) {
  Serial1.print(F("!ACK,"));
  Serial1.print(cmd);
  Serial1.print(F(",flag="));
  Serial1.print(raceFlag);
  Serial1.print(F(",pit="));
  Serial1.print(pitRequested ? 1 : 0);
  Serial1.print(F(",pitSpd="));
  Serial1.println(pitSpeedMph);

  Serial.print(F("cmd "));
  Serial.print(cmd);
  Serial.print(F(" -> flag="));
  Serial.print(raceFlag);
  Serial.print(F(" pit="));
  Serial.print(pitRequested ? 1 : 0);
  Serial.print(F(" pitSpd="));
  Serial.println(pitSpeedMph);
}

void handleSketchCommand(const char* line) {
  // Multi-character commands first: "LIST" and "GET <name>". Everything else is
  // a single-character race-control command.
  if (strncasecmp(line, "LAPS", 4) == 0) {
    handleLapsCommand();
    return;
  }
  if (strncasecmp(line, "SEC", 3) == 0 &&
      (line[3] == '\0' || line[3] == ' ')) {
    handleSecCommand(line);
    return;
  }
  if (strncasecmp(line, "TRK", 3) == 0 &&
      (line[3] == '\0' || line[3] == ' ' || line[3] == '?')) {
    handleTrkCommand(line);
    return;
  }
  if (strncasecmp(line, "REF", 3) == 0 &&
      (line[3] == '\0' || line[3] == ' ')) {
    handleRefCommand(line);
    return;
  }
  // Sweeps the compass ring one segment per second, so the clockwise order and
  // which segment is north can be read off the glass rather than assumed. See
  // HUD_RING_CW.
  if (strncasecmp(line, "RING", 4) == 0) {
#if !HUD_ENABLED
    // Still answered here: left to fall through, its R would be a red flag
    Serial1.println(F("!RING,no HUD in this build"));
#else
    Serial1.println(F("!RING,sweeping CC1..CC8, one per second"));
    for (uint8_t n = 1; n <= 8; n++) {
      for (uint8_t k = 1; k <= 8; k++) hudCC(k, k == n);
      Serial1.print(F("!RING,"));
      Serial1.println(n);
      Serial1.flush();
      delay(1000);
    }
    for (uint8_t k = 1; k <= 8; k++) hudCC(k, false);
#endif  // HUD_ENABLED
    Serial1.println(F("!RING,done"));
    return;
  }
  if (strncasecmp(line, "CAL", 3) == 0 &&
      (line[3] == '\0' || line[3] == ' ' || line[3] == '?')) {
    handleCalCommand(line);
    return;
  }
  if (strncasecmp(line, "LIST", 4) == 0) {
    const char* p = line + 4;
    while (*p == ' ') p++;
    sdListFiles(p);
    return;
  }
  // Refuse to touch the file currently being logged to - deleting or renaming
  // it out from under the open handle corrupts the card's FAT.
  if (strncasecmp(line, "DEL ", 4) == 0 || strncasecmp(line, "MKDIR ", 6) == 0 ||
      strncasecmp(line, "RMDIR ", 6) == 0 || strncasecmp(line, "REN ", 4) == 0 ||
      strncasecmp(line, "MV ", 3) == 0) {

    if (!sdReady && !sdBegin()) {
      Serial1.println(F("!ERR,no SD card"));
      return;
    }

    if (strncasecmp(line, "DEL ", 4) == 0) {
      const char* p = line + 4; while (*p == ' ') p++;
      if (sdReady && strcasecmp(p, sdLogFileName) == 0) {
        Serial1.println(F("!ERR,that file is being logged to"));
        return;
      }
      Serial1.println(SD.remove((char*)p) ? F("!OK,DEL") : F("!ERR,delete failed"));
      return;
    }
    if (strncasecmp(line, "MKDIR ", 6) == 0) {
      const char* p = line + 6; while (*p == ' ') p++;
      Serial1.println(SD.mkdir((char*)p) ? F("!OK,MKDIR") : F("!ERR,mkdir failed"));
      return;
    }
    if (strncasecmp(line, "RMDIR ", 6) == 0) {
      const char* p = line + 6; while (*p == ' ') p++;
      Serial1.println(SD.rmdir((char*)p) ? F("!OK,RMDIR") : F("!ERR,rmdir failed (not empty?)"));
      return;
    }
    // REN <old> <new> and MV <src> <dst> are the same operation here: SD paths
    // are absolute, so a "move" is just a rename to a different directory.
    const char* a = line + (strncasecmp(line, "MV ", 3) == 0 ? 3 : 4);
    while (*a == ' ') a++;
    char src[32];
    uint8_t i = 0;
    while (a[i] && a[i] != ' ' && i < sizeof(src) - 1) { src[i] = a[i]; i++; }
    src[i] = '\0';
    const char* dst = a + i;
    while (*dst == ' ') dst++;
    if (!*src || !*dst) {
      Serial1.println(F("!ERR,usage: REN <old> <new>"));
      return;
    }
    if (sdReady && strcasecmp(src, sdLogFileName) == 0) {
      Serial1.println(F("!ERR,that file is being logged to"));
      return;
    }
    if (SD.exists((char*)dst)) {
      Serial1.println(F("!ERR,destination exists"));
      return;
    }
    uint32_t tooBig = 0;
    if (sdCopyFile(src, dst, &tooBig)) {
      SD.remove((char*)src);
      Serial1.println(F("!OK,REN"));
    } else if (tooBig) {
      Serial1.print(F("!ERR,too big to rename ("));
      Serial1.print(tooBig);
      Serial1.print(F(" bytes, max "));
      Serial1.print((uint32_t)SD_COPY_MAX_BYTES);
      Serial1.println(F(") - use a card reader"));
    } else {
      SD.remove((char*)dst);          // clean up a partial copy
      Serial1.println(F("!ERR,rename failed"));
    }
    return;
  }
  if (strncasecmp(line, "GET ", 4) == 0) {
    const char* name = line + 4;
    while (*name == ' ') name++;
    sdSendFile(name);
    return;
  }
  if (strncasecmp(line, "BLK ", 4) == 0) {
    sdSendBlock((uint32_t)strtoul(line + 4, nullptr, 10));
    return;
  }
  if (strncasecmp(line, "SCHEMA", 6) == 0) {
    binSendSchemaTo(Serial1, RADIO_MASK);
    return;
  }
  // "FILL <from> <to> [stride]" re-sends stored frames in that sequence range,
  // every stride'th one (default: the live radio stride).
  if (strncasecmp(line, "FILL ", 5) == 0) {
    char* end;
    uint32_t a = (uint32_t)strtoul(line + 5, &end, 10);
    uint32_t b = (uint32_t)strtoul(end, &end, 10);
    uint32_t s = (uint32_t)strtoul(end, nullptr, 10);
    fillStart(a, b, (uint8_t)(s ? (s > 16 ? 16 : s) : radioStride));
    return;
  }
  // "FILLBPS <n>" sets the backfill byte budget; bare "FILLBPS" reports it.
  if (strncasecmp(line, "FILLBPS", 7) == 0) {
    uint32_t v = (uint32_t)strtoul(line + 7, nullptr, 10);
    if (v) fillBps = (uint16_t)(v < FILL_BPS_MIN ? FILL_BPS_MIN
                               : v > FILL_BPS_MAX ? FILL_BPS_MAX : v);
    Serial1.print(F("!FILLBPS,"));
    Serial1.println(fillBps);
    return;
  }
  // "SDCLK <hz>" sets the SD SPI clock for the next card start; bare "SDCLK"
  // reports it. Replies the requested and the real clock (84 MHz / divider).
  if (strncasecmp(line, "SDCLK", 5) == 0) {
    uint32_t hz = (uint32_t)strtoul(line + 5, nullptr, 10);
    if (hz) {
      if (hz < 400000UL) hz = 400000UL;
      if (hz > SD_SPI_HZ_MAX) hz = SD_SPI_HZ_MAX;
      sdSpiHz = hz;
    }
    const uint32_t div = (sdSpiHz >= F_CPU / 2) ? 2 : (F_CPU / (sdSpiHz + 1)) + 1;
    Serial1.print(F("!SDCLK,"));
    Serial1.print(sdSpiHz);
    Serial1.print(',');
    Serial1.print(F_CPU / div);
    Serial1.println(sdReady ? F(",restart logging to apply") : F(""));
    return;
  }
  // "RATE <hz>" sets the live radio rate: 40, 20, 10 or 5. Anything else is
  // refused with the current rate. Bare "RATE" reports it. SD logging stays
  // at 40 Hz whatever this says.
  if (strncasecmp(line, "RATE", 4) == 0) {
    uint32_t hz = (uint32_t)strtoul(line + 4, nullptr, 10);
    if (hz) {
      if (hz == 40 || hz == 20 || hz == 10 || hz == 5) {
        radioStride = (uint8_t)(TLM_HZ / hz);
        radioLink.prevValid = false;               // next frame is a keyframe
      } else {
        Serial1.println(F("!ERR,RATE must be 40, 20, 10 or 5"));
      }
    }
    Serial1.print(F("!RATE,"));
    Serial1.println(TLM_HZ / radioStride);
    return;
  }
  if (strncasecmp(line, "NOFILL", 6) == 0) {
    fillEnd(F("cancelled"));
    return;
  }
  if (strncasecmp(line, "DONE", 4) == 0) {
    sdEndTransfer();
    Serial1.println(F("!DONE"));
    return;
  }
  // "QUIET <ms>" mutes the live stream on the radio for up to RADIO_QUIET_MAX_MS
  // so the ground station can measure the band's own noise: an energy-detect
  // scan taken while the car is transmitting mostly measures the car. Logging
  // is untouched (unlike GET, which stops it), it expires by itself, and
  // "QUIET 0" ends it early. The reply goes out before the mute starts.
  if (strncasecmp(line, "QUIET", 5) == 0) {
    uint32_t ms = (uint32_t)strtoul(line + 5, nullptr, 10);
    if (ms > RADIO_QUIET_MAX_MS) ms = RADIO_QUIET_MAX_MS;
    radioQuietUntilMs = ms ? (millis() + ms) | 1UL : 0;  // 0 means "not muted"
    Serial1.print(F("!QUIET,"));
    Serial1.println(ms);
    return;
  }
  // Track selection. The car detects the venue and direction itself from the
  // first start/finish crossing, but the ground station can force it - useful
  // when two configurations share a line, or to start timing before the first
  // lap completes.
  if (strncasecmp(line, "TRACKS", 6) == 0) {
    const char* a = line + 6;
    while (*a == ' ') a++;
    if (strncasecmp(a, "LOAD", 4) == 0) {
      // Re-read /TRACKS. The only subcommand left of five: SAVE had nowhere
      // to write once TRACKS.TXT went, DEFAULTS had nothing to reset to once
      // the compiled table went, SET was a way to make the live table
      // disagree with the card, and FILE wrote a .TRK from a venue that had
      // just been read out of one.
      const uint8_t got = trackRescan();
      Serial1.print(F("!TRACKS,LOAD,"));
      Serial1.println(got);
      return;
    }
    for (uint8_t i = 0; i < trackSlots(); i++) {
      const TrackLine* t = trackLine(i);
      if (!t) continue;
      Serial1.print(F("!TRACKDEF,"));
      Serial1.print(i);
      Serial1.print(',');
      Serial1.print(t->name);
      Serial1.print(',');
      Serial1.print(t->lat, 6);
      Serial1.print(',');
      Serial1.print(t->lon, 6);
      Serial1.print(',');
      Serial1.print(t->headingDeg, 1);
      // The half-width, and whether a centreline backs this slot, are what the
      // Track Editor needs to draw the line and to say whether the delta will
      // be projected or integrated. It used to have to assume both.
      Serial1.print(',');
      Serial1.print(t->halfWidth, 1);
      Serial1.print(',');
      bool rv = false;
      const TrackMap* m = trackMapFor(i, &rv);
      Serial1.print(m ? 1 : 0);
      // Appended: the lap length, and where that centreline is. "card" means
      // the venue came from its own file and its points are the ones in SRAM;
      // "file" means the file is there but another venue is resident, so this
      // one integrates ground speed until the car arrives. Every parser reads
      // fields 1 and 2, so adding to the end is safe.
      Serial1.print(',');
      Serial1.print(m ? m->length : 0.0f, 1);
      Serial1.print(',');
      Serial1.println(trackSource(i));
      Serial1.flush();
    }
    Serial1.println(F("!ENDTRACKS"));
    return;
  }
  // Before "TRACK", because "TRACKS" is already taken and this is a different
  // answer to a different question: the names only, paced, for the dropdown
  // that overrides the detection.
  if (strncasecmp(line, "VENUES", 6) == 0) {
    const char* a = line + 6;
    while (*a == ' ') a++;
    const uint8_t n = trackSlots();
    if (*a >= '0' && *a <= '9') {
      // Repair: one named slot, now. A ground station that lost line 3 of a
      // listing should not have to pay for the whole listing again.
      const uint8_t i = (uint8_t)strtoul(a, nullptr, 10);
      if (i >= n) { Serial1.println(F("!ERR,no such venue")); return; }
      venueLine(i, n);
      return;
    }
    if (n == 0) {
      Serial1.println(F("!ENDVENUES,0"));
      return;
    }
    venueTxAt = 0;                     // asking again restarts the listing
    return;
  }
  if (strncasecmp(line, "TRACK", 5) == 0) {
    const char* a = line + 5;
    while (*a == ' ') a++;
    if (strncasecmp(a, "AUTO", 4) == 0) {
      refFlush();
      trackForced = false;
      trackId = TRACK_NONE;
      lapStateClear();
      refDrop();                       // its file stays, for the next detection
      refLoadPending = false;
    } else if (*a) {
      uint8_t n = (uint8_t)strtoul(a, nullptr, 10);
      if (n < trackSlots()) {
        trackId = n;
        trackForced = true;
        refLoadPending = true;
        lapStartMs = millis();
        lapFromLine = false;
        lapStateClear();                // begun mid-lap: counted, never a best
        sectorReset();
        lapDistM = 0.0f;
        refCurCount = 0;
        // Forcing a venue is a statement about where the car is, so its
        // centreline is wanted NOW rather than on the next fix. That matters
        // in the pit lane with no sky, and it is the only way to load one on
        // the bench - ctrkConsider() is driven by fixes and there are none.
        {
          const TrackLine* L = trackLine(n);
          if (L) ctrkConsider(L->lat, L->lon);
        }
      } else {
        Serial1.println(F("!ERR,no such track"));
        return;
      }
    }
    Serial1.print(F("!TRACK,"));
    if (trackId == TRACK_NONE) {
      Serial1.println(F("-1,auto"));
    } else {
      Serial1.print(trackId);
      Serial1.print(',');
      Serial1.print(trackName(trackId));
      Serial1.print(trackForced ? F(",forced") : F(",auto"));
      Serial1.println();
    }
    return;
  }
  // "BEST LOCK" pins the current reference lap; "BEST AUTO" lets any faster
  // lap take over. "BEST CLEAR" deletes it, for this venue only. All report the
  // reference in use, and so does a bare "BEST".
  if (strncasecmp(line, "BEST", 4) == 0) {
    const char* a = line + 4;
    while (*a == ' ') a++;
    if (strncasecmp(a, "LOCK", 4) == 0) refLocked = true;
    else if (strncasecmp(a, "AUTO", 4) == 0) refLocked = false;
    else if (strncasecmp(a, "CLEAR", 5) == 0) {
      refClear();
      refLocked = false;
    } else if (*a >= '0' && *a <= '9') {
      // "BEST <n>": what the card holds for one venue, whichever is in use.
      refFlush();
      const uint8_t n = (uint8_t)strtoul(a, nullptr, 10);
      if (n >= trackSlots()) { Serial1.println(F("!ERR,no such track")); return; }
      BestHeader h;
      const bool have = refRead(trackName(n), &h, nullptr);
      bestLine(have ? h.lapMs : 0, trackName(n), have ? h.count : 0);
      return;
    }
    bestReport();
    return;
  }
  // "PIT <mph>" raises the pit board AND carries the lane limit, so the two
  // always arrive together - a pit call with a stale speed from the previous
  // circuit is worse than no speed at all. The bare single-character 'P' still
  // works and leaves the limit untouched, and 'C' still withdraws the request.
  //
  // No false match against bare 'P': strncasecmp over 3 bytes compares the
  // terminator too, so "P" and "PIT" differ at the second byte.
  if (strncasecmp(line, "PIT", 3) == 0) {
    const char* a = line + 3;
    while (*a == ' ') a++;
    if (*a) {
      unsigned long v = strtoul(a, nullptr, 10);
      if (v > 99) v = 99;              // one byte, and no circuit limits higher
      pitSpeedMph = (uint8_t)v;
    }
    pitRequested = true;
    sendCommandAck('P');
    return;
  }

  // "LOG" reports the logging state; "LOG 1"/"LOG 0" start and stop it. Each
  // start opens a NEW file - sdOpenNewLogFile() takes the next unused
  // TLMnnn.CSV - so a session is never appended to an earlier one and a stint
  // is always its own file.
  if (strncasecmp(line, "LOG", 3) == 0) {
    const char* a = line + 3;
    while (*a == ' ') a++;
    if (*a == '1' || strncasecmp(a, "START", 5) == 0) {
      logReport(logStart());
      return;
    }
    if (*a == '0' || strncasecmp(a, "STOP", 4) == 0) {
      logStop();
      logReport(nullptr);
      return;
    }
    // bare "LOG": just report
    if (sdReady) {
      Serial1.print(F("!LOG,1,"));
      Serial1.println(sdLogFileName);
    } else {
      Serial1.println(F("!LOG,0"));
    }
    return;
  }

  // Upper-case so 'x' and 'X' (etc.) both work
  char cmd = line[0];
  if (cmd >= 'a' && cmd <= 'z') cmd -= 0x20;

  switch (cmd) {
    case FLAG_GREEN_CMD:
    case FLAG_YELLOW_CMD:
    case FLAG_RED_CMD:
      raceFlag = cmd;
      break;

    case PIT_SET_CMD:
      pitRequested = true;
      break;

    case PIT_CLEAR_CMD:
      pitRequested = false;
      break;

    case STOP_CMD:
      logStop();
      break;

    default:
      return;            // unknown command: no state change, no ack
  }

  sendCommandAck(cmd);
}

/* ----= Initialize  Methods =--- */
// Free RAM, as a low-water mark. setup() paints everything between the heap
// top and its own stack frame with 0xA5; the heap grows up into that from
// below and the stack down into it from above, so the run of paint still left
// above the heap top is the least free memory there has been since boot.
extern "C" char* _sbrk(int incr);
#define RAM_PAINT 0xA5
static void ramPaint() {
  char here;
  for (char* p = _sbrk(0) + 16; p < &here - 256; p++) *p = (char)RAM_PAINT;
}
static uint32_t ramFreeMin() {
  char here;
  char* p = _sbrk(0) + 16;
  char* q = p;
  while (q < &here && *q == (char)RAM_PAINT) q++;
  return (uint32_t)(q - p);
}

void setup() {
  ramPaint();
  Serial.begin(115200);    // USB programming port: diagnostics only
  Serial1.begin(TLM_BAUD); // XBee -> RF -> PC XBee -> gui/telemetry_gui.py
#if TLM_MIRROR3
  // D14/D15 -> ESP32 -> Bluetooth SPP -> phone. Its commands: handlePhoneCommand().
  Serial3.begin(TLM_MIRROR3_BAUD);
#endif
  Serial2.begin(115200); // GPS Comm
  Serial2.setTimeout(10); // milliseconds

  // GPS-disciplined clock: latch micros() on every 1PPS rising edge
  pinMode(GPS_PPS_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(GPS_PPS_PIN), gpsPpsRise, RISING);

  if (i2cBusRecover()) {
    Serial.println(F("I2C bus was wedged (SDA held low) - recovered"));
  }
  Wire.begin();
  // Wire carries configuration only; the clock survives recovery's begin().
  Wire.setClock(IMU_I2C_HZ);

  // Put the MPU into a known state rather than inheriting whatever survived a
  // soft reset; initialize() alone does not reset the device.
  mpu.reset();
  delay(100);

#if HUD_ENABLED
  // Driver HUD on Wire1 (70/71). Optional: if it isn't plugged in we say so and
  // carry on, rather than letting initializeHUD231() hammer a bus with nothing
  // on it during boot.
  hudReady = hudProbe();
  if (hudReady) {
    myHUD.begin(*hudBus);
    myHUD.clearAll();
    Serial.println(F("HUD ready on Wire1 (SDA1/SCL1) at 0x30/0x31"));
    Serial.println(F("HUD self-test: all segments on..."));
    hudSelfTest();
    Serial.println(F("HUD self-test done"));
  } else {
    Serial.println(F("No HUD on Wire1 (0x30) - continuing without it"));
    // Keep looking: updateHud() retries a HUD in fault, which costs next to
    // nothing with none fitted, and a wire pushed home brings it back.
    hudBus = &Wire1;
    myHUD.fault = true;
    hudReady = true;
  }
#endif  // HUD_ENABLED

  // Initialize SD card logging; if the card is missing or init fails, keep
  // running without it (telemetry over radio shouldn't depend on the card).
  //
  // Logging autostarts on boot DELIBERATELY - do not "fix" this to wait for a
  // command. The car may be powered up without the pit wall connected, or the
  // radio link may not be established yet, and a session that quietly recorded
  // nothing because nobody pressed a button is the worst outcome available.
  // The GUI's start/stop button can still stop it, and the GUI asks "LOG" on
  // connect so it shows the autostarted file rather than assuming it is off.
  //
  // Every start - boot included - opens a NEW file via sdOpenNewLogFile(), so a
  // power cycle never appends to the previous session's log.
  Serial.println(F("Initializing SD card..."));
  if (sdBegin() && sdOpenNewLogFile()) {
    sdReady = true;
    sdLastFlushMillis = millis();
    Serial.print(F("SD logging to "));
    Serial.println(sdLogFileName);
  } else {
    sdReady = false;
    Serial.println(F("SD card init failed - continuing without logging"));
  }

  // Compiled defaults FIRST, then the card on top. That order is what makes a
  // missing, truncated or partly-edited CAL.TXT degrade to something sane
  // rather than to zeros - and a zeroed mount triad would read every
  // acceleration and every rate as exactly nothing, which looks far too much
  // like a car sitting still.
  // THE VENUE TABLE IS THE CARD'S /TRACKS DIRECTORY. Nothing is compiled in
  // and nothing is laid on top of it, so this is the whole of it. Only each
  // file's header is read here; the 19 kB of points waits until the car turns
  // out to be at that venue.
  {
    const uint8_t n = ctrkScan();
    Serial.print(F("Venues: "));
    Serial.print(n);
    Serial.println(F(" *" CTRK_EXT " in " DIR_TRACKS));
    if (!n) {
      // Loud, on both ports, and in as many words. There is no table to fall
      // back on any more, so no files means no venues means no lap times all
      // weekend - and the old failure mode was a compiled default quietly
      // timing laps against geometry nothing else agreed with, which is worse
      // than nothing because it looks like something.
      Serial.println(F("WARNING: NO VENUES ON THE CARD."));
      Serial.println(F("  Put the *" CTRK_EXT " files in " DIR_TRACKS
                       ", or upload one from the Track Editor."));
      Serial.println(F("  Until then the car logs and streams normally but"
                       " cannot time a lap."));
      Serial1.println(F("!WARN,novenues,0"));
    }
  }
  // Checked only once the table is final, and against each venue's own
  // centreline. A heading more than 90 degrees out cannot detect a single lap
  // and says nothing about it, so this is the only place it can be caught.
  trackHeadingCheck();
  refBoot();
  fuseCalDefaults();
  {
    const uint8_t n = calLoad();
    if (n) {
      Serial.print(F("Fusion calibration: "));
      Serial.print(n);
      Serial.println(F(" groups from " CAL_FILE));
    } else {
      Serial.println(F("Fusion calibration: compiled defaults (no " CAL_FILE ")"));
    }
  }

  // Motor Driver Setup
  pinMode(MOTOR_CTRL_PIN, OUTPUT); // set pin for controlling motor power
  pinMode(MOTOR_DIR_PIN, OUTPUT); // set pin for controlling motor direction

  // SAM3X Quadrature Setup
  REG_PIOB_PDR = mask_quad_A;     // activate peripheral function (disables all PIO functionality)
  REG_PIOB_ABSR |= mask_quad_A;   // choose peripheral option B
  REG_PIOB_PDR = mask_quad_B;     // activate peripheral function (disables all PIO functionality)
  REG_PIOB_ABSR |= mask_quad_B;   // choose peripheral option B
  REG_PMC_PCER0 = (1 << 27); // activate clock for TC0
  REG_TC0_CMR0 = 5; // select XC0 as clock source and set capture mode
  REG_TC0_BMR = (1 << 9) | (1 << 8) | (1 << 12) | (1 << 22); // activate quad enc & pos measure mode, 4 perif clock cycle filter
  REG_TC0_CCR0 = 5;   // activate peripheral functions for quad pins

  // initialize I2C devices
  Serial.println(F("Initializing I2C devices..."));
  mpu.initialize();

  // verify connection
  Serial.println(F("Testing device connections..."));
  Serial.println(mpu.testConnection() ? F("MPU9150 connection successful") : F("MPU9150 connection failed"));

  // Configure the IMU for direct register reads.
  Serial.println(F("Configuring IMU..."));
  mpu.setFullScaleGyroRange(IMU_GYRO_FS);
  mpu.setFullScaleAccelRange(IMU_ACCEL_FS);
  // DLPF 3 = 42 Hz gyro bandwidth on a 1 kHz internal rate. Wide enough for
  // anything a car does, narrow enough that 200 Hz sampling cannot alias.
  mpu.setDLPFMode(3);
  // 1000/(1+4) = 200 Hz output. Five samples per 40 Hz telemetry frame, so a
  // missed read costs nothing, and per-sample rotation at 60 deg/s is 0.3 deg -
  // well inside the small-angle propagation.
  mpu.setRate(4);
  mpu.setSleepEnabled(false);

  Serial.println(F("Re-pointing magnetometer to 0x0C..."));
  mpuRepointMagnetometer();

  // DATA_RDY interrupt, so samples are timestamped in an ISR.
  mpu.setIntEnabled(0x01);
  attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), imuDataReady, RISING);
  imuReady = true;

  Serial.print(F("IMU: gyro FS "));
  Serial.print(mpu.getFullScaleGyroRange());
  Serial.print(F(" ("));
  Serial.print(GYRO_LSB_PER_DPS, 1);
  Serial.print(F(" LSB/dps), accel FS "));
  Serial.print(mpu.getFullScaleAccelRange());
  // The CALIBRATED per-axis scales, not the datasheet number: printing 8192
  // when the filter is using 8257/8236/8238 would be a boot log that lies.
  Serial.print(F(" ("));
  Serial.print(1.0f / FUSE_ACCEL_X * FUSE_G0, 0);
  Serial.print('/');
  Serial.print(1.0f / FUSE_ACCEL_Y * FUSE_G0, 0);
  Serial.print('/');
  Serial.print(1.0f / FUSE_ACCEL_Z * FUSE_G0, 0);
  Serial.println(F(" LSB/g, measured per axis)"));

  // Set Main Loop frequency
  Timer3.attachInterrupt(freqFlag_main);
  Timer3.start(MAIN_LOOP_PERIOD); // microseconds

  // Set TLM freq
  Timer2.attachInterrupt(freqFlag_tlm);
  Timer2.start(TLM_LOOP_PERIOD); // microseconds

  // Set HUD freq
  // Drives updateHud() at 10Hz. This stayed commented out while the HUD code
  // was disabled; without it execute_hud is never set, so the display
  // initialises fine and then simply never gets written to.
  gpsRxTail = gpsRxHead;      // what piled up during setup is stale and cut short
  gpsRxDropped = 0;
  gpsLastOkMs = millis();     // silence counts from here

#if HUD_ENABLED
  Timer4.attachInterrupt(freqFlag_hud);
  Timer4.start(HUD_LOOP_PERIOD); // microseconds
#endif  // HUD_ENABLED

  // Set desired Full Scale Ranges. On the raw path these are already set
  // above, from IMU_GYRO_FS / IMU_ACCEL_FS, and must NOT be overwritten with
  // _250 here - that would saturate a 45 RPM turntable run and silently
  // contradict GYRO_LSB_PER_DPS.
  uint8_t accel_range;
  uint8_t gyro_range;
  mpu.setFullScaleAccelRange(IMU_ACCEL_FS);
  mpu.setFullScaleGyroRange(IMU_GYRO_FS);
  accel_range = mpu.getFullScaleAccelRange();
  gyro_range = mpu.getFullScaleGyroRange();
  Serial.print("Accel Full Scale Range: ");
  Serial.println(accel_range);
  Serial.print("Gyro Full Scale Range: ");
  Serial.println(gyro_range);
  // Configuration done through Wire; the run-time reads go in software.
  softI2cTake();
  Serial.println(F("IMU reads: software I2C on 20/21"));

  // configure LED for output
  pinMode(TX_LED_PIN, OUTPUT);

  /* Display all HUD Segments */
//  updateHud();

  /* Clear all HUD Segments */
//  delay(1);
//  clearHud();
//  delay(1);
}


/* ----= Phone command channel (Serial3) =--- */
// A SEPARATE dispatcher from handleSketchCommand(), not a second caller of it.
// Three reasons, all of which would be bugs rather than style:
//
//  1. handleSketchCommand() answers on Serial1 throughout - !ACK, !ERR, !FILES,
//     the SD block stream. A phone sending "GET <file>" would push a megabyte
//     over the radio to a ground station that never asked for it, while the
//     phone itself saw nothing.
//  2. Race control belongs to the pit wall. Whatever paired with the car last
//     should not be able to throw a red flag. (Stopping the logger was the pit's
//     alone too, until the project owner asked for it on the phone, 2026-12-25.)
//  3. The SD download protocol is stateful and single-client (tlmPaused,
//     xferWasLogging). Two command paths driving it would corrupt a transfer.
//
// To add a phone command later: add a branch here and answer on Serial3. Keep
// anything that mutates car state out of it unless that is explicitly wanted.
#if TLM_MIRROR3
// "!CAR,<state>,<sessions>,<log file>*<CRC>": state 0 = not logging, 1 = logging,
// 2 = stopped on request, safe to switch off. Once a second, and as the answer to
// LOG 0, LOG 1 and NEWSESSION, so the phone shows what the car did, not what it asked.
static void phoneCarState() {
  char line[56];
  snprintf(line, sizeof(line), "!CAR,%u,%u,%s",
           sdReady ? 1u : (logStopped ? 2u : 0u), (unsigned)sessCount,
           sdReady ? sdLogFileName : "");
  char crc[8];
  snprintf(crc, sizeof(crc), "*%04X",
           (unsigned)crc16((const uint8_t*)line, (uint16_t)strlen(line)));
  Serial3.print(line);
  Serial3.println(crc);
}
#endif

static void handlePhoneCommand(const char* line) {
  if (strncasecmp(line, "SCHEMA", 6) == 0) {
    binSendSchemaTo(Serial3, PHONE_MASK);
    return;
  }
#if TLM_MIRROR3
  // Whole words only: junk on the link must not stop the logger. The pit is told
  // in the lines it already understands.
  const bool stop = strcmp(line, "LOG 0") == 0;
  if (stop || strcmp(line, "LOG 1") == 0 || strcmp(line, "NEWSESSION") == 0) {
    const __FlashStringHelper* why = nullptr;
    if (stop) logStop();
    else why = (line[0] == 'N') ? newSession() : logStart();
    phoneCarState();
    logReport(why);
    return;
  }
#endif
  // Unrecognised lines are ignored in silence, as on the radio path: a freshly
  // paired SPP link can deliver junk, and it must not provoke a reply storm.
}

// Same framing rules the radio reader learned the hard way: accumulate to a
// \r or \n terminator, never dispatch a bare character early, resynchronise on
// an overlong line. 64 bytes is ample - the CAL matrices that forced the radio
// buffer to 200 are not on this path.
static void pollPhoneCommands() {
#if TLM_MIRROR3
  static char line[64];
  static uint8_t len = 0;
  while (Serial3.available() > 0) {
    char c = (char)Serial3.read();
    if (c == '\r' || c == '\n') {
      if (len) {
        line[len] = '\0';
        handlePhoneCommand(line);
        len = 0;
      }
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    } else {
      len = 0;          // overlong garbage: resynchronise
    }
  }
#endif
}


/* ----= Loop-stall probe =--- */
// The 40 Hz tick is a flag, not a counter: if loop() is held up for longer than
// 25 ms the missed ticks are simply lost, and seq carries on as if nothing
// happened while uptime jumps. STALL_T times one part of loop(), keeps the
// worst since the last heartbeat (printed there as worst=<part>:<us>), and
// prints a [stall] line on the USB port as soon as one part exceeds
// STALL_REPORT_US.
#define STALL_REPORT_US 50000UL
static const char* stallWorstName = "-";
static uint32_t stallWorstUs = 0;
static uint32_t stallCount = 0;      // parts over STALL_REPORT_US since boot
static void stallNote(const char* name, uint32_t us) {
  if (us > stallWorstUs) { stallWorstUs = us; stallWorstName = name; }
  if (us > STALL_REPORT_US) {
    stallCount++;
    Serial.print(F("[stall] "));
    Serial.print(name);
    Serial.print(' ');
    Serial.print(us / 1000);
    Serial.print(F(" ms at up="));
    Serial.print(millis());
    Serial.print(F(" ms seq="));
    Serial.println(tlmSeq);
  }
}
#define STALL_T(name, stmt) do { const uint32_t _t0 = micros(); stmt; \
  stallNote(name, micros() - _t0); } while (0)


// Says so when the GPS receiver goes silent, on USB and to the pit, and again
// every 5 s so a ground station that connects later also hears it. The last
// fix is withdrawn at the same time: it used to stay up as if it were current.
static void gpsLinkCheck() {
  static uint32_t toldMs = 0;
  // loop() itself was held up (a file rename takes seconds): nothing was read
  // in that time, so it says nothing about the receiver. Start counting again.
  static uint32_t lastCheckMs = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastCheckMs > 500 && !gpsSilent) gpsLastOkMs = nowMs;
  lastCheckMs = nowMs;
  const bool silent = millis() - gpsLastOkMs > GPS_SILENT_MS;
  const bool changed = silent != gpsSilent;
  gpsSilent = silent;
  if (silent) { gpsFixQual = 0; gpsNumSats = 0; }
  if (changed) {
    Serial.println(silent ? F("GPS: NO DATA from the receiver - check its power and wiring")
                          : F("GPS: receiver is sending again"));
  }
  if (!changed && !(silent && millis() - toldMs >= 5000)) return;
  if (tlmPaused || radioQuiet()) return;
  toldMs = millis();
  if (silent) {
    Serial1.print(F("!GPS,0,"));
    Serial1.println((millis() - gpsLastOkMs) / 1000);
  } else {
    Serial1.println(F("!GPS,1"));
  }
}

/* ----= Main Loop =--- */
void loop() {

  // Read Serial ports as fast as possible
  STALL_T("gpsRead", readGpsSerial());

  // Queued log lines onto the card, while it is idle
  STALL_T("sdPump", logPump(false));
  STALL_T("sdSync", logSync());

#if TLM_BINARY
  // Backfill frames as the UART has room (see fillTxOk).
  STALL_T("fill", fillPump());
#endif

  // Ground-station commands straight off the radio link: flags, pit board,
  // shutdown, and the SD commands LIST / GET <name>. Accumulated into a line so
  // commands can carry an argument; a bare single character still works because
  // it is dispatched on its terminator. handleSketchCommand() ignores anything
  // it doesn't recognise, so line noise on the link is harmless.
  // A client that disappears mid-transfer must not mute telemetry forever.
  if (tlmPaused && (millis() - xferLastMs) > 20000UL) {
    sdEndTransfer();
    Serial.println(F("transfer timed out - telemetry resumed"));
  }

  // 200, not 40. A CAL line carrying a 3x3 matrix is about 110 characters and
  // the longest is 166 in the worst case; at 40 every one of them was dropped
  // by the resynchronise branch below, SILENTLY - the car simply never
  // answered, which looks identical to a radio problem. The tell was that
  // "CAL LAT ..." worked at exactly 39 characters while "CAL FWD ..." at 41
  // did not.
  static char cmdLine[200];
  static uint16_t cmdLen = 0;
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen) {
        cmdLine[cmdLen] = '\0';
        STALL_T("radioCmd", handleSketchCommand(cmdLine));
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdLine) - 1) {
      cmdLine[cmdLen++] = c;
      // NOTE: do NOT dispatch single characters early here. An earlier version
      // fired as soon as one of "GYRPCX" arrived with nothing behind it, to
      // support clients that send a bare character. That silently broke "GET
      // <file>": the radio delivers data in packets, so the buffer is often
      // momentarily empty right after the 'G', which was then executed as a
      // green-flag command, leaving "ET <file>" to be parsed as garbage.
      // Every command now requires a \n or \r terminator.
    } else {
      cmdLen = 0;        // overlong garbage: resynchronise
    }
  }

  // Same, for the Bluetooth bridge. Its own buffer and its own dispatcher, so
  // the two command paths cannot interleave into one another's lines.
  STALL_T("phoneCmd", pollPhoneCommands());

  // Process GPS msg if a new one has arrived, this happens at GPS chip frequency
  const uint32_t gpsT0 = micros();
  if (newGpsData == true) {
    boolean msgHasUpdatedGpsLoc = false;
    newGpsData = false;

    // Drop a corrupt sentence rather than parse it. GPS values simply keep
    // their previous contents; telemetry, logging and the IMU carry on
    // untouched - they are independent of the GPS and are the reason this box
    // runs at 40Hz at all.
    const bool gpsOk = gpsChecksumValid(gpsMsg);
    if (!gpsOk) gpsBadChecksums++;
    if (gpsOk) {
    gpsLastOkMs = millis();

    // Split the sentence on commas (dropping the trailing "*checksum") into
    // an index-addressable field list, since $GPGGA/$GPRMC have a fixed field order.
    char* fields[16];
    uint8_t fieldCount = 0;
    char* cursor = gpsMsg;
    char* tok;
    while ((tok = gpsNextField(&cursor)) != nullptr && fieldCount < 16) {
      fields[fieldCount++] = tok;
    }

    if (fieldCount >= 10 && strcmp(fields[0], "$GPGGA") == 0) {
      gpsCopyField(gpsMsgType, sizeof(gpsMsgType), fields[0] + 1);
      gpsTime = strtof(fields[1], nullptr);
      gpsCopyField(gpsLatd, sizeof(gpsLatd), fields[2]); //.toFloat() / 100.0;
      gpsCopyField(gpsLatdDir, sizeof(gpsLatdDir), fields[3]);
      gpsCopyField(gpsLond, sizeof(gpsLond), fields[4]); //.toFloat() / 100.0;
      gpsCopyField(gpsLonDir, sizeof(gpsLonDir), fields[5]);
      gpsFixQual = (uint8_t)strtol(fields[6], nullptr, 10);
      gpsNumSats = (uint8_t)strtol(fields[7], nullptr, 10);
      gpsHDOP = strtof(fields[8], nullptr);
      gpsAlt = strtof(fields[9], nullptr);
      msgHasUpdatedGpsLoc = true;
    } else if (fieldCount >= 10 && strcmp(fields[0], "$GPRMC") == 0) {
      gpsCopyField(gpsMsgType, sizeof(gpsMsgType), fields[0] + 1);
      gpsTime = strtof(fields[1], nullptr);
      gpsCopyField(gpsLatd, sizeof(gpsLatd), fields[3]); //.toFloat() / 100.0;
      gpsCopyField(gpsLatdDir, sizeof(gpsLatdDir), fields[4]);
      gpsCopyField(gpsLond, sizeof(gpsLond), fields[5]); //.toFloat() / 100.0;
      gpsCopyField(gpsLonDir, sizeof(gpsLonDir), fields[6]);
      gpsSpeedKnots = strtof(fields[7], nullptr);
      gpsHeading = strtof(fields[8], nullptr);
      gpsCopyField(gpsDate, sizeof(gpsDate), fields[9]); //.toFloat();
      msgHasUpdatedGpsLoc = true;
    }

    // Pair the pending PPS edge (if any) with this sentence's UTC time to
    // (re-)anchor the GPS-disciplined clock used for IMU sample timestamps
    if (msgHasUpdatedGpsLoc == true) {
      gpsSyncClock(fields[1]);
      // Capture decimal degrees before the hemisphere letter is appended below
      gpsLatDeg = gpsNmeaToDegrees(gpsLatd, gpsLatdDir);
      gpsLonDeg = gpsNmeaToDegrees(gpsLond, gpsLonDir);
      // Correct the fusion filter from this fix FIRST, then run the lap
      // engine, which now reads the filter. The other order would time laps
      // against a solution that had not yet seen the fix it was standing on.
      //
      // Only on RMC: it is the sentence carrying position, Doppler speed and
      // course together, so the three are self-consistent. Pairing GGA
      // position with the previous RMC's speed would compare channels 50 ms
      // apart, which at 30 mph is two-thirds of a metre of pure fiction.
      if (strcmp(fields[0], "$GPRMC") == 0) {
        fuseUpdateGps(gpsLatDeg, gpsLonDeg, gpsSpeedKnots * KNOTS_TO_MPH,
                      gpsHeading, gpsAlt, gpsFixQual);
      }
      lapEngine();            // once per fix, not per telemetry frame
    }

    // Bit of post processing
    if (msgHasUpdatedGpsLoc == true) {
      size_t latdLen = strlen(gpsLatd);
      if (latdLen < sizeof(gpsLatd) - 1) {
        gpsLatd[latdLen] = (strcmp(gpsLatdDir, "S") == 0) ? 'S' : 'N';
        gpsLatd[latdLen + 1] = '\0';
      }

      size_t londLen = strlen(gpsLond);
      if (londLen < sizeof(gpsLond) - 1) {
        gpsLond[londLen] = (strcmp(gpsLonDir, "W") == 0) ? 'W' : 'E';
        gpsLond[londLen + 1] = '\0';
      }
    }

    // debug
    //      Serial.print(gpsMsg);
    //      Serial.println("end");
    //      transmitState = !transmitState;
    //      digitalWrite(TX_LED_PIN, transmitState);

    }   // end of the checksum-validated parse

    // clear the message buffer
    gpsMsg[0] = '\0';
  }
  stallNote("gpsParse", micros() - gpsT0);

  // Execute main loop, this does IMU, motor control
  const uint32_t mainT0 = micros();
  if (execute_main) {
    // Disable execute flag
    execute_main = false;

    // Calculate Motor Rotational Speed
    motorTime = micros(); // will overflow
    motorPos = REG_TC0_CV0; // will overflow
    delta_pos = int(motorPos - motorPos_Prev);
    delta_time = int(motorTime - motorTime_Prev);
    if ((abs(delta_time)) < 2 * MAIN_LOOP_PERIOD) { // handle when motorTime overflows
      motor_pps = float(delta_pos) / float(delta_time) * 1000000.0;
      motor_rpm = motor_pps / MOTOR_PPREV / MOTOR_GEAR_RATIO * 60;
    }
    motorPos_Prev = motorPos;
    motorTime_Prev = motorTime;

    // Accel and gyro straight from the sensor registers; magnetometer out of
    // EXT_SENS_DATA, where the aux-I2C master has placed AK8975 registers
    // 0x01..0x0A. With BYTE_SW cleared those arrive in the sensor's own
    // little-endian order:
    //   [0]=INFO [1]=ST1 [2]=HXL [3]=HXH [4]=HYL [5]=HYH [6]=HZL [7]=HZH
    if (imuReady && mpuInterrupt) {
      mpuInterrupt = false;
      uint32_t sampleMicros = mpuSampleMicros;   // when the sample was taken

      // One 14-byte burst for accel+temp+gyro, with the transfer length
      // CHECKED. getMotion6() returns void, so a failing bus is
      // indistinguishable from a stationary car - which is exactly how a wedge
      // stayed invisible.
      uint8_t m6[14];
      const int8_t got = imuReadRegs(MPU9150_RA_ACCEL_XOUT_H, 14, m6);
      const bool fresh = (got == 14);
      if (fresh) {
        if (imuFailCount) {          // a run of failures that cleared by itself
          imuGlitches++;
          Serial.print(F("[imu] glitch: "));
          Serial.print(imuFailCount);
          Serial.print(F(" failed reads, first got="));
          Serial.print(imuEpGot);
          Serial.print(F(" pins="));
          Serial.print(imuEpPins);
          Serial.print(F(", cleared after "));
          Serial.print(millis() - imuEpMs);
          Serial.println(F(" ms"));
          imuEpMs = 0;
        }
        imuFailCount = 0;
        imuLastSampleMs = millis();
        int16_t g[3];
        g[0] = (int16_t)((uint16_t)m6[8]  << 8 | m6[9]);
        g[1] = (int16_t)((uint16_t)m6[10] << 8 | m6[11]);
        g[2] = (int16_t)((uint16_t)m6[12] << 8 | m6[13]);
        // 16000 counts (65.5 LSB/dps, so ~240 deg/s) of change in one 5 ms
        // sample: through the 42 Hz DLPF no car motion does that, a flipped
        // high bit on a marginal bus does (16384 or 32768 counts).
        for (uint8_t k = 0; k < 3; k++)
          if (abs((int32_t)g[k] - ang_rate[k]) > 16000) { imuJumps++; break; }
        accel_lin[0] = (int16_t)((uint16_t)m6[0]  << 8 | m6[1]);
        accel_lin[1] = (int16_t)((uint16_t)m6[2]  << 8 | m6[3]);
        accel_lin[2] = (int16_t)((uint16_t)m6[4]  << 8 | m6[5]);
        // m6[6..7] is temperature, skipped
        ang_rate[0] = g[0];
        ang_rate[1] = g[1];
        ang_rate[2] = g[2];
      } else {
        imuReadErrs++;
        if (imuFailCount == 0) {
          imuEpMs = millis();
          imuEpGot = got;
          imuEpPins = i2cPins();
        }
        ++imuFailCount;
        // SDA still low once the read has given up, and again 20 us later:
        // the MPU is holding the bus, and no read can succeed until it is
        // clocked free. Do it now rather than after IMU_STALL_MS.
        bool held = !(i2cPins() & 1);
        if (held) { delayMicroseconds(20); held = !(i2cPins() & 1); }
        if (held) {
          imuRecoverCount++;
          imuEvent(F("held"));
        } else if (imuFailCount >= IMU_FAIL_LIMIT) {
          imuRecoverCount++;
          imuEvent(F("fail"));
        }
      }

      uint8_t ext[10];
      if (imuReadRegs(MPU9150_RA_EXT_SENS_DATA_00, 10, ext) == 10) {
        // ST1 bit 0 is DRDY and ST2 bit 2 is HOFL (overflow). The AK8975
        // datasheet requires checking DRDY: without it, reads land mid
        // conversion - or while SLV2 is re-arming CNTL - and return torn bytes.
        // That showed up as magX reaching 18687 counts when the part is 13-bit
        // signed and cannot exceed +-4096, so the value was impossible rather
        // than merely noisy. Hold the previous sample instead; the
        // magnetometer only refreshes at ~13 Hz anyway, so repeating one frame
        // costs nothing.
        const uint8_t st1 = ext[1];
        const uint8_t st2 = ext[8];
        if ((st1 & 0x01) && !(st2 & 0x04)) {
          int16_t mx = (int16_t)((uint16_t)ext[3] << 8 | ext[2]);
          int16_t my = (int16_t)((uint16_t)ext[5] << 8 | ext[4]);
          int16_t mz = (int16_t)((uint16_t)ext[7] << 8 | ext[6]);
          // 13-bit signed part: anything outside this is a torn read that
          // happened to pass the flags, so reject the whole sample rather than
          // let one axis through.
          if (mx > -4096 && mx < 4096 && my > -4096 && my < 4096 &&
              mz > -4096 && mz < 4096) {
            mag_vec[0] = mx;
            mag_vec[1] = my;
            mag_vec[2] = mz;
          }
        }
      } else if (imuReady) {
        // The magnetometer read can meet a held bus too; free it here rather
        // than losing the next inertial sample to it.
        bool held = !(i2cPins() & 1);
        if (held) { delayMicroseconds(20); held = !(i2cPins() & 1); }
        if (held) {
          imuRecoverCount++;
          imuEvent(F("held-mag"));
        }
      }
      imuSampleUtc = gpsDisciplinedUtc(sampleMicros);

      // Propagate the fusion filter on the SAMPLE clock. dt from the loop
      // period would be wrong whenever a loop runs late - and an EKF
      // integrating over the wrong interval is wrong in a way that looks like
      // sensor error, which is the hardest kind to find.
      //
      // Only on a sample actually read. A failed read used to propagate the
      // filter with the PREVIOUS sample as if it were new; skipping it lets the
      // next good sample cover the interval instead, with fresh data.
      if (fresh && fuseLastSampleMicros != 0) {
        const float dt = (float)(sampleMicros - fuseLastSampleMicros) * 1.0e-6f;
        fuseCollectStill(ang_rate, accel_lin);
        // Forward estimation runs after the still window has fixed UP, on the
        // same samples, and keeps refining for the whole session.
        {
          const uint32_t tnow = millis();
          if (fuseTriadVms) {
            const float tdt = (tnow - fuseTriadVms) / 1000.0f;
            fuseTriadAccumulate(tdt, ang_rate, accel_lin,
                                gpsSpeedKnots * KNOTS_TO_MPH * MPH_TO_MS_F);
          }
          fuseTriadVms = tnow;
        }
        fusePredict(dt, ang_rate, accel_lin);
        // AFTER the propagation, so it corrects the step just taken rather
        // than the previous one, and on every sample rather than every fix:
        // while parked the fix is the thing that has stopped arriving.
        fuseZeroSpeed();
      }
      if (fresh) fuseLastSampleMicros = sampleMicros;
    }

    // Stall watchdog. A wedge can also present as DATA_RDY simply stopping,
    // in which case the read block above never runs and nothing counts a
    // failure. Treat a silent IMU as a failure in its own right.
    if (imuReady && imuLastSampleMs && millis() - imuLastSampleMs > IMU_STALL_MS) {
      imuLastSampleMs = millis();
      imuRecoverCount++;
      imuEvent(F("silent"));
    }
    // A recovery that failed is tried again, at 1, 2, 4 ... 30 s, instead of
    // leaving the IMU off for the rest of the session.
    if (!imuReady && imuRetryAtMs && (int32_t)(millis() - imuRetryAtMs) >= 0) {
      imuRecoverCount++;
      imuEvent(F("retry"));
    }

    // Read Analog Channels
    analogMotorCmd_in = analogRead(MOTOR_CMD_IN);

    // Write PWM duty cycle
    analogWrite(MOTOR_CTRL_PIN, analogMotorCmd_in / 4); // analog read 0 to 1023, analogWrite 0 to 255

    // Save to flash file Sys
  } // end of main 100Hz loop
  stallNote("imuMain", micros() - mainT0);

  // Start Transmit Loop Frequency
  if (execute_tlm) {
    execute_tlm = false;

    // Snapshot the fused channels once, so the CSV line, the binary frame and
    // the HUD all report the same instant rather than three different ones.
    STALL_T("fuseOut", fuseOutputs());
    const uint32_t fmtT0 = micros();

    // Build Serial Message
    // The fused channels are APPENDED, after tlmSeq, so every column an
    // existing tool reads keeps its position. gui/telemetry_gui.py treats
    // anything past analogIn as optional, so older logs still parse and the
    // new ones simply read as absent there.
    //
    // Fused lat/lon are PLAIN SIGNED DECIMAL DEGREES, not the NMEA
    // DDMM.mmmm + hemisphere letter of the raw columns. That format has forced
    // manual pre-processing of every log this project has ever produced; there
    // is no reason to inflict it on a new column.
    // The LAP group is appended after the fused channels, for the same reason
    // they were: positions never move, so every existing tool keeps working.
    //
    // lapDist in particular was previously RADIO ONLY, which meant the live
    // tab could plot against the distance axis the car actually used while
    // Lap Analysis could not - it had to re-derive one. Logging it closes that
    // gap, so post-session analysis lines up with what the driver saw.
    snprintf(msg, TLM_MSG_LEN, \
             "$%s,%.3f,%.3f,%.3f,%s,%s,%0.1f,%0.1f,%0.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%lu" \
             ",%.7f,%.7f,%.1f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f" \
             ",%u,%d,%.1f,%.3f,%.3f,%.3f,%.3f", \
             gpsDate, gpsTime, imuSampleUtc, (float)millis() / 1000.0, gpsLatd, gpsLond, \
             gpsAlt, gpsSpeedKnots * KNOTS_TO_MPH, gpsHeading, \
             accel_lin[0], accel_lin[1], accel_lin[2], \
             ang_rate[0], ang_rate[1], ang_rate[2], \
             mag_vec[0], mag_vec[1], mag_vec[2], \
             REG_TC0_CV0, analogMotorCmd_in,
             gpsFixQual, gpsNumSats, tlmSeq,
             fusedLatDeg, fusedLonDeg, (double)fusedAltM, (double)fusedSpeedMph,
             (double)fusedAccelLong, (double)fusedAccelLat,
             (double)fusedRollRate, (double)fusedPitchRate,
             (double)fusedYawRate,
             (unsigned)lapCount,
             (trackId == TRACK_NONE) ? -1 : (int)trackId,
             (double)lapDistM, (double)lapElapsedS, (double)deltaBestS,
             (double)predictedLapS, (double)(bestLapMs / 1000.0f));
    tlmSeq++;

    // NMEA-style trailer: "*" then CRC16 over everything between '$' and '*'.
    // Same framing as the GPS sentences, so the ground station strips it the
    // same way, and a corrupted line is rejected instead of being plotted.
    {
      size_t len = strlen(msg);
      uint16_t c = crc16((const uint8_t*)msg + 1, (uint16_t)(len - 1));
      snprintf(msg + len, TLM_MSG_LEN - len, "*%04X", c);
    }
    stallNote("csvFormat", micros() - fmtT0);

    fillService();                     // backfill byte budget (ASCII: one line)
    STALL_T("venue", venueService());  // the venue names, one line per 4 ticks

    // Reference lap to or from the card: never at the crossing that asked for it.
    if (bestSavePending || refLoadPending) STALL_T("ref", refService());

#if TLM_BINARY
    // Pack this frame's channels into raw integers in schema order, then let
    // binSendFrame() decide which of them actually need to go on the wire.
    {
      uint32_t raw[BIN_CHANNEL_COUNT];
      memset(raw, 0, sizeof(raw));
      raw[0]  = (uint32_t)(gpsTime * 1000.0f);
      raw[1]  = (uint32_t)((imuSampleUtc > 0 ? imuSampleUtc : 0) * 1000.0f);
      raw[2]  = (uint32_t)(int32_t)(gpsLatDeg * 10000000.0);
      raw[3]  = (uint32_t)(int32_t)(gpsLonDeg * 10000000.0);
      raw[4]  = (uint32_t)(int16_t)gpsAlt;
      raw[5]  = (uint32_t)(uint16_t)(gpsSpeedKnots * KNOTS_TO_MPH * 100.0f);
      raw[6]  = (uint32_t)(uint16_t)(gpsHeading * 10.0f);
      raw[7]  = (uint32_t)(int16_t)accel_lin[0];
      raw[8]  = (uint32_t)(int16_t)accel_lin[1];
      raw[9]  = (uint32_t)(int16_t)accel_lin[2];
      raw[10] = (uint32_t)(int16_t)ang_rate[0];
      raw[11] = (uint32_t)(int16_t)ang_rate[1];
      raw[12] = (uint32_t)(int16_t)ang_rate[2];
      raw[13] = (uint32_t)(int16_t)mag_vec[0];
      raw[14] = (uint32_t)(int16_t)mag_vec[1];
      raw[15] = (uint32_t)(int16_t)mag_vec[2];
      raw[16] = (uint32_t)REG_TC0_CV0;
      raw[17] = (uint32_t)(uint16_t)analogMotorCmd_in;
      raw[18] = gpsFixQual;
      raw[19] = gpsNumSats;
      raw[20] = lapCount;
      raw[21] = (uint32_t)(uint8_t)raceFlag;
      raw[22] = pitRequested ? 1 : 0;
      // 23.. are the car-health channels: declared, not yet wired
      raw[31] = (trackId == TRACK_NONE) ? 255 : trackId;
      raw[32] = (uint32_t)(lapDistM * 10.0f);
      raw[33] = (uint32_t)(lapElapsedS * 1000.0f);
      raw[34] = (uint32_t)(int32_t)(deltaBestS * 1000.0f);
      raw[35] = (uint32_t)(predictedLapS * 1000.0f);
      raw[36] = bestLapMs;
      raw[37] = pitSpeedMph;
      raw[38] = (uint32_t)(int32_t)(fusedLatDeg * 10000000.0);
      raw[39] = (uint32_t)(int32_t)(fusedLonDeg * 10000000.0);
      raw[40] = (uint32_t)(int16_t)lrintf(fusedAltM * 10.0f);
      raw[41] = (uint32_t)(uint16_t)(fusedSpeedMph < 0.0f ? 0
                                     : fusedSpeedMph * 100.0f);
      raw[42] = (uint32_t)(int16_t)lrintf(fusedAccelLong * 500.0f);
      raw[43] = (uint32_t)(int16_t)lrintf(fusedAccelLat * 500.0f);
      raw[44] = (uint32_t)(int16_t)lrintf(fusedRollRate * 50.0f);
      raw[45] = (uint32_t)(int16_t)lrintf(fusedPitchRate * 50.0f);
      raw[46] = (uint32_t)(int16_t)lrintf(fusedYawRate * 50.0f);
      raw[47] = lapTimeMs;
      raw[48] = deltaIsLive() ? 1 : 0;
      raw[49] = phoneCalHold();
      raw[50] = accelWaitPct();
      // Only every radioStride'th tick goes on the radio (seq stays the
      // tick's own number, so a decimated stream still maps onto the log).
      // Every radio-stride tick also goes into the RAM ring, sent or not: a
      // frame the radio drops, or never sends during a QUIET, can be replayed.
      if ((tlmSeq % radioStride) == 0) {
        const uint32_t nowMs = millis();
        STALL_T("ringPut", ringPut(raw, tlmSeq, nowMs));
        if (!tlmPaused && !radioQuiet())
          STALL_T("binSend", binSendFrame(Serial1, radioLink, radioStride,
                                          raw, tlmSeq, nowMs));
      }
#if TLM_MIRROR3
      // The driver's display: not paused by a download or a radio QUIET, and
      // not slowed by RATE. Its own USART and TX ring (128 B, more than a
      // frame), so it does not wait for the radio's.
      if ((tlmSeq % PHONE_STRIDE) == 0)
        STALL_T("phone", binSendFrame(Serial3, phoneLink, PHONE_STRIDE,
                                      raw, tlmSeq, millis()));
      // The track's name once a second: the frames only carry its index.
      // Repeated, so a phone that joins late or drops out needs no request;
      // midway between two frames, so the TX ring has room for it.
      if ((tlmSeq % TLM_HZ) == PHONE_STRIDE / 2) {
        Serial3.print(F("!TRACK,"));
        Serial3.print(raw[31]);
        Serial3.print(',');
        Serial3.println(trackId == TRACK_NONE ? "" : trackName(trackId));
      }
      if ((tlmSeq % TLM_HZ) == 3 * PHONE_STRIDE + PHONE_STRIDE / 2) phoneCarState();
      // Also between frames, and its repeat half a second from the name's.
      if ((tlmSeq % PHONE_STRIDE) == PHONE_STRIDE / 2)
        STALL_T("phoneSect", phoneSectors((tlmSeq % TLM_HZ) == TLM_HZ / 2 + PHONE_STRIDE / 2));
#endif
    }
#endif

    // The CSV always goes to the SD card (see the logging block above): the
    // card is the complete, human-readable record and every existing tool
    // reads it. On the RADIO it is replaced by the binary frame, which carries
    // the same data in a third of the bytes - sending both would increase
    // traffic, not reduce it. Suppressed entirely while an SD file is being
    // streamed, so a download is not interleaved with live records.
#if !TLM_BINARY
    if (!tlmPaused) {
      Serial1.print(msg);
      Serial1.println();
    }
#endif

    // Log the same line to SD, if available: into the RAM queue, which
    // logPump() moves to the card while it is idle (see "Log queue"). Write
    // failures are counted there.
    if (sdReady) {
      // Index this frame's offset before queueing it, so a backfill can find
      // it. logPos is where the line will land in the file, queued or not.
      if ((tlmSeq % FILL_INDEX_STRIDE) == 0) fillIndexAdd(tlmSeq, logPos);
      logQueueLine(msg);
    }

    // blink LED to indicate activity
    transmitState = !transmitState;
    digitalWrite(TX_LED_PIN, transmitState);
  }

  // Diagnostic heartbeat on the USB port: reports the state that determines
  // whether IMU channels populate, so it can be inspected without needing to
  // catch a boot log.
  static uint32_t lastHeartbeat = 0;
  gpsLinkCheck();

  if (millis() - lastHeartbeat >= 2000) {
    lastHeartbeat = millis();
    Serial.print(F("[hb] up="));
    Serial.print(millis() / 1000);
    Serial.print(F("s imuReady="));
    Serial.print(imuReady ? 1 : 0);
    Serial.print(F(" imuRecov="));
    Serial.print(imuRecoverCount);
    Serial.print(F(" imuErr="));
    Serial.print(imuReadErrs);
    Serial.print(F(" imuRetry="));
    Serial.print(imuRetried);
    Serial.print(F(" imuGlitch="));
    Serial.print(imuGlitches);
    Serial.print(F(" imuJump="));
    Serial.print(imuJumps);
    Serial.print(F(" imuLight="));
    Serial.print(imuLightRecovers);
    Serial.print(F(" tlmSeq="));
    Serial.print(tlmSeq);
    Serial.print(F(" tlmPaused="));
    Serial.print(tlmPaused ? 1 : 0);
    Serial.print(F(" sdReady="));
    Serial.print(sdReady ? 1 : 0);
    Serial.print(F(" accel="));
    Serial.print(accel_lin[0]); Serial.print(',');
    Serial.print(accel_lin[1]); Serial.print(',');
    Serial.print(accel_lin[2]);
    Serial.print(F(" mag="));
    Serial.print(mag_vec[0]); Serial.print(',');
    Serial.print(mag_vec[1]); Serial.print(',');
    Serial.print(mag_vec[2]);
    Serial.print(F(" whoami=0x"));
    {
      // WHO_AM_I bits 6:1, as MPU9150::getDeviceID() reports it (0x34).
      uint8_t who = 0;
      if (imuReadRegs(MPU9150_RA_WHO_AM_I, 1, &who) == 1) Serial.print((who >> 1) & 0x3F, HEX);
      else Serial.print(F("--"));
    }
    Serial.print(F(" pps="));
    Serial.print(ppsCount);
    Serial.print(F(" ppsPin="));
    Serial.print(digitalRead(GPS_PPS_PIN));
    Serial.print(F(" clkSync="));
    Serial.print(gpsClockSynced ? 1 : 0);
    Serial.print(F(" date="));
    Serial.print(strlen(gpsDate) ? gpsDate : "(none)");
    Serial.print(F(" flag="));
    Serial.print(raceFlag);
    Serial.print(F(" pit="));
    Serial.print(pitRequested ? 1 : 0);
#if HUD_ENABLED
    Serial.print(F(" hud="));
    Serial.print(hudReady && !myHUD.fault ? 1 : 0);
    Serial.print(F(" hudFault="));
    Serial.print(myHUD.faults);
    Serial.print(F(" hudRefuse="));
    Serial.print(myHUD.refusals);
#endif  // HUD_ENABLED
    Serial.print(F(" lap="));
    Serial.print(lapCount);
    Serial.print(F(" lapMs="));
    Serial.print(lapTimeMs);
    Serial.print(F(" fix="));
    Serial.print(gpsFixQual);
    Serial.print(F(" sats="));
    Serial.print(gpsNumSats);
    Serial.print(F(" nmeaBad="));
    Serial.print(gpsBadChecksums);
    Serial.print(F(" gpsAgeMs="));
    Serial.print(millis() - gpsLastOkMs);
    Serial.print(F(" gpsDrop="));
    Serial.print(gpsRxDropped);
    Serial.print(F(" seq="));
    Serial.print(tlmSeq);
    // Fusion state on the heartbeat, for the same reason imuReady and sdReady
    // are here: a filter that has quietly run away looks identical to a healthy
    // one from the outside. fuseV against the GPS speed, and the gated count,
    // say immediately which it is.
    Serial.print(F(" fuseV="));
    Serial.print(fuseX[FX_V], 2);
    Serial.print(F(" fuseBA="));
    Serial.print(fuseX[FX_BA], 2);
    Serial.print(F(" fuseBGdps="));
    Serial.print(fuseX[FX_BG] / RAD_PER_DEG_F, 3);
    Serial.print(F(" fuseGate="));
    Serial.print(fuseGated);
    Serial.print('/');
    Serial.print(fuseConsecGated);
    Serial.print(F(" fuseDiv="));
    Serial.print(fuseDiverged);
    // Zero-speed updates applied, and whether the car believes it is stopped
    // right now. A session with a pit stop and fuseZupt=0 means the detector
    // never armed, and the fused speed is about to drift.
    Serial.print(F(" fuseZupt="));
    Serial.print(fuseZuptCount);
    Serial.print(fuseStopped ? F("*") : F(""));
    // Which layer lap timing is actually running on, and how often the top one
    // has been refused. A session that silently timed laps on plain GPS all
    // afternoon should say so here rather than be inferred afterwards.
    Serial.print(F(" lapFall="));
    Serial.print(fuseLapFellBack);
    Serial.print(F(" lapBad="));
    Serial.print(lapBadFix);
    // Least free RAM since boot, and how much driving the replay ring holds.
    Serial.print(F(" ramFree="));
    Serial.print(ramFreeMin());
    Serial.print(F(" ringS="));
    Serial.print(ringSpanS(), 1);
    // Slowest part of loop() since the last heartbeat, and how many parts have
    // ever run past STALL_REPORT_US (the 40 Hz tick is lost beyond 25 ms).
    Serial.print(F(" worst="));
    Serial.print(stallWorstName);
    Serial.print(':');
    Serial.print(stallWorstUs);
    Serial.print(F(" stalls="));
    Serial.print(stallCount);
    // Log queue: bytes waiting now, the most ever waiting, lines dropped
    Serial.print(F(" logQ="));
    Serial.print(logQHead - logQTail);
    Serial.print('/');
    Serial.print(logQPeak);
    Serial.print(F(" logDrop="));
    Serial.println(logQDropped);
    stallWorstUs = 0;
    stallWorstName = "-";
  }

  // Start HUD Loop Frequency
#if HUD_ENABLED
  if (execute_hud) {
    execute_hud = false;
    STALL_T("hud", updateHud());
  }
#endif  // HUD_ENABLED
}
