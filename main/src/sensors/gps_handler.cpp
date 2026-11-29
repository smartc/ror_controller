/*
 * ESP32-S3 ASCOM Alpaca Roll-Off Roof Controller (v3)
 * GPS and RTC Handler - Provides GPS time, RTC backup, and NTP server functionality
 */

#include "gps_handler.h"
#include "../debug/Debug.h"
#include <WiFiUdp.h>
#include <Wire.h>
#include "../hw/i2c_bus.h"
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_sntp.h>

// GPS Serial port (using HardwareSerial 1)
HardwareSerial GPSSerial(1);

// NTP UDP server
WiFiUDP ntpUdp;

// Global GPS and RTC variables
bool gpsEnabled = false;
bool gpsNtpEnabled = false;
bool rtcPresent = false;
bool timeSynced = false;
int16_t timezoneOffset = 0;     // Timezone offset in minutes from UTC
bool dstEnabled = false;        // Daylight Saving Time enabled
TimeSource currentTimeSource = TIME_SOURCE_NONE;
GPSStatus gpsStatus = {false, false, 0, 0, 0.0, 0.0, 0.0, 0.0, {0, 0, 0, 0, 0, 0, false}, 0};

// GPS Pin configuration (user-configurable via WebUI)
int gpsTxPin = DEFAULT_GPS_TX_PIN;    // GPS TX -> ESP32 RX
int gpsRxPin = DEFAULT_GPS_RX_PIN;    // GPS RX -> ESP32 TX (-1 = disabled)
int gpsPpsPin = DEFAULT_GPS_PPS_PIN;  // GPS PPS pin (-1 = disabled)

// RTC time storage (when GPS not available)
static GPSTime rtcTime = {0, 0, 0, 0, 0, 0, false};
static unsigned long lastRTCReadMillis = 0;
static uint32_t lastRTCUnixTime = 0;

// NMEA parsing buffer
static char nmeaBuffer[128];
static uint8_t nmeaIndex = 0;

// Last valid GPS time (for interpolation between GPS updates)
static unsigned long lastGPSSecondMillis = 0;
static uint32_t lastGPSUnixTime = 0;
static unsigned long lastGPSUpdateMicros = 0;  // micros() when lastGPSUnixTime was set (for PPS correlation)

// PPS (Pulse Per Second) timing variables
static volatile unsigned long ppsLastMicros = 0;     // Microsecond timestamp of last PPS rising edge
static volatile unsigned long ppsPrevMicros = 0;     // Previous PPS edge (for period measurement)
static volatile uint32_t ppsCount = 0;               // Total PPS pulses received
static volatile bool ppsTriggered = false;            // Flag: new PPS edge received
static bool ppsActive = false;                        // PPS signal is healthy and active
static uint32_t ppsUnixTimeAtEdge = 0;               // Unix time corresponding to last PPS edge
static unsigned long ppsLastValidMillis = 0;          // millis() of last validated PPS edge

// Holdover anchor: last validated PPS edge on the 64-bit esp_timer clock (micros() wraps
// every ~71 minutes), so NTP can extrapolate sub-second time after GPS is lost
static int64_t ppsAnchorUs = 0;
static uint32_t ppsAnchorUnix = 0;                    // 0 = no PPS edge yet this boot

// PPS interrupt handler - called on rising edge of PPS signal
static void IRAM_ATTR ppsInterruptHandler() {
  ppsPrevMicros = ppsLastMicros;
  ppsLastMicros = micros();
  ppsCount++;
  ppsTriggered = true;
}

// Track if we've synced RTC from GPS
static bool rtcSyncedFromGPS = false;
static unsigned long lastRtcGpsWriteMillis = 0;       // last RTC write from GPS (NMEA or PPS)
static int64_t rtcLastPpsSyncUs = 0;                  // esp_timer of the last PPS-aligned RTC write (0 = none)
static bool rtcPpsAligned = false;                    // last GPS write was PPS-aligned (an NMEA write isn't)

// RTC tracking. The DS3231 only reports whole seconds, so once a minute the loop times a
// seconds rollover on esp_timer. Time between rollovers is then extrapolated over at most
// a minute of the ESP32 crystal, while the long-term rate comes from the DS3231's
// temperature-compensated oscillator.
static int64_t rtcPhaseUs = 0;        // esp_timer of an RTC second boundary, coarse or exact (0 = unknown)
static int64_t rtcEdgeUs = 0;         // esp_timer of the last exactly timed boundary (0 = none)
static uint32_t rtcEdgeUnix = 0;      // RTC time that began at that boundary
static int64_t rtcNextTrackUs = 0;    // when to time the next boundary
static uint8_t rtcCatchFails = 0;
static int8_t rtcCoarseSecond = -1;   // coarse acquisition: last polled seconds value
static int64_t rtcCoarseUs = 0;

// RTC offset from true time (RTC minus PPS), measured whenever a boundary is timed with PPS live.
// Holdover subtracts it, so the RTC's phase error after a write doesn't matter.
static bool rtcOffsetValid = false;
static int64_t rtcOffsetUs = 0;
static int64_t rtcOffsetRefUs = 0;    // first offset measured after the last RTC write...
static int64_t rtcOffsetRefAtUs = 0;  // ...and when, for the drift rate
static float rtcDriftPpm = 0;
static bool rtcDriftValid = false;

static bool ppsEverActive = false;    // for "acquired" vs "restored" log lines
static bool gpsTimeLost = false;      // time source dropped from GPS to the RTC

// Set once GPS has given a valid fix this boot; until then the NTP server is unsynchronized
static bool gpsFixSeen = false;

// NTP timestamp epoch offset (1900 to 1970 = 70 years)
#define NTP_TIMESTAMP_DELTA 2208988800UL

// PPS timing constants
// Brief PPS/NMEA dropouts (a missed pulse, a late or skipped sentence) are common, so both
// grace windows ride through ~10 s gaps. Over that span time is extrapolated from the last
// validated PPS edge on esp_timer: tens of ppm of crystal error is well under 1 ms.
#define PPS_TIMEOUT_MS 10000           // PPS considered lost if no validated pulse for 10 seconds
#define PPS_PERIOD_MIN_US 950000       // Minimum valid PPS period (950ms)
#define PPS_PERIOD_MAX_US 1050000      // Maximum valid PPS period (1050ms)
#define PPS_NMEA_MAX_AGE_MS 2000       // PPS edge is only labelled from NMEA time this fresh
#define GPS_FRESH_MS 10000             // GPS time older than this drops to the RTC / NTP holdover

// RTC sync and tracking constants
#define RTC_RESYNC_INTERVAL_US (3600LL * 1000000)  // Rewrite the RTC from PPS hourly
#define RTC_SYNC_MAX_LATE_US 20000                 // Only write the RTC this soon after a PPS edge
#define RTC_TRACK_INTERVAL_US (60LL * 1000000)     // Time an RTC second boundary once a minute
#define RTC_TRACK_MAX_AGE_US (300LL * 1000000)     // RTC phase older than this isn't used for time
#define RTC_EDGE_WINDOW_US 30000                   // Poll from this long before to after a predicted boundary
#define RTC_DRIFT_MIN_SPAN_US (600LL * 1000000)    // Drift rate needs offsets this far apart
#define RTC_NET_TOLERANCE_US 100000                // Without GPS, correct the RTC from SNTP past this

// NTP root dispersion (16.16 fixed-point seconds)
#define NTP_DISP_PPS 0x00000001UL      // ~15 us
#define NTP_DISP_GPS 0x00008000UL      // 0.5 s (NMEA second boundary only)
#define NTP_DISP_UNSYNC 0x00100000UL   // 16 s (MAXDISP)
#define NTP_PHI_PPM 15                 // RFC 5905 dispersion growth: 15 us per second

// Forward declarations for internal functions
static void parseNMEA(const char* sentence);
static void parseGPRMC(const char* sentence);
static void parseGPGGA(const char* sentence);
static void parseGPGSV(const char* sentence);
static double parseLatLon(const char* str, char dir);
static uint32_t dateTimeToUnix(uint16_t year, uint8_t month, uint8_t day,
                                uint8_t hour, uint8_t minute, uint8_t second);
static uint8_t bcdToDec(uint8_t val);
static uint8_t decToBcd(uint8_t val);
static void rtcPhaseReset();

// ============== RTC Functions (DS3231) ==============

// Initialize RTC module
void initRTC() {
  I2CLock lock;  // bus shared with the FRAM logger task
  Debug.println("Initializing RTC (DS3231)...");

  // I2C bus is started in setup() (shared with the FRAM log)

  // Check if DS3231 is present
  Wire.beginTransmission(DS3231_ADDRESS);
  uint8_t error = Wire.endTransmission();

  if (error == 0) {
    rtcPresent = true;
    Debug.println("DS3231 RTC detected");

    // OSF (status reg bit 7) is set when the oscillator has stopped since the time
    // was last written, e.g. a dead backup battery. The stored time is then stale
    // even if it looks plausible, so don't trust it until GPS rewrites it.
    if (readRTCOscillatorStopped()) {
      Debug.println("RTC oscillator-stop flag set (backup battery?) - RTC time not trusted until GPS sync");
      return;
    }

    // Try to read time from RTC
    GPSTime rtcReadTime;
    if (readRTC(&rtcReadTime) && rtcReadTime.valid) {
      rtcTime = rtcReadTime;
      lastRTCUnixTime = dateTimeToUnix(rtcTime.year, rtcTime.month, rtcTime.day,
                                        rtcTime.hour, rtcTime.minute, rtcTime.second);
      lastRTCReadMillis = millis();
      timeSynced = true;
      currentTimeSource = TIME_SOURCE_RTC;
      Debug.printf("RTC time: %04d-%02d-%02d %02d:%02d:%02d\n",
                   rtcTime.year, rtcTime.month, rtcTime.day,
                   rtcTime.hour, rtcTime.minute, rtcTime.second);
    } else {
      Debug.println("RTC time not set or invalid");
    }
  } else {
    rtcPresent = false;
    Debug.println("DS3231 RTC not detected");
  }
}

// True if the DS3231 reports its oscillator stopped since the time was last set.
// A failed read is treated as stopped so a flaky bus never yields trusted time.
bool readRTCOscillatorStopped() {
  I2CLock lock;  // bus shared with the FRAM logger task
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(DS3231_REG_STATUS);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(DS3231_ADDRESS, (uint8_t)1) != 1) {
    return true;
  }
  return (Wire.read() & DS3231_STATUS_OSF) != 0;
}

// Check if RTC is present
bool isRTCPresent() {
  return rtcPresent;
}

// Read time from DS3231 RTC
bool readRTC(GPSTime* time) {
  I2CLock lock;  // bus shared with the FRAM logger task
  if (!rtcPresent) {
    return false;
  }

  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x00);  // Start at register 0
  if (Wire.endTransmission() != 0) {
    return false;
  }

  Wire.requestFrom(DS3231_ADDRESS, (uint8_t)7);
  if (Wire.available() < 7) {
    return false;
  }

  time->second = bcdToDec(Wire.read() & 0x7F);
  time->minute = bcdToDec(Wire.read());
  time->hour = bcdToDec(Wire.read() & 0x3F);  // 24-hour mode
  Wire.read();  // Day of week (skip)
  time->day = bcdToDec(Wire.read());
  uint8_t monthRaw = Wire.read();
  time->month = bcdToDec(monthRaw & 0x1F);
  time->year = 2000 + bcdToDec(Wire.read());

  // Century bit is in month register bit 7
  if (monthRaw & 0x80) {
    time->year += 100;
  }

  // Basic validation
  if (time->year >= 2020 && time->year <= 2099 &&
      time->month >= 1 && time->month <= 12 &&
      time->day >= 1 && time->day <= 31 &&
      time->hour <= 23 && time->minute <= 59 && time->second <= 59) {
    time->valid = true;
    return true;
  }

  time->valid = false;
  return false;
}

// Write time to DS3231 RTC
bool writeRTC(const GPSTime* time) {
  I2CLock lock;  // bus shared with the FRAM logger task
  if (!rtcPresent || !time->valid) {
    return false;
  }

  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x00);  // Start at register 0
  Wire.write(decToBcd(time->second));
  Wire.write(decToBcd(time->minute));
  Wire.write(decToBcd(time->hour));  // 24-hour mode
  Wire.write(1);  // Day of week (not used, set to 1)
  Wire.write(decToBcd(time->day));
  Wire.write(decToBcd(time->month));
  Wire.write(decToBcd(time->year - 2000));

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Time is now valid again: clear OSF so the next boot trusts the RTC
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(DS3231_REG_STATUS);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(DS3231_ADDRESS, (uint8_t)1) == 1) {
    uint8_t status = Wire.read();
    if (status & DS3231_STATUS_OSF) {
      Wire.beginTransmission(DS3231_ADDRESS);
      Wire.write(DS3231_REG_STATUS);
      Wire.write(status & ~DS3231_STATUS_OSF);
      Wire.endTransmission();
    }
  }

  // Callers log the sync itself; this runs hourly
  Debug.printf(2, "RTC time set to: %04d-%02d-%02d %02d:%02d:%02d\n",
               time->year, time->month, time->day,
               time->hour, time->minute, time->second);

  // The write restarted the RTC's second, so its phase and offset must be measured again
  rtcTime = *time;
  rtcPhaseReset();
  return true;
}

// Sync RTC from NMEA time: once per boot as a first coarse set, then hourly while PPS isn't
// active (no PPS pin, PPS not wired, or PPS lost). With PPS, syncRTCFromPPS() keeps it aligned.
void syncRTCFromGPS() {
  if (!rtcPresent || !gpsStatus.hasFix || !gpsStatus.time.valid) {
    return;
  }

  bool due = !rtcSyncedFromGPS ||
             (!ppsActive && millis() - lastRtcGpsWriteMillis >= RTC_RESYNC_INTERVAL_US / 1000);
  // Write right after a sentence is parsed, so the RTC lags true time by the NMEA latency only
  if (!due || millis() - lastGPSSecondMillis > 100) return;
  if (writeRTC(&gpsStatus.time)) {
    if (!rtcSyncedFromGPS) {
      Debug.println("RTC synced from GPS");
    } else {
      Debug.printf(2, "RTC resynced from GPS (no PPS)\n");
    }
    rtcSyncedFromGPS = true;
    rtcPpsAligned = false;
    lastRtcGpsWriteMillis = millis();
  }
}

static GPSTime unixToGPSTime(uint32_t unixTime) {
  time_t t = unixTime;
  struct tm tmUtc;
  gmtime_r(&t, &tmUtc);
  GPSTime g = {(uint16_t)(tmUtc.tm_year + 1900), (uint8_t)(tmUtc.tm_mon + 1), (uint8_t)tmUtc.tm_mday,
               (uint8_t)tmUtc.tm_hour, (uint8_t)tmUtc.tm_min, (uint8_t)tmUtc.tm_sec, true};
  return g;
}

// Rewrite the RTC just after a labelled PPS edge. Writing the seconds register restarts the
// DS3231's second, so it starts within RTC_SYNC_MAX_LATE_US of true time. Called from
// handleGPS() for each labelled edge; acts at the first edge (or the first after an NMEA
// write), then hourly.
static void syncRTCFromPPS() {
  if (!rtcPresent) return;
  int64_t now = esp_timer_get_time();
  bool first = (rtcLastPpsSyncUs == 0);
  if (rtcPpsAligned && now - rtcLastPpsSyncUs < RTC_RESYNC_INTERVAL_US) return;
  if (now - ppsAnchorUs > RTC_SYNC_MAX_LATE_US) return;  // loop was slow; try a later edge

  // Last measured error, before the write discards it
  bool hadOffset = rtcOffsetValid && (now - rtcEdgeUs < RTC_TRACK_MAX_AGE_US);
  float offsetMs = rtcOffsetUs / 1000.0f;
  bool hadDrift = rtcDriftValid;
  float driftPpm = rtcDriftPpm;

  GPSTime t = unixToGPSTime(ppsAnchorUnix);
  if (!writeRTC(&t)) return;
  rtcLastPpsSyncUs = now;
  rtcSyncedFromGPS = true;
  rtcPpsAligned = true;
  lastRtcGpsWriteMillis = millis();

  if (first) {
    Debug.println("RTC aligned to GPS PPS");
  } else if (hadOffset) {
    // An hour at the DS3231's +/-3.5 ppm is ~13 ms; more than that is worth a log line
    int level = fabsf(offsetMs) >= 15.0f ? 1 : 2;
    if (hadDrift) {
      Debug.printf(level, "RTC resynced from PPS: was %+.1f ms, drift %+.2f ppm\n", offsetMs, driftPpm);
    } else {
      Debug.printf(level, "RTC resynced from PPS: was %+.1f ms\n", offsetMs);
    }
  }
}

// ============== RTC tracking ==============

// Forget the RTC's phase and offset (after a write, or repeated failed catches)
static void rtcPhaseReset() {
  rtcPhaseUs = 0;
  rtcEdgeUs = 0;
  rtcNextTrackUs = 0;
  rtcCatchFails = 0;
  rtcCoarseSecond = -1;
  rtcOffsetValid = false;
  rtcOffsetRefAtUs = 0;
  rtcDriftValid = false;
}

// Seconds register only (one short I2C read); -1 on failure
static int readRTCSecondsReg() {
  I2CLock lock;
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(DS3231_ADDRESS, (uint8_t)1) != 1) {
    return -1;
  }
  return bcdToDec(Wire.read() & 0x7F);
}

static void rtcCatchFailed() {
  if (++rtcCatchFails >= 3) {
    rtcPhaseUs = 0;      // prediction may be off: go back to coarse acquisition
    rtcCatchFails = 0;
    rtcCoarseSecond = -1;
  }
}

// An RTC second boundary was timed at edgeUs: read the second that began there
static void rtcEdgeCaught(int64_t edgeUs) {
  GPSTime t;
  if (!readRTC(&t) || !t.valid) {
    rtcCatchFailed();
    return;
  }
  uint32_t unixTime = dateTimeToUnix(t.year, t.month, t.day, t.hour, t.minute, t.second);
  rtcPhaseUs = edgeUs;
  rtcEdgeUs = edgeUs;
  rtcEdgeUnix = unixTime;
  rtcCatchFails = 0;
  rtcNextTrackUs = edgeUs + RTC_TRACK_INTERVAL_US;
  rtcTime = t;
  lastRTCUnixTime = unixTime;
  lastRTCReadMillis = millis() - (unsigned long)((esp_timer_get_time() - edgeUs) / 1000);

  // With PPS live, measure the RTC against true time, and its drift since the first measurement
  if (ppsActive && ppsAnchorUnix != 0 && llabs(edgeUs - ppsAnchorUs) < 2000000) {
    int64_t trueUs = (int64_t)ppsAnchorUnix * 1000000 + (edgeUs - ppsAnchorUs);
    rtcOffsetUs = (int64_t)unixTime * 1000000 - trueUs;
    rtcOffsetValid = true;
    if (rtcOffsetRefAtUs == 0) {
      rtcOffsetRefUs = rtcOffsetUs;
      rtcOffsetRefAtUs = edgeUs;
    } else if (edgeUs - rtcOffsetRefAtUs >= RTC_DRIFT_MIN_SPAN_US) {
      rtcDriftPpm = (float)(rtcOffsetUs - rtcOffsetRefUs) * 1e6f / (float)(edgeUs - rtcOffsetRefAtUs);
      rtcDriftValid = true;
    }
  }
}

// Coarse acquisition: poll once per loop pass until the seconds value changes
static void rtcCoarsePoll() {
  int sec = readRTCSecondsReg();
  int64_t t = esp_timer_get_time();
  if (sec < 0) {
    rtcCoarseSecond = -1;
    return;
  }
  // Only accept a change seen between passes close enough to land inside the catch window
  if (rtcCoarseSecond >= 0 && sec != rtcCoarseSecond && t - rtcCoarseUs <= RTC_EDGE_WINDOW_US / 2) {
    rtcPhaseUs = (rtcCoarseUs + t) / 2;
    rtcNextTrackUs = 0;  // time the next boundary exactly
  }
  rtcCoarseSecond = sec;
  rtcCoarseUs = t;
}

// Time one boundary to a fraction of a millisecond by polling the seconds register
// across it. Blocks the loop for at most 2 x RTC_EDGE_WINDOW_US, once a minute.
static void rtcBurstCatch(int64_t predictedUs) {
  I2CLock lock;  // hold the bus for the whole burst
  int64_t deadline = predictedUs + RTC_EDGE_WINDOW_US;
  int prev = readRTCSecondsReg();
  int64_t prevUs = esp_timer_get_time();
  if (prev < 0) {
    rtcCatchFailed();
    return;
  }
  for (;;) {
    int sec = readRTCSecondsReg();
    int64_t t = esp_timer_get_time();
    if (sec < 0 || t > deadline) {
      rtcCatchFailed();
      return;
    }
    if (sec != prev) {
      rtcEdgeCaught((prevUs + t) / 2);
      return;
    }
    prevUs = t;
  }
}

static void handleRTCTracking() {
  if (!rtcPresent || !rtcTime.valid) return;
  if (rtcPhaseUs == 0) {
    rtcCoarsePoll();
    return;
  }
  int64_t now = esp_timer_get_time();
  if (now < rtcNextTrackUs) return;
  int64_t toEdge = 1000000 - (now - rtcPhaseUs) % 1000000;
  if (toEdge > RTC_EDGE_WINDOW_US) return;  // wait for the window before the next boundary
  rtcBurstCatch(now + toEdge);
}

// True time (us since epoch) from the RTC: its last timed second plus at most a few
// minutes on the ESP32 crystal, corrected by the offset measured against PPS.
// False if no boundary has been timed recently.
static bool rtcTrueTimeUs(int64_t nowUs, int64_t* unixUs) {
  if (rtcEdgeUs == 0 || nowUs - rtcEdgeUs > RTC_TRACK_MAX_AGE_US) return false;
  *unixUs = (int64_t)rtcEdgeUnix * 1000000 + (nowUs - rtcEdgeUs) - (rtcOffsetValid ? rtcOffsetUs : 0);
  return true;
}

bool getRTCCalibration(float* offsetMs, float* driftPpm, uint32_t* syncAgeS) {
  if (!rtcOffsetValid) return false;
  *offsetMs = rtcOffsetUs / 1000.0f;
  *driftPpm = rtcDriftValid ? rtcDriftPpm : NAN;
  *syncAgeS = rtcLastPpsSyncUs ? (uint32_t)((esp_timer_get_time() - rtcLastPpsSyncUs) / 1000000) : 0;
  return true;
}

// GPS has given a fix recently enough to be the time source
static bool gpsTimeFresh() {
  return gpsStatus.hasFix && gpsStatus.time.valid && (millis() - gpsStatus.lastUpdate <= GPS_FRESH_MS);
}

// BCD conversion helpers
static uint8_t bcdToDec(uint8_t val) {
  return ((val >> 4) * 10) + (val & 0x0F);
}

static uint8_t decToBcd(uint8_t val) {
  return ((val / 10) << 4) + (val % 10);
}

// ============== GPS Functions ==============

// Initialize GPS module
void initGPS() {
  if (!gpsEnabled) {
    Debug.println("GPS disabled, skipping initialization");
    return;
  }

  Debug.println("Initializing GPS module...");

  // Initialize GPS serial port with configurable pins
  // If gpsRxPin is -1, use -1 for TX (receive-only mode)
  int rxPin = gpsTxPin;   // ESP32 RX <- GPS TX (receives data FROM GPS)
  int txPin = gpsRxPin;   // ESP32 TX -> GPS RX (sends commands TO GPS, -1 = disabled)

  GPSSerial.begin(9600, SERIAL_8N1, rxPin, txPin);
  Debug.printf("GPS Serial: RX=%d (from GPS), TX=%d (to GPS)\n", rxPin, txPin);

  // Clear any existing data
  while (GPSSerial.available()) {
    GPSSerial.read();
  }

  // Initialize status
  gpsStatus.enabled = true;
  gpsStatus.hasFix = false;
  gpsStatus.satellites = 0;
  gpsStatus.satellites_in_view = 0;
  gpsStatus.hdop = 0.0;
  gpsStatus.time.valid = false;
  gpsStatus.lastUpdate = 0;

  // PPS pin setup with interrupt for sub-second timing
  if (gpsPpsPin >= 0) {
    pinMode(gpsPpsPin, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(gpsPpsPin), ppsInterruptHandler, RISING);
    Debug.printf("GPS PPS interrupt attached: GPIO%d\n", gpsPpsPin);
  }

  Debug.println("GPS initialized");
}

// Process GPS data in main loop
void handleGPS() {
  if (!gpsEnabled) {
    return;
  }

  // Read available GPS data
  while (GPSSerial.available()) {
    char c = GPSSerial.read();

    // Start of new sentence
    if (c == '$') {
      nmeaIndex = 0;
      nmeaBuffer[nmeaIndex++] = c;
    }
    // End of sentence
    else if (c == '\n' || c == '\r') {
      if (nmeaIndex > 0) {
        nmeaBuffer[nmeaIndex] = '\0';
        parseNMEA(nmeaBuffer);
        nmeaIndex = 0;
      }
    }
    // Add to buffer
    else if (nmeaIndex < sizeof(nmeaBuffer) - 1) {
      nmeaBuffer[nmeaIndex++] = c;
    }
  }

  // Process PPS edge: correlate with latest NMEA time
  if (ppsTriggered && gpsPpsPin >= 0) {
    ppsTriggered = false;

    // Validate PPS period (should be ~1 second between pulses)
    unsigned long lastMicros = ppsLastMicros;
    unsigned long prevMicros = ppsPrevMicros;
    unsigned long period = lastMicros - prevMicros;

    bool periodValid = (prevMicros != 0) &&
                       (period >= PPS_PERIOD_MIN_US) &&
                       (period <= PPS_PERIOD_MAX_US);

    // Only label the edge while NMEA time is fresh: if the fix or the NMEA stream is lost,
    // a stale label would freeze the served time while PPS keeps it marked active.
    bool nmeaFresh = gpsStatus.hasFix && gpsStatus.time.valid &&
                     (millis() - gpsStatus.lastUpdate < PPS_NMEA_MAX_AGE_MS);

    if (periodValid && nmeaFresh) {
      // Determine PPS-to-NMEA timing relationship.
      // handleGPS() reads serial BEFORE checking ppsTriggered, so:
      //   - If NMEA was parsed in this call (after PPS edge): lastGPSUpdateMicros > ppsLastMicros
      //     → NMEA describes THIS PPS second → ppsUnixTimeAtEdge = lastGPSUnixTime
      //   - If NMEA was parsed in a previous call (before PPS edge): lastGPSUpdateMicros < ppsLastMicros
      //     → NMEA describes the PREVIOUS second → ppsUnixTimeAtEdge = lastGPSUnixTime + 1
      bool nmeaIsCurrentSecond = ((long)(lastGPSUpdateMicros - lastMicros) > 0);
      ppsUnixTimeAtEdge = nmeaIsCurrentSecond ? lastGPSUnixTime : (lastGPSUnixTime + 1);
      ppsAnchorUs = esp_timer_get_time() - (int64_t)(unsigned long)(micros() - lastMicros);
      ppsAnchorUnix = ppsUnixTimeAtEdge;
      if (!ppsActive) {
        Debug.println(ppsEverActive ? "PPS signal restored" : "PPS signal acquired");
        ppsEverActive = true;
      }
      ppsActive = true;
      ppsLastValidMillis = millis();

      Debug.printf(2, "PPS #%lu: period=%lu us, time=%lu, nmea=%s\n",
                   (unsigned long)ppsCount, period, ppsUnixTimeAtEdge,
                   nmeaIsCurrentSecond ? "current" : "previous");

      syncRTCFromPPS();
    }
    // Pulses without fresh NMEA time don't keep PPS active; it times out below
  }

  // Mark PPS as inactive if no valid pulse recently
  if (ppsActive && (millis() - ppsLastValidMillis > PPS_TIMEOUT_MS)) {
    ppsActive = false;
    Debug.println("PPS signal lost");
  }

  // Update time source and sync RTC if GPS has fix (handleTimeSync() drops to the RTC
  // when it goes stale)
  if (gpsTimeFresh()) {
    if (gpsTimeLost) {
      Debug.println("GPS time restored");
      gpsTimeLost = false;
    }
    timeSynced = true;
    currentTimeSource = TIME_SOURCE_GPS;
    syncRTCFromGPS();
  }
}

// ============== NTP Functions ==============

// Initialize NTP server
void initNTP() {
  if (!gpsNtpEnabled) {
    Debug.println("NTP server disabled");
    return;
  }

  if (ntpUdp.begin(NTP_PORT)) {
    Debug.printf("NTP server started on port %d\n", NTP_PORT);
  } else {
    Debug.println("Failed to start NTP server");
  }
}

// Handle NTP server requests
void handleNTP() {
  // NTP requires time to be synced (from GPS or RTC), and NTP to be enabled
  // Only serve time from GPS or the RTC: re-serving SNTP time as a local
  // reference would mislead clients about its accuracy.
  if (!gpsNtpEnabled || !timeSynced || currentTimeSource == TIME_SOURCE_NETWORK) {
    return;
  }

  int packetSize = ntpUdp.parsePacket();
  if (packetSize >= 48) {
    uint8_t packetBuffer[48];
    ntpUdp.read(packetBuffer, 48);

    IPAddress remoteIP = ntpUdp.remoteIP();
    uint16_t remotePort = ntpUdp.remotePort();

    Debug.printf(2, "NTP request from %s:%d\n", remoteIP.toString().c_str(), remotePort);

    sendNTPResponse(packetBuffer, 48, remoteIP, remotePort);
  }
}

// Calculate NTP fractional second (32-bit) from microseconds elapsed since PPS edge
static uint32_t microsToNTPFraction(unsigned long elapsedMicros) {
  // NTP fraction is 2^32 per second, so 1 microsecond = 2^32 / 1000000 ≈ 4295
  // Use 64-bit arithmetic to avoid overflow
  return (uint32_t)(((uint64_t)elapsedMicros * 4294967296ULL) / 1000000ULL);
}

// Get high-resolution NTP timestamp using PPS if available
// Sets ntpSeconds and ntpFraction; returns true if PPS-disciplined
static bool getPPSNTPTimestamp(uint32_t* ntpSeconds, uint32_t* ntpFraction) {
  if (!ppsActive || ppsAnchorUnix == 0) {
    // No PPS - fall back to second-level accuracy
    uint32_t currentTime = getCurrentUnixTime();
    if (currentTime == 0) return false;
    *ntpSeconds = currentTime + NTP_TIMESTAMP_DELTA;
    *ntpFraction = 0;
    return false;
  }

  // Count from the last *validated* edge on esp_timer. Not ppsLastMicros: the ISR updates
  // that on every edge, including ones rejected above, which aren't labelled with a second.
  // Through a dropout (up to PPS_TIMEOUT_MS) the seconds roll over on the local crystal.
  int64_t elapsed = esp_timer_get_time() - ppsAnchorUs;
  *ntpSeconds = ppsAnchorUnix + (uint32_t)(elapsed / 1000000) + NTP_TIMESTAMP_DELTA;
  *ntpFraction = microsToNTPFraction((unsigned long)(elapsed % 1000000));

  return true;
}

// Holdover timestamp: from the RTC when its offset has been measured against PPS (the
// DS3231 is temperature-compensated, the ESP32 crystal isn't), else extrapolate from the
// last PPS edge on the local crystal, or from the last NMEA second if PPS was never seen.
// Returns true if PPS-based.
static bool getHoldoverNTPTimestamp(uint32_t* ntpSeconds, uint32_t* ntpFraction) {
  int64_t rtcUs;
  if (rtcOffsetValid && rtcTrueTimeUs(esp_timer_get_time(), &rtcUs)) {
    *ntpSeconds = (uint32_t)(rtcUs / 1000000) + NTP_TIMESTAMP_DELTA;
    *ntpFraction = microsToNTPFraction((unsigned long)(rtcUs % 1000000));
    return true;
  }
  if (ppsAnchorUnix != 0) {
    int64_t elapsed = esp_timer_get_time() - ppsAnchorUs;
    *ntpSeconds = ppsAnchorUnix + (uint32_t)(elapsed / 1000000) + NTP_TIMESTAMP_DELTA;
    *ntpFraction = microsToNTPFraction((unsigned long)(elapsed % 1000000));
    return true;
  }
  *ntpSeconds = lastGPSUnixTime + (millis() - lastGPSSecondMillis) / 1000 + NTP_TIMESTAMP_DELTA;
  *ntpFraction = 0;
  return false;
}

// Write a 64-bit NTP timestamp (seconds + fraction) into a buffer at offset
static void writeNTPTimestamp(uint8_t* buf, int offset, uint32_t seconds, uint32_t fraction) {
  buf[offset]     = (seconds >> 24) & 0xFF;
  buf[offset + 1] = (seconds >> 16) & 0xFF;
  buf[offset + 2] = (seconds >> 8) & 0xFF;
  buf[offset + 3] = seconds & 0xFF;
  buf[offset + 4] = (fraction >> 24) & 0xFF;
  buf[offset + 5] = (fraction >> 16) & 0xFF;
  buf[offset + 6] = (fraction >> 8) & 0xFF;
  buf[offset + 7] = fraction & 0xFF;
}

// Seconds since the last valid GPS fix (0 if none this boot)
static unsigned long gpsFixAgeSeconds() {
  return gpsFixSeen ? (millis() - gpsStatus.lastUpdate) / 1000 : 0;
}

// RFC 5905 behaviour: stratum 1 while GPS is fresh, then a holdover period with growing
// dispersion, then unsynchronized. RTC-only or network time is never advertised as a reference.
NTPState getNTPState() {
  if (!timeSynced || !gpsFixSeen ||
      (currentTimeSource != TIME_SOURCE_GPS && currentTimeSource != TIME_SOURCE_RTC)) {
    return NTP_STATE_UNSYNCED;
  }
  unsigned long ageMs = millis() - gpsStatus.lastUpdate;
  if (ageMs <= GPS_FRESH_MS) {
    return ppsActive ? NTP_STATE_PPS : NTP_STATE_GPS;
  }
  if (ageMs <= NTP_HOLDOVER_SECONDS * 1000UL) {
    return NTP_STATE_HOLDOVER;
  }
  return NTP_STATE_UNSYNCED;
}

const char* getNTPStateName() {
  switch (getNTPState()) {
    case NTP_STATE_PPS:      return "pps";
    case NTP_STATE_GPS:      return "gps";
    case NTP_STATE_HOLDOVER: return "holdover";
    default:                 return "unsynced";
  }
}

const char* getNTPStateText() {
  switch (getNTPState()) {
    case NTP_STATE_PPS:      return "Stratum 1, PPS-disciplined (port 123)";
    case NTP_STATE_GPS:      return "Stratum 1, GPS without PPS (port 123)";
    case NTP_STATE_HOLDOVER: return "Holdover: GPS lost, still stratum 1 (port 123)";
    default:                 return "Unsynchronized: clients will use other servers";
  }
}

// Send NTP response
void sendNTPResponse(uint8_t* buffer, int len, IPAddress remoteIP, uint16_t remotePort) {
  // Get receive timestamp as early as possible for best accuracy
  NTPState state = getNTPState();
  bool holdover = (state == NTP_STATE_HOLDOVER);
  uint32_t rxSeconds = 0, rxFraction = 0;
  bool ppsTime = holdover ? getHoldoverNTPTimestamp(&rxSeconds, &rxFraction)
                          : getPPSNTPTimestamp(&rxSeconds, &rxFraction);

  if (rxSeconds == 0) {
    Debug.println("No time available for NTP response");
    return;
  }

  bool synced = (state != NTP_STATE_UNSYNCED);

  // Prepare response packet
  uint8_t response[48];
  memset(response, 0, 48);

  // LI = 0 (no warning) or 3 (unsynchronized), VN = 4, Mode = 4 (server)
  response[0] = synced ? 0b00100100 : 0b11100100;

  // Stratum 1 (primary reference) or 0 (unspecified: RFC 5905 sends stratum 16 as 0 on the wire)
  response[1] = synced ? 1 : 0;

  // Poll interval = 6 (64 seconds)
  response[2] = 6;

  // Precision: PPS-based (live or holdover) = -20 (~1μs), otherwise -6 (~15ms NMEA jitter)
  bool ppsBased = (state == NTP_STATE_PPS) || (holdover && ppsTime);
  response[3] = ppsBased ? 0xEC : 0xFA;  // -20 or -6 in signed 8-bit

  // Root delay = 0 (we are the reference clock)
  response[4] = 0; response[5] = 0; response[6] = 0; response[7] = 0;

  // Root dispersion: PPS ~15μs, GPS 0.5s, unsynchronized 16s; in holdover the base value
  // grows at 15μs/s (RFC 5905 PHI, above the ESP32 crystal's tolerance) since the last edge/fix
  uint32_t dispersion;
  switch (state) {
    case NTP_STATE_PPS: {
      // Grows during a short PPS dropout, as in holdover (~0 with pulses arriving)
      uint64_t ageSec = (uint64_t)((esp_timer_get_time() - ppsAnchorUs) / 1000000);
      dispersion = NTP_DISP_PPS + (uint32_t)(ageSec * NTP_PHI_PPM * 65536ULL / 1000000ULL);
      break;
    }
    case NTP_STATE_GPS: dispersion = NTP_DISP_GPS; break;
    case NTP_STATE_HOLDOVER: {
      uint64_t ageSec = ppsTime ? (uint64_t)((esp_timer_get_time() - ppsAnchorUs) / 1000000) : gpsFixAgeSeconds();
      dispersion = (ppsTime ? NTP_DISP_PPS : NTP_DISP_GPS) +
                   (uint32_t)(ageSec * NTP_PHI_PPM * 65536ULL / 1000000ULL);
      break;
    }
    default: dispersion = NTP_DISP_UNSYNC; break;
  }
  response[8] = (dispersion >> 24) & 0xFF;
  response[9] = (dispersion >> 16) & 0xFF;
  response[10] = (dispersion >> 8) & 0xFF;
  response[11] = dispersion & 0xFF;

  // Reference ID: PPS / GPS while synced; at stratum 0 it's a kiss code, and INIT
  // ("not yet synchronized") is the one clients treat as harmless
  const char* refId = ppsBased ? "PPS" : (synced ? "GPS" : "INIT");
  strncpy((char*)&response[12], refId, 4);

  // Reference timestamp: last PPS edge / GPS update; zero when unsynchronized
  if (holdover) {
    writeNTPTimestamp(response, 16, (ppsTime ? ppsAnchorUnix : lastGPSUnixTime) + NTP_TIMESTAMP_DELTA, 0);
  } else if (synced) {
    writeNTPTimestamp(response, 16, rxSeconds, 0);
  }

  // Origin timestamp (copy from request's transmit timestamp)
  memcpy(&response[24], &buffer[40], 8);

  // Receive timestamp (captured at top of function)
  writeNTPTimestamp(response, 32, rxSeconds, rxFraction);

  // Transmit timestamp (capture now, just before sending)
  uint32_t txSeconds = 0, txFraction = 0;
  if (holdover) {
    getHoldoverNTPTimestamp(&txSeconds, &txFraction);
  } else {
    getPPSNTPTimestamp(&txSeconds, &txFraction);
  }
  writeNTPTimestamp(response, 40, txSeconds, txFraction);

  // Send response
  ntpUdp.beginPacket(remoteIP, remotePort);
  ntpUdp.write(response, 48);
  ntpUdp.endPacket();

  Debug.printf(2, "NTP response sent to %s:%d (source: %s, state: %s)\n",
               remoteIP.toString().c_str(), remotePort,
               getTimeSourceName(), getNTPStateName());
}

// ============== Control Functions ==============

// Enable/disable GPS
void setGPSEnabled(bool enabled) {
  if (enabled == gpsEnabled) {
    return;
  }

  gpsEnabled = enabled;

  Preferences prefs;
  prefs.begin(PREFERENCES_NAMESPACE, false);
  prefs.putBool(PREF_GPS_ENABLED, gpsEnabled);
  prefs.end();

  if (enabled) {
    initGPS();
  } else {
    // Detach PPS interrupt when disabling GPS
    if (gpsPpsPin >= 0) {
      detachInterrupt(digitalPinToInterrupt(gpsPpsPin));
      ppsActive = false;
      ppsCount = 0;
      ppsUnixTimeAtEdge = 0;
    }

    gpsStatus.enabled = false;
    gpsStatus.hasFix = false;
    gpsStatus.time.valid = false;

    // Fall back to RTC, then network time, if available
    if (rtcPresent && rtcTime.valid) {
      currentTimeSource = TIME_SOURCE_RTC;
    } else if (currentTimeSource == TIME_SOURCE_GPS) {
      currentTimeSource = TIME_SOURCE_NONE;
      timeSynced = false;
      handleTimeSync();  // picks up SNTP time immediately if it's available
    }

    Debug.println("GPS disabled");
  }
}

// Enable/disable NTP server
void setGPSNtpEnabled(bool enabled) {
  if (enabled == gpsNtpEnabled) {
    return;
  }

  gpsNtpEnabled = enabled;

  Preferences prefs;
  prefs.begin(PREFERENCES_NAMESPACE, false);
  prefs.putBool(PREF_GPS_NTP_ENABLED, gpsNtpEnabled);
  prefs.end();

  if (enabled) {
    initNTP();
  } else {
    ntpUdp.stop();
    Debug.println("NTP server stopped");
  }
}

// ============== Status Functions ==============

bool isGPSEnabled() {
  return gpsEnabled;
}

bool isGPSNtpEnabled() {
  return gpsNtpEnabled;
}

bool hasGPSFix() {
  return gpsStatus.hasFix;
}

bool isTimeSynced() {
  return timeSynced;
}

bool isPPSActive() {
  return ppsActive;
}

uint32_t getPPSCount() {
  return ppsCount;
}

TimeSource getTimeSource() {
  return currentTimeSource;
}

GPSStatus getGPSStatus() {
  return gpsStatus;
}

// Get formatted time string from best source (HH:MM:SS)
String getTimeString() {
  // The last NMEA time freezes when the fix is lost, so only show it while fresh
  if (currentTimeSource == TIME_SOURCE_GPS && gpsTimeFresh()) {
    return getGPSTimeString();
  }
  uint32_t currentUnix = getCurrentUnixTime();
  if (currentUnix == 0) {
    return "No Sync";
  }
  char buf[12];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
           (unsigned long)(currentUnix % 86400) / 3600, (unsigned long)(currentUnix % 3600) / 60,
           (unsigned long)currentUnix % 60);
  return String(buf);
}

// Get formatted date string from best source (YYYY-MM-DD)
String getDateString() {
  if (currentTimeSource == TIME_SOURCE_GPS && gpsTimeFresh()) {
    return getGPSDateString();
  }
  // Derived from the interpolated timestamp so the date rolls over at midnight
  uint32_t currentUnix = getCurrentUnixTime();
  if (currentUnix == 0) {
    return "No Sync";
  }
  time_t t = currentUnix;
  struct tm tmUtc;
  gmtime_r(&t, &tmUtc);
  char buf[12];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d", tmUtc.tm_year + 1900, tmUtc.tm_mon + 1, tmUtc.tm_mday);
  return String(buf);
}

// Get formatted GPS time string (HH:MM:SS)
String getGPSTimeString() {
  if (!gpsStatus.time.valid) {
    return "No Fix";
  }
  char buf[12];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
           gpsStatus.time.hour, gpsStatus.time.minute, gpsStatus.time.second);
  return String(buf);
}

// Get formatted GPS date string (YYYY-MM-DD)
String getGPSDateString() {
  if (!gpsStatus.time.valid) {
    return "No Fix";
  }
  char buf[12];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d",
           gpsStatus.time.year, gpsStatus.time.month, gpsStatus.time.day);
  return String(buf);
}

// Get Unix timestamp from best available source
uint32_t getCurrentUnixTime() {
  if (currentTimeSource == TIME_SOURCE_GPS && gpsStatus.time.valid) {
    return getGPSUnixTime();
  } else if (currentTimeSource == TIME_SOURCE_RTC && rtcTime.valid) {
    int64_t rtcUs;
    if (rtcTrueTimeUs(esp_timer_get_time(), &rtcUs)) {
      return (uint32_t)(rtcUs / 1000000);
    }
    // Interpolate from last RTC read
    unsigned long elapsed = (millis() - lastRTCReadMillis) / 1000;
    return lastRTCUnixTime + elapsed;
  } else if (currentTimeSource == TIME_SOURCE_NETWORK) {
    return (uint32_t)time(nullptr);
  }
  return 0;
}

// Unix time in milliseconds from the best source (0 if none), for the web UI clocks.
// PPS gives the true sub-second phase; the other sources count from when their second was read.
uint64_t getCurrentUnixMillis() {
  uint32_t ntpSeconds, ntpFraction;
  if (currentTimeSource == TIME_SOURCE_GPS && getPPSNTPTimestamp(&ntpSeconds, &ntpFraction)) {
    return (uint64_t)(ntpSeconds - NTP_TIMESTAMP_DELTA) * 1000 + (((uint64_t)ntpFraction * 1000) >> 32);
  }
  if (currentTimeSource == TIME_SOURCE_GPS && gpsStatus.time.valid) {
    return (uint64_t)lastGPSUnixTime * 1000 + (millis() - lastGPSSecondMillis);
  }
  if (currentTimeSource == TIME_SOURCE_RTC && rtcTime.valid) {
    int64_t rtcUs;
    if (rtcTrueTimeUs(esp_timer_get_time(), &rtcUs)) {
      return (uint64_t)(rtcUs / 1000);
    }
    return (uint64_t)lastRTCUnixTime * 1000 + (millis() - lastRTCReadMillis);
  }
  if (currentTimeSource == TIME_SOURCE_NETWORK) {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
  }
  return 0;
}

// ============== Network time (SNTP client) ==============

// Anything after 2023-11 means SNTP has set the system clock
static const time_t NETWORK_TIME_VALID_AFTER = 1700000000;

static bool networkTimeValid() {
  return time(nullptr) > NETWORK_TIME_VALID_AFTER;
}

// Set by the SNTP client (lwIP task) after each sync, hourly by default
static volatile bool sntpSynced = false;
static void onSntpSync(struct timeval*) { sntpSynced = true; }

void initNetworkTime() {
  configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
  sntp_set_time_sync_notification_cb(onSntpSync);
  Debug.println("SNTP client started (fallback time source)");
}

// Without GPS nothing else corrects the RTC, so after each SNTP sync compare the two and
// rewrite the RTC if it has drifted past RTC_NET_TOLERANCE_US (SNTP over WiFi is good to a
// few tens of ms, so smaller errors aren't worth chasing). Runs every loop pass: the write
// waits for the start of a network second so the RTC's second starts in step.
static void correctRTCFromNetwork() {
  static bool pending = false;
  if (sntpSynced) {
    sntpSynced = false;
    pending = true;
  }
  if (!pending) return;

  // GPS (live, or within the holdover window) keeps the RTC itself
  bool gpsAvailable = gpsEnabled && gpsFixSeen && (millis() - gpsStatus.lastUpdate <= NTP_HOLDOVER_SECONDS * 1000UL);
  // An RTC without valid time is set by handleTimeSync() when network time takes over
  if (!rtcPresent || !rtcTime.valid || gpsAvailable || !networkTimeValid()) {
    pending = false;
    return;
  }
  int64_t nowUs = esp_timer_get_time();
  if (rtcEdgeUs == 0 || nowUs - rtcEdgeUs > RTC_TRACK_MAX_AGE_US) return;  // wait for an RTC second to be timed

  struct timeval tv;
  gettimeofday(&tv, nullptr);
  int64_t netUs = (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;
  int64_t rtcUs = (int64_t)rtcEdgeUnix * 1000000 + (nowUs - rtcEdgeUs);  // raw RTC, no PPS offset
  int64_t errUs = rtcUs - netUs;
  if (llabs(errUs) < RTC_NET_TOLERANCE_US) {
    pending = false;
    return;
  }
  if (tv.tv_usec > RTC_SYNC_MAX_LATE_US) return;  // try again on a later pass

  GPSTime t = unixToGPSTime((uint32_t)tv.tv_sec);
  if (writeRTC(&t)) {
    Debug.printf("RTC corrected from network time: was %+.0f ms\n", errUs / 1000.0);
  }
  pending = false;
}

// GPS and a trusted RTC win; network time only fills in when neither has time.
// When it does, it also repairs an untrusted RTC so the next boot has time early.
void handleTimeSync() {
  handleRTCTracking();     // every pass: it times RTC second boundaries
  correctRTCFromNetwork();  // every pass: it waits for a network second boundary

  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 5000 && lastCheck != 0) return;
  lastCheck = millis();

  // GPS gone quiet: keep time from the RTC rather than extrapolating the last NMEA
  // second on the ESP32 crystal. handleGPS() switches back once GPS is fresh.
  int64_t rtcUs;
  if (currentTimeSource == TIME_SOURCE_GPS && !gpsTimeFresh() &&
      rtcTrueTimeUs(esp_timer_get_time(), &rtcUs)) {
    currentTimeSource = TIME_SOURCE_RTC;
    gpsTimeLost = true;
    Debug.println(rtcOffsetValid ? "GPS time lost - holding time on the RTC (PPS-calibrated)"
                                 : "GPS time lost - holding time on the RTC");
  }

  if (currentTimeSource != TIME_SOURCE_NONE || !networkTimeValid()) return;

  currentTimeSource = TIME_SOURCE_NETWORK;
  timeSynced = true;
  time_t now = time(nullptr);
  struct tm tmUtc;
  gmtime_r(&now, &tmUtc);
  Debug.printf("Time synced from network (SNTP): %04d-%02d-%02d %02d:%02d:%02d UTC\n",
               tmUtc.tm_year + 1900, tmUtc.tm_mon + 1, tmUtc.tm_mday,
               tmUtc.tm_hour, tmUtc.tm_min, tmUtc.tm_sec);

  if (rtcPresent && !rtcTime.valid) {
    GPSTime t = {(uint16_t)(tmUtc.tm_year + 1900), (uint8_t)(tmUtc.tm_mon + 1), (uint8_t)tmUtc.tm_mday,
                 (uint8_t)tmUtc.tm_hour, (uint8_t)tmUtc.tm_min, (uint8_t)tmUtc.tm_sec, true};
    if (writeRTC(&t)) {
      Debug.println("RTC set from network time");
    }
  }
}

const char* getTimeSourceName() {
  switch (currentTimeSource) {
    case TIME_SOURCE_GPS:     return "GPS";
    case TIME_SOURCE_RTC:     return "RTC";
    case TIME_SOURCE_NETWORK: return "Network";
    default:                  return "None";
  }
}

// Get Unix timestamp from GPS only
uint32_t getGPSUnixTime() {
  if (!gpsStatus.time.valid) {
    return 0;
  }
  uint32_t baseTime = lastGPSUnixTime;
  unsigned long elapsed = (millis() - lastGPSSecondMillis) / 1000;
  return baseTime + elapsed;
}

// Get total timezone offset including DST (in minutes)
int16_t getTotalOffset() {
  return timezoneOffset + (dstEnabled ? 60 : 0);
}

// Get local Unix timestamp (UTC + timezone + DST offset)
uint32_t getLocalUnixTime() {
  uint32_t utcTime = getCurrentUnixTime();
  if (utcTime == 0) return 0;

  int32_t offsetSeconds = getTotalOffset() * 60;
  return utcTime + offsetSeconds;
}

// Get formatted local time string (HH:MM:SS)
String getLocalTimeString() {
  uint32_t localUnix = getLocalUnixTime();
  if (localUnix == 0) {
    return "No Sync";
  }
  uint8_t hour = (localUnix % 86400) / 3600;
  uint8_t minute = (localUnix % 3600) / 60;
  uint8_t second = localUnix % 60;
  char buf[12];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", hour, minute, second);
  return String(buf);
}

// Get formatted local date string (YYYY-MM-DD)
String getLocalDateString() {
  uint32_t localUnix = getLocalUnixTime();
  if (localUnix == 0) {
    return "No Sync";
  }

  // Convert Unix timestamp to date
  uint32_t days = localUnix / 86400;
  uint16_t year = 1970;

  while (true) {
    uint16_t daysInYear = 365;
    if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)) daysInYear = 366;
    if (days < daysInYear) break;
    days -= daysInYear;
    year++;
  }

  static const uint8_t daysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  bool isLeap = (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
  uint8_t month = 0;

  while (month < 12) {
    uint8_t dim = daysInMonth[month];
    if (month == 1 && isLeap) dim = 29;
    if (days < dim) break;
    days -= dim;
    month++;
  }

  char buf[12];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d", year, month + 1, (uint8_t)(days + 1));
  return String(buf);
}

// Timezone setting functions
void setTimezoneOffset(int16_t offset) {
  timezoneOffset = offset;

  Preferences prefs;
  prefs.begin(PREFERENCES_NAMESPACE, false);
  prefs.putShort(PREF_TIMEZONE_OFFSET, timezoneOffset);
  prefs.end();

  Debug.printf("Timezone offset set to %d minutes\n", timezoneOffset);
}

void setDSTEnabled(bool enabled) {
  dstEnabled = enabled;

  Preferences prefs;
  prefs.begin(PREFERENCES_NAMESPACE, false);
  prefs.putBool(PREF_DST_ENABLED, dstEnabled);
  prefs.end();

  Debug.printf("DST %s\n", dstEnabled ? "enabled" : "disabled");
}

int16_t getTimezoneOffset() {
  return timezoneOffset;
}

bool isDSTEnabled() {
  return dstEnabled;
}

// ============== NMEA Parsing Functions ==============

static void parseNMEA(const char* sentence) {
  if (sentence[0] != '$') {
    return;
  }
  if (strncmp(sentence + 3, "RMC", 3) == 0) {
    parseGPRMC(sentence);
  }
  else if (strncmp(sentence + 3, "GGA", 3) == 0) {
    parseGPGGA(sentence);
  }
  else if (strncmp(sentence + 3, "GSV", 3) == 0) {
    parseGPGSV(sentence);
  }
}

static void parseGPRMC(const char* sentence) {
  char* p = (char*)sentence;
  int fieldIndex = 0;
  char field[20];
  int fieldLen = 0;

  char timeStr[12] = "";
  char statusChar = 'V';
  char latStr[15] = "";
  char latDir = 'N';
  char lonStr[15] = "";
  char lonDir = 'E';
  char dateStr[10] = "";

  while (*p) {
    if (*p == ',' || *p == '*') {
      field[fieldLen] = '\0';
      switch (fieldIndex) {
        case 1: strncpy(timeStr, field, sizeof(timeStr) - 1); break;
        case 2: statusChar = field[0]; break;
        case 3: strncpy(latStr, field, sizeof(latStr) - 1); break;
        case 4: latDir = field[0]; break;
        case 5: strncpy(lonStr, field, sizeof(lonStr) - 1); break;
        case 6: lonDir = field[0]; break;
        case 9: strncpy(dateStr, field, sizeof(dateStr) - 1); break;
      }
      fieldIndex++;
      fieldLen = 0;
    } else {
      if (fieldLen < sizeof(field) - 1) {
        field[fieldLen++] = *p;
      }
    }
    p++;
  }

  gpsStatus.hasFix = (statusChar == 'A');

  if (gpsStatus.hasFix && strlen(timeStr) >= 6 && strlen(dateStr) >= 6) {
    gpsStatus.time.hour = (timeStr[0] - '0') * 10 + (timeStr[1] - '0');
    gpsStatus.time.minute = (timeStr[2] - '0') * 10 + (timeStr[3] - '0');
    gpsStatus.time.second = (timeStr[4] - '0') * 10 + (timeStr[5] - '0');

    uint8_t day = (dateStr[0] - '0') * 10 + (dateStr[1] - '0');
    uint8_t month = (dateStr[2] - '0') * 10 + (dateStr[3] - '0');
    uint8_t year2 = (dateStr[4] - '0') * 10 + (dateStr[5] - '0');

    gpsStatus.time.day = day;
    gpsStatus.time.month = month;
    gpsStatus.time.year = 2000 + year2;
    gpsStatus.time.valid = true;

    if (strlen(latStr) > 0) {
      gpsStatus.latitude = parseLatLon(latStr, latDir);
    }
    if (strlen(lonStr) > 0) {
      gpsStatus.longitude = parseLatLon(lonStr, lonDir);
    }

    lastGPSUnixTime = dateTimeToUnix(gpsStatus.time.year, gpsStatus.time.month,
                                      gpsStatus.time.day, gpsStatus.time.hour,
                                      gpsStatus.time.minute, gpsStatus.time.second);
    lastGPSUpdateMicros = micros();
    lastGPSSecondMillis = millis();
    gpsStatus.lastUpdate = millis();
    gpsFixSeen = true;

    Debug.printf(2, "GPS Time: %s %s, Lat: %.6f, Lon: %.6f\n",
                 getGPSDateString().c_str(), getGPSTimeString().c_str(),
                 gpsStatus.latitude, gpsStatus.longitude);
  }
}

static void parseGPGGA(const char* sentence) {
  char* p = (char*)sentence;
  int fieldIndex = 0;
  char field[20];
  int fieldLen = 0;

  while (*p) {
    if (*p == ',' || *p == '*') {
      field[fieldLen] = '\0';
      switch (fieldIndex) {
        case 7:
          if (fieldLen > 0) gpsStatus.satellites = atoi(field);
          break;
        case 8:
          if (fieldLen > 0) gpsStatus.hdop = atof(field);
          break;
        case 9:
          if (fieldLen > 0) gpsStatus.altitude = atof(field);
          break;
      }
      fieldIndex++;
      fieldLen = 0;
    } else {
      if (fieldLen < sizeof(field) - 1) {
        field[fieldLen++] = *p;
      }
    }
    p++;
  }
}

// Parse GPGSV sentence to get satellites in view
static void parseGPGSV(const char* sentence) {
  char* p = (char*)sentence;
  int fieldIndex = 0;
  char field[20];
  int fieldLen = 0;

  while (*p) {
    if (*p == ',' || *p == '*') {
      field[fieldLen] = '\0';
      // Field 3 contains the total number of satellites in view
      if (fieldIndex == 3) {
        if (fieldLen > 0) gpsStatus.satellites_in_view = atoi(field);
        return;  // We only need this field
      }
      fieldIndex++;
      fieldLen = 0;
    } else {
      if (fieldLen < sizeof(field) - 1) {
        field[fieldLen++] = *p;
      }
    }
    p++;
  }
}

static double parseLatLon(const char* str, char dir) {
  if (strlen(str) == 0) return 0.0;
  const char* dot = strchr(str, '.');
  if (!dot) return 0.0;

  int degLen = (dot - str) - 2;
  if (degLen < 1 || degLen > 3) return 0.0;

  char degStr[4] = "";
  strncpy(degStr, str, degLen);
  degStr[degLen] = '\0';

  double degrees = atof(degStr);
  double minutes = atof(str + degLen);
  double result = degrees + (minutes / 60.0);

  if (dir == 'S' || dir == 'W') result = -result;
  return result;
}

static uint32_t dateTimeToUnix(uint16_t year, uint8_t month, uint8_t day,
                                uint8_t hour, uint8_t minute, uint8_t second) {
  static const uint16_t daysBeforeMonth[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
  uint32_t days = 0;

  for (uint16_t y = 1970; y < year; y++) {
    days += 365;
    if ((y % 4 == 0 && y % 100 != 0) || (y % 400 == 0)) days++;
  }

  days += daysBeforeMonth[month - 1];
  if (month > 2 && ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0))) days++;
  days += day - 1;

  uint32_t unixTime = days * 86400UL;
  unixTime += hour * 3600UL;
  unixTime += minute * 60UL;
  unixTime += second;

  return unixTime;
}
