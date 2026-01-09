#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

/*
  RTC writer board for M5Stamp S3.
  Wire0: SDA GPIO6, SCL GPIO7 -> PCF8563 (local RTC).
  Wire1: SDA GPIO39, SCL GPIO40 -> OLED + RX8010SJ (target RTC).
  I2C frequency: 200 kHz on both buses.
  Sync condition: update RX8010SJ only when |diff| > 300 sec (5 min).
*/

// ---- CONFIG -------------------------------------------------------------
// Set to the 7-bit I2C address of RX8010SJ on your board (no 8-bit shift).
#define RX8010_I2C_ADDR (0x32)

// Fixed I2C frequency for both buses.
#define I2C_FREQ_HZ (200000UL)

// Probe interval for RX8010SJ address (ms). Keep small, avoid full bus scan.
#define SCAN_INTERVAL_MS (1000UL)

// Sync only when absolute time difference exceeds this threshold (sec).
#define SYNC_THRESHOLD_SEC (300L)

// Minimum time after a successful sync before next sync attempt (ms).
#define SYNC_COOLDOWN_MS (30000UL)

// I2C reliability settings.
#define I2C_RETRY_COUNT (3)
#define I2C_RETRY_DELAY_MS (10)
#define I2C_TIMEOUT_MS (50)

// OLED settings (Wire1). Typical 0x3C for SSD1306.
#define OLED_I2C_ADDR (0x3C)
#define OLED_WIDTH (128)
#define OLED_HEIGHT (64)
// ------------------------------------------------------------------------

#define PCF8563_I2C_ADDR (0x51)

#define PIN_WIRE0_SDA (6)
#define PIN_WIRE0_SCL (7)
#define PIN_WIRE1_SDA (39)
#define PIN_WIRE1_SCL (40)

TwoWire Wire0Bus(0);
TwoWire Wire1Bus(1);

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire1Bus, -1);

struct DateTime {
  int year;
  int month;
  int day;
  int hour;
  int minute;
  int second;
  int weekday; // 0=Sunday
};

struct SyncState {
  bool pcfOk;
  bool rxFound;
  bool rxOk;
  bool syncAttempted;
  bool syncOk;
  bool readbackOk;
  bool cooldownActive;
  int32_t diffSec;
  DateTime pcf;
  DateTime rx;
};

static DateTime g_compileTime;
static uint32_t g_lastScanMs = 0;
static uint32_t g_lastSyncMs = 0;
static bool g_wire0Ready = false;
static bool g_wire1Ready = false;
static bool g_oledReady = false;

static uint8_t decToBcd(int value) {
  return (uint8_t)(((value / 10) << 4) | (value % 10));
}

static int bcdToDec(uint8_t value) {
  return ((value >> 4) * 10) + (value & 0x0F);
}

static bool isLeapYear(int year) {
  if ((year % 400) == 0) {
    return true;
  }
  if ((year % 100) == 0) {
    return false;
  }
  return (year % 4) == 0;
}

static int daysInMonth(int year, int month) {
  static const int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month == 2 && isLeapYear(year)) {
    return 29;
  }
  return days[month - 1];
}

static int32_t daysSince2000(int year, int month, int day) {
  int32_t days = 0;
  for (int y = 2000; y < year; ++y) {
    days += isLeapYear(y) ? 366 : 365;
  }
  for (int m = 1; m < month; ++m) {
    days += daysInMonth(year, m);
  }
  days += (day - 1);
  return days;
}

static int64_t toEpochSeconds(const DateTime &dt) {
  int32_t days = daysSince2000(dt.year, dt.month, dt.day);
  return (int64_t)days * 86400 + (int64_t)dt.hour * 3600 + (int64_t)dt.minute * 60 + dt.second;
}

static int weekdayFromDate(int year, int month, int day) {
  static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  int y = year;
  if (month < 3) {
    y -= 1;
  }
  return (y + y / 4 - y / 100 + y / 400 + t[month - 1] + day) % 7;
}

static int monthFromString(const char *mon) {
  if (strcmp(mon, "Jan") == 0) return 1;
  if (strcmp(mon, "Feb") == 0) return 2;
  if (strcmp(mon, "Mar") == 0) return 3;
  if (strcmp(mon, "Apr") == 0) return 4;
  if (strcmp(mon, "May") == 0) return 5;
  if (strcmp(mon, "Jun") == 0) return 6;
  if (strcmp(mon, "Jul") == 0) return 7;
  if (strcmp(mon, "Aug") == 0) return 8;
  if (strcmp(mon, "Sep") == 0) return 9;
  if (strcmp(mon, "Oct") == 0) return 10;
  if (strcmp(mon, "Nov") == 0) return 11;
  if (strcmp(mon, "Dec") == 0) return 12;
  return 1;
}

static DateTime parseCompileDateTime() {
  DateTime dt = {};
  const char *date = __DATE__;
  const char *time = __TIME__;
  char mon[4] = {date[0], date[1], date[2], 0};
  dt.month = monthFromString(mon);
  dt.day = atoi(date + 4);
  dt.year = atoi(date + 7);
  dt.hour = atoi(time + 0);
  dt.minute = atoi(time + 3);
  dt.second = atoi(time + 6);
  dt.weekday = weekdayFromDate(dt.year, dt.month, dt.day);
  return dt;
}

static bool i2cWriteBytes(TwoWire &bus, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len) {
  for (int attempt = 0; attempt < I2C_RETRY_COUNT; ++attempt) {
    bus.beginTransmission(addr);
    bus.write(reg);
    bus.write(data, len);
    uint8_t status = bus.endTransmission();
    if (status == 0) {
      return true;
    }
    delay(I2C_RETRY_DELAY_MS);
  }
  return false;
}

static bool i2cReadBytes(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t *data, size_t len) {
  for (int attempt = 0; attempt < I2C_RETRY_COUNT; ++attempt) {
    bus.beginTransmission(addr);
    bus.write(reg);
    uint8_t status = bus.endTransmission(false);
    if (status == 0) {
      size_t readCount = bus.requestFrom((int)addr, (int)len, (int)true);
      if (readCount == len) {
        for (size_t i = 0; i < len; ++i) {
          data[i] = bus.read();
        }
        return true;
      }
      while (bus.available()) {
        bus.read();
      }
    } else {
      bus.endTransmission(true);
    }
    delay(I2C_RETRY_DELAY_MS);
  }
  return false;
}

static bool i2cProbe(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission() == 0);
}

static bool pcfWriteTime(const DateTime &dt) {
  if (!g_wire0Ready) {
    return false;
  }
  uint8_t ctrl[2] = {0x00, 0x00};
  if (!i2cWriteBytes(Wire0Bus, PCF8563_I2C_ADDR, 0x00, ctrl, sizeof(ctrl))) {
    return false;
  }
  uint8_t data[7];
  data[0] = decToBcd(dt.second) & 0x7F;
  data[1] = decToBcd(dt.minute) & 0x7F;
  data[2] = decToBcd(dt.hour) & 0x3F;
  data[3] = decToBcd(dt.day) & 0x3F;
  data[4] = decToBcd(dt.weekday) & 0x07;
  data[5] = decToBcd(dt.month) & 0x1F;
  data[6] = decToBcd(dt.year % 100);
  return i2cWriteBytes(Wire0Bus, PCF8563_I2C_ADDR, 0x02, data, sizeof(data));
}

static bool pcfReadTime(DateTime &dt) {
  if (!g_wire0Ready) {
    return false;
  }
  uint8_t data[7];
  if (!i2cReadBytes(Wire0Bus, PCF8563_I2C_ADDR, 0x02, data, sizeof(data))) {
    return false;
  }
  dt.second = bcdToDec(data[0] & 0x7F);
  dt.minute = bcdToDec(data[1] & 0x7F);
  dt.hour = bcdToDec(data[2] & 0x3F);
  dt.day = bcdToDec(data[3] & 0x3F);
  dt.weekday = bcdToDec(data[4] & 0x07);
  dt.month = bcdToDec(data[5] & 0x1F);
  dt.year = 2000 + bcdToDec(data[6]);
  return true;
}

static bool rxReadTime(DateTime &dt) {
  if (!g_wire1Ready) {
    return false;
  }
  uint8_t data[7];
  if (!i2cReadBytes(Wire1Bus, RX8010_I2C_ADDR, 0x00, data, sizeof(data))) {
    return false;
  }
  dt.second = bcdToDec(data[0] & 0x7F);
  dt.minute = bcdToDec(data[1] & 0x7F);
  dt.hour = bcdToDec(data[2] & 0x3F);
  dt.weekday = bcdToDec(data[3] & 0x07);
  dt.day = bcdToDec(data[4] & 0x3F);
  dt.month = bcdToDec(data[5] & 0x1F);
  dt.year = 2000 + bcdToDec(data[6]);
  return true;
}

static bool rxWriteTime(const DateTime &dt) {
  if (!g_wire1Ready) {
    return false;
  }
  uint8_t data[7];
  data[0] = decToBcd(dt.second) & 0x7F;
  data[1] = decToBcd(dt.minute) & 0x7F;
  data[2] = decToBcd(dt.hour) & 0x3F;
  data[3] = decToBcd(dt.weekday) & 0x07;
  data[4] = decToBcd(dt.day) & 0x3F;
  data[5] = decToBcd(dt.month) & 0x1F;
  data[6] = decToBcd(dt.year % 100);
  return i2cWriteBytes(Wire1Bus, RX8010_I2C_ADDR, 0x00, data, sizeof(data));
}

static void formatShort(const DateTime &dt, char *buf, size_t len) {
  snprintf(buf, len, "%02d/%02d %02d:%02d:%02d", dt.month, dt.day, dt.hour, dt.minute, dt.second);
}

static void formatLong(const DateTime &dt, char *buf, size_t len) {
  snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02d", dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second);
}

static void renderDisplay(const SyncState &st) {
  if (!g_oledReady) {
    return;
  }
  char line[24];
  char timeBuf[20];

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  formatShort(g_compileTime, timeBuf, sizeof(timeBuf));
  snprintf(line, sizeof(line), "Build: %s", timeBuf);
  display.setCursor(0, 0);
  display.print(line);

  if (st.pcfOk) {
    formatShort(st.pcf, timeBuf, sizeof(timeBuf));
    snprintf(line, sizeof(line), "PCF  : %s", timeBuf);
  } else {
    snprintf(line, sizeof(line), "PCF  : read err");
  }
  display.setCursor(0, 8);
  display.print(line);

  if (!st.rxFound) {
    snprintf(line, sizeof(line), "RX   : not found");
  } else if (!st.rxOk) {
    snprintf(line, sizeof(line), "RX   : read err");
  } else {
    formatShort(st.rx, timeBuf, sizeof(timeBuf));
    snprintf(line, sizeof(line), "RX   : %s", timeBuf);
  }
  display.setCursor(0, 16);
  display.print(line);

  if (st.pcfOk && st.rxOk) {
    int32_t diff = st.diffSec;
    int32_t diffMin = diff / 60;
    int32_t diffSec = diff % 60;
    snprintf(line, sizeof(line), "Diff : %ldm%02lds", (long)diffMin, (long)diffSec);
  } else {
    snprintf(line, sizeof(line), "Diff : ---");
  }
  display.setCursor(0, 24);
  display.print(line);

  if (!st.rxFound) {
    snprintf(line, sizeof(line), "SKIP : not found");
  } else if (!st.pcfOk || !st.rxOk) {
    snprintf(line, sizeof(line), "SKIP : read err");
  } else if (st.syncAttempted) {
    if (st.syncOk && st.readbackOk) {
      snprintf(line, sizeof(line), "SYNC : OK");
    } else {
      snprintf(line, sizeof(line), "SYNC : FAIL");
    }
  } else if (st.cooldownActive) {
    snprintf(line, sizeof(line), "SKIP : cooldown");
  } else {
    snprintf(line, sizeof(line), "SKIP : <=5min");
  }
  display.setCursor(0, 32);
  display.print(line);

  display.display();
}

static void logState(const SyncState &st) {
  char buf[32];
  Serial.println("--- RTC Sync Check ---");

  if (st.pcfOk) {
    formatLong(st.pcf, buf, sizeof(buf));
    Serial.print("PCF: ");
    Serial.println(buf);
  } else {
    Serial.println("PCF: read error");
  }

  if (!st.rxFound) {
    Serial.println("RX8010: not found");
    return;
  }

  if (st.rxOk) {
    formatLong(st.rx, buf, sizeof(buf));
    Serial.print("RX8010: ");
    Serial.println(buf);
  } else {
    Serial.println("RX8010: read error");
  }

  if (st.pcfOk && st.rxOk) {
    Serial.print("Diff (sec): ");
    Serial.println(st.diffSec);
  }

  if (st.syncAttempted) {
    Serial.print("SYNC attempted: ");
    Serial.println((st.syncOk && st.readbackOk) ? "OK" : "FAIL");
  } else if (st.cooldownActive) {
    Serial.println("SYNC skipped: cooldown");
  } else {
    Serial.println("SYNC skipped: threshold not met or missing data");
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  g_wire0Ready = Wire0Bus.begin(PIN_WIRE0_SDA, PIN_WIRE0_SCL);
  if (g_wire0Ready) {
    Wire0Bus.setClock(I2C_FREQ_HZ);
    Wire0Bus.setTimeout(I2C_TIMEOUT_MS);
  } else {
    Serial.println("Wire0 init failed");
  }

  g_wire1Ready = Wire1Bus.begin(PIN_WIRE1_SDA, PIN_WIRE1_SCL);
  if (g_wire1Ready) {
    Wire1Bus.setClock(I2C_FREQ_HZ);
    Wire1Bus.setTimeout(I2C_TIMEOUT_MS);
  } else {
    Serial.println("Wire1 init failed");
  }

  if (g_wire1Ready) {
    g_oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
    if (!g_oledReady) {
      Serial.println("OLED init failed");
    }
  } else {
    Serial.println("OLED skipped: Wire1 not ready");
  }

  g_compileTime = parseCompileDateTime();
  if (g_wire0Ready) {
    bool pcfInit = pcfWriteTime(g_compileTime);
    Serial.print("PCF init from compile time: ");
    Serial.println(pcfInit ? "OK" : "FAIL");
  } else {
    Serial.println("PCF init skipped: Wire0 not ready");
  }

  SyncState st = {};
  st.pcfOk = g_wire0Ready && pcfReadTime(st.pcf);
  renderDisplay(st);
}

void loop() {
  uint32_t now = millis();
  if ((uint32_t)(now - g_lastScanMs) < SCAN_INTERVAL_MS) {
    return;
  }
  g_lastScanMs = now;

  SyncState st = {};
  st.pcfOk = g_wire0Ready && pcfReadTime(st.pcf);
  st.rxFound = g_wire1Ready && i2cProbe(Wire1Bus, RX8010_I2C_ADDR);

  if (st.rxFound) {
    st.rxOk = rxReadTime(st.rx);
  }

  if (st.pcfOk && st.rxOk) {
    int64_t pcfEpoch = toEpochSeconds(st.pcf);
    int64_t rxEpoch = toEpochSeconds(st.rx);
    st.diffSec = (int32_t)((pcfEpoch > rxEpoch) ? (pcfEpoch - rxEpoch) : (rxEpoch - pcfEpoch));
    st.cooldownActive = ((uint32_t)(now - g_lastSyncMs) < SYNC_COOLDOWN_MS);

    if ((st.diffSec > SYNC_THRESHOLD_SEC) && !st.cooldownActive) {
      st.syncAttempted = true;
      st.syncOk = rxWriteTime(st.pcf);
      if (st.syncOk) {
        DateTime readback = {};
        if (rxReadTime(readback)) {
          int64_t rbEpoch = toEpochSeconds(readback);
          int64_t diff = (pcfEpoch > rbEpoch) ? (pcfEpoch - rbEpoch) : (rbEpoch - pcfEpoch);
          st.readbackOk = (diff <= 1);
          st.rx = readback;
        }
        if (st.readbackOk) {
          g_lastSyncMs = now;
        }
      }
    }
  }

  renderDisplay(st);
  logState(st);
}
