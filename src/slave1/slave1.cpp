/*
 * ============================================================================
 * SISTEM MONITORING BANJIR MULTI-MCU — SLAVE 1 (Arduino Nano ATmega328P)
 * Arsitektur Protokol: FloodLink v3 (@TIPE|ID|KEY=VALUE#CRC8)
 * Desain Tampilan    : Ramah Pengguna (Tanpa Kata "ERROR" saat Tanpa Objek)
 * ============================================================================
 * Pemetaan Pin sesuai PCB:
 *   D0 (RX)  <- TX Master ESP32-S3
 *   D1 (TX)  -> Pembagi Tegangan (1.5k / 2.7k) -> RX Master ESP32-S3
 *   D3       -> LED Hijau  (AMAN / Kedip Pelan saat SIAGA)
 *   D4       -> LED Kuning (WASPADA)
 *   D5       -> LED Merah  (BAHAYA)
 *   D6       -> Basis Transistor NPN (1k) -> Buzzer
 *   D7       -> Tombol 1: Klik = Mode SENSOR <-> POTENSIO | Tahan 2s = Kalibrasi D0
 *   D8       -> Tombol 2: Klik = Ganti Halaman LCD (0..2) | Tahan 2s = Tes Indikator
 *   D9       -> Tombol 3: Klik = Senyapkan Buzzer (Mute 30 detik / Batal)
 *   A0       -> Potensiometer 1: Simulasi Tinggi Air (0 .. D0 mm)
 *   A1       -> Potensiometer 2: Simulasi Kelembapan (0 .. 100 %)
 *   A4 / A5  -> Bus I2C (LCD 16x2, Sensor Jarak VL53L0X, Sensor BME280)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <VL53L0X.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>

#include "Protocol.h"
#include "EnvSensor.h"

// ==================== IDENTITAS NODE =====================
static const uint8_t NODE_ID           = 1;      // 1 = Slave 1, 2 = Slave 2
static const bool    BUZZER_ACTIVE_LOW = false;

// ==================== DEFINISI PIN =======================
static const uint8_t PIN_LED_GREEN  = 3;
static const uint8_t PIN_LED_YELLOW = 4;
static const uint8_t PIN_LED_RED    = 5;
static const uint8_t PIN_BUZZER     = 6;
static const uint8_t PIN_BTN_MODE   = 7;
static const uint8_t PIN_BTN_PAGE   = 8;
static const uint8_t PIN_BTN_MUTE   = 9;
static const uint8_t PIN_POT_WATER  = A0;
static const uint8_t PIN_POT_HUM    = A1;

// ==================== PENYIMPANAN EEPROM =================
struct StoredConfig {
  uint16_t signature;     // Penanda validasi EEPROM (0xF10D)
  uint16_t d0Mm;          // Jarak sensor ke dasar wadah kosong (mm)
  uint16_t warnMm;        // Batas tinggi air WASPADA (mm)
  uint16_t dangerMm;      // Batas tinggi air BAHAYA (mm)
  uint8_t  activeBuzzer;  // 1 = Buzzer DC Aktif, 0 = Buzzer Pasif (2 kHz)
  uint8_t  crc;
};

static StoredConfig cfg = { 0xF10D, 500, 150, 300, 1, 0 };

// ==================== OBJEK PERANGKAT ====================
VL53L0X                tofSensor;
EnvSensor              envSensor;
hd44780_I2Cexp         lcd;
FloodLink::StreamDecoder linkDecoder;

// ==================== VARIABEL STATE =====================
uint8_t currentMode = FloodLink::MODE_SENSOR;
uint8_t waterStatus = FloodLink::STATUS_SIAGA;
uint8_t buzzerMode  = FloodLink::BUZZ_AUTO;

bool lcdReady   = false;
bool tofReady   = false;
bool objInView  = false;  // true = ada permukaan dalam rentang 30..2000 mm
bool envReady   = false;

// Data mentah sensor jarak (filter median 3 sampel)
uint16_t distWindow[3]   = {0, 0, 0};
uint8_t  distWinIdx      = 0;
uint8_t  distWinCount    = 0;
uint8_t  noObjectStreak  = 0;
int16_t  rawDistMm       = FloodLink::DIST_SCANNING;

// Data mentah sensor lingkungan
int16_t  rawTempC10      = 0;
int16_t  rawHumP10       = -1;
uint16_t rawPressHpa     = 0;

// Pembacaan potensiometer (0..100 %)
uint8_t potWaterPct = 0;
uint8_t potHumPct   = 0;

// Nilai simulasi dari Dashboard Web
uint16_t webHeightMm = 0;
int16_t  webHumP10   = 650;  // 65.0 %

// Nilai efektif yang ditampilkan ke LCD, LED, Buzzer, & Master
int16_t  effDistMm   = FloodLink::DIST_SCANNING;
uint16_t effHeightMm = 0;
int16_t  effTempC10  = 0;
int16_t  effHumP10   = -1;
uint16_t effPressHpa = 0;

// Status alarm & pewaktu
bool     buzzerActive = false;
uint32_t muteUntilMs  = 0;
uint32_t testUntilMs  = 0;

struct ButtonTracker {
  uint8_t  pin;
  bool     lastRaw;
  bool     stable;
  bool     longHandled;
  uint32_t bounceMs;
  uint32_t downMs;
};

ButtonTracker buttons[3] = {
  { PIN_BTN_MODE, true, true, false, 0, 0 },
  { PIN_BTN_PAGE, true, true, false, 0, 0 },
  { PIN_BTN_MUTE, true, true, false, 0, 0 }
};

uint8_t  lcdPage       = 0;
uint32_t lastTofMs     = 0;
uint32_t lastTofReply  = 0;
uint32_t lastEnvMs     = 0;
uint32_t lastPotMs     = 0;
uint32_t lastLcdMs     = 0;
uint32_t lastTelMs     = 0;
uint32_t lastRecoverMs = 0;
bool     instantPush   = true;

// ==================== MANAJEMEN EEPROM ===================
uint8_t computeConfigCrc(const StoredConfig& c) {
  return FloodLink::computeCrc8((const char*)&c, sizeof(StoredConfig) - 1);
}

bool validateConfig(const StoredConfig& c) {
  return c.d0Mm >= 100 && c.d0Mm <= 2000 &&
         c.warnMm >= 10 && c.warnMm < c.dangerMm &&
         c.dangerMm <= (c.d0Mm - 20) &&
         c.activeBuzzer <= 1;
}

void saveConfigToEeprom() {
  cfg.signature = 0xF10D;
  cfg.crc       = computeConfigCrc(cfg);
  EEPROM.put(0, cfg);
}

void loadConfigFromEeprom() {
  StoredConfig stored;
  EEPROM.get(0, stored);
  if (stored.signature == 0xF10D &&
      stored.crc == computeConfigCrc(stored) &&
      validateConfig(stored)) {
    cfg = stored;
  } else {
    saveConfigToEeprom();
  }
}

// ==================== AKUISISI SENSOR ====================
void configureI2cBus() {
  // Pastikan pull-up internal SDA/SCL aktif agar bus I2C tidak pernah menggantung (hang)
  // walaupun salah satu modul I2C pada Slave belum terpasang
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  Wire.clearWireTimeoutFlag();
}

bool probeI2cBusHealthy() {
  // Cek cepat apakah jalur SDA/SCL tertahan LOW (short/floating tanpa pull-up)
  if (digitalRead(SDA) == LOW || digitalRead(SCL) == LOW) {
    return false;
  }
  return true;
}

bool probeAnyLcdAddress() {
  if (!probeI2cBusHealthy()) return false;
  static const uint8_t LCD_ADDRS[] = { 0x27, 0x3F, 0x20, 0x38 };
  for (uint8_t i = 0; i < sizeof(LCD_ADDRS); ++i) {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(LCD_ADDRS[i]);
    uint8_t err = Wire.endTransmission();
    if (!Wire.getWireTimeoutFlag() && err == 0) {
      return true;
    }
  }
  return false;
}

void initDistanceSensor() {
  if (!probeI2cBusHealthy()) {
    tofReady = false;
    rawDistMm = FloodLink::DIST_SCANNING;
    return;
  }
  Wire.clearWireTimeoutFlag();
  tofSensor.setTimeout(150);
  tofReady = tofSensor.init();
  if (tofReady) {
    tofReady = tofSensor.setMeasurementTimingBudget(33000);
    if (tofReady) tofSensor.startContinuous(100);
  }
  if (Wire.getWireTimeoutFlag() || tofSensor.last_status != 0) {
    tofReady = false;
  }
  objInView      = false;
  distWinCount   = 0;
  distWinIdx     = 0;
  noObjectStreak = 0;
  rawDistMm      = tofReady ? FloodLink::DIST_NO_OBJECT : FloodLink::DIST_SCANNING;
  lastTofReply   = millis();
}

uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) b = a;
  return b;
}

void sampleDistanceSensor(uint32_t now) {
  if (now - lastTofMs < 40) return;
  lastTofMs = now;
  if (!tofReady) {
    rawDistMm = FloodLink::DIST_SCANNING;
    objInView = false;
    return;
  }

  uint8_t irqStatus = tofSensor.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tofSensor.last_status != 0) {
    tofReady  = false;
    objInView = false;
    rawDistMm = FloodLink::DIST_SCANNING;
    return;
  }

  if (irqStatus & 0x07) {
    uint16_t mm = tofSensor.readRangeContinuousMillimeters();
    lastTofReply = now;

    if (tofSensor.timeoutOccurred() || tofSensor.last_status != 0) {
      tofReady  = false;
      objInView = false;
      rawDistMm = FloodLink::DIST_SCANNING;
      return;
    }

    // Jika jarak terukur dalam rentang 30..2000 mm -> objek permukaan terdeteksi
    if (mm >= 30 && mm <= 2000) {
      noObjectStreak = 0;
      distWindow[distWinIdx] = mm;
      distWinIdx = (distWinIdx + 1) % 3;
      if (distWinCount < 3) distWinCount++;

      rawDistMm = (distWinCount == 3)
                      ? (int16_t)medianOf3(distWindow[0], distWindow[1], distWindow[2])
                      : (int16_t)mm;
      objInView = true;
    } else {
      // Nilai > 2000 mm (misal 8190/8191) berarti ruang di depan sensor kosong
      // (tidak ada objek pantul) -> BUKAN error, melainkan kondisi kosong/aman!
      if (noObjectStreak < 10) noObjectStreak++;
      if (noObjectStreak >= 2) {
        objInView    = false;
        distWinCount = 0;
        distWinIdx   = 0;
        rawDistMm    = FloodLink::DIST_NO_OBJECT;
      }
    }
  }

  if (now - lastTofReply > 900) {
    tofReady  = false;
    objInView = false;
    rawDistMm = FloodLink::DIST_SCANNING;
  }
}

void samplePotentiometers(uint32_t now) {
  if (now - lastPotMs < 80) return;
  lastPotMs = now;

  uint16_t accWater = 0, accHum = 0;
  for (uint8_t i = 0; i < 4; ++i) {
    accWater += analogRead(PIN_POT_WATER);
    accHum   += analogRead(PIN_POT_HUM);
  }
  potWaterPct = (uint8_t)(((uint32_t)(accWater / 4) * 100UL) / 1023UL);
  potHumPct   = (uint8_t)(((uint32_t)(accHum / 4) * 100UL) / 1023UL);
}

// ==================== LOGIKA STATUS & AKTUATOR ===========
bool isMuteActive(uint32_t now) {
  return muteUntilMs != 0 && (int32_t)(muteUntilMs - now) > 0;
}

void driveBuzzer(bool turnOn) {
  if (turnOn == buzzerActive) return;
  buzzerActive = turnOn;
  uint8_t levelOff = BUZZER_ACTIVE_LOW ? HIGH : LOW;
  uint8_t levelOn  = BUZZER_ACTIVE_LOW ? LOW  : HIGH;

  if (!turnOn) {
    noTone(PIN_BUZZER);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, levelOff);
  } else if (cfg.activeBuzzer) {
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, levelOn);
  } else {
    tone(PIN_BUZZER, 2000);
  }
}

void evaluateWaterAndOutputs(uint32_t now) {
  bool readyForLevel = true;

  if (currentMode == FloodLink::MODE_SENSOR) {
    effTempC10  = envReady ? rawTempC10  : 0;
    effHumP10   = envReady ? rawHumP10   : -1;
    effPressHpa = envReady ? rawPressHpa : 0;

    if (!tofReady) {
      // Sensor sedang memindai bus I2C -> masuk mode SIAGA (bukan ERROR)
      effDistMm     = FloodLink::DIST_SCANNING;
      effHeightMm   = 0;
      readyForLevel = false;
    } else if (!objInView || rawDistMm >= (int16_t)cfg.d0Mm) {
      // Objek tidak terdeteksi di dekat sensor atau lebih jauh dari dasar wadah -> Air 0 mm (AMAN)
      effDistMm   = objInView ? rawDistMm : FloodLink::DIST_NO_OBJECT;
      effHeightMm = 0;
    } else {
      effDistMm   = rawDistMm;
      effHeightMm = cfg.d0Mm - (uint16_t)rawDistMm;
    }
  } else if (currentMode == FloodLink::MODE_POTENSIO) {
    effHeightMm = (uint16_t)(((uint32_t)potWaterPct * cfg.d0Mm) / 100UL);
    effDistMm   = (int16_t)(cfg.d0Mm - effHeightMm);
    effTempC10  = envReady ? rawTempC10  : 280;
    effHumP10   = (int16_t)potHumPct * 10;
    effPressHpa = envReady ? rawPressHpa : 1010;
  } else {
    effHeightMm = (webHeightMm <= cfg.d0Mm) ? webHeightMm : cfg.d0Mm;
    effDistMm   = (int16_t)(cfg.d0Mm - effHeightMm);
    effTempC10  = envReady ? rawTempC10  : 280;
    effHumP10   = webHumP10;
    effPressHpa = envReady ? rawPressHpa : 1010;
  }

  // Klasifikasi status air dengan histeresis 10 mm agar transisi mulus
  const uint16_t hyst = 10;
  if (!readyForLevel) {
    waterStatus = FloodLink::STATUS_SIAGA;
  } else if (effHeightMm >= cfg.dangerMm) {
    waterStatus = FloodLink::STATUS_BAHAYA;
  } else if (waterStatus == FloodLink::STATUS_BAHAYA &&
             cfg.dangerMm > hyst && effHeightMm >= (cfg.dangerMm - hyst)) {
    waterStatus = FloodLink::STATUS_BAHAYA;
  } else if (effHeightMm >= cfg.warnMm) {
    waterStatus = FloodLink::STATUS_WASPADA;
  } else if (waterStatus == FloodLink::STATUS_WASPADA &&
             cfg.warnMm > hyst && effHeightMm >= (cfg.warnMm - hyst)) {
    waterStatus = FloodLink::STATUS_WASPADA;
  } else {
    waterStatus = FloodLink::STATUS_AMAN;
  }

  // Mode uji indikator (tahan tombol D8 selama 2 detik)
  if (testUntilMs != 0 && (int32_t)(testUntilMs - now) > 0) {
    bool pulse = ((now / 200) % 2) == 0;
    digitalWrite(PIN_LED_GREEN,  pulse);
    digitalWrite(PIN_LED_YELLOW, pulse);
    digitalWrite(PIN_LED_RED,    pulse);
    driveBuzzer(pulse);
    return;
  }
  testUntilMs = 0;

  // Kontrol 3 LED: saat SIAGA, LED Hijau berkedip lembut (tanda memantau)
  bool standbyPulse = (waterStatus == FloodLink::STATUS_SIAGA) && ((now % 1200) < 600);
  digitalWrite(PIN_LED_GREEN,  (waterStatus == FloodLink::STATUS_AMAN) || standbyPulse);
  digitalWrite(PIN_LED_YELLOW, (waterStatus == FloodLink::STATUS_WASPADA));
  digitalWrite(PIN_LED_RED,    (waterStatus == FloodLink::STATUS_BAHAYA));

  // Kontrol Buzzer
  if (buzzerMode == FloodLink::BUZZ_FORCE_ON) {
    driveBuzzer(true);
  } else if (buzzerMode == FloodLink::BUZZ_FORCE_OFF) {
    driveBuzzer(false);
  } else {
    bool dangerBeep = (waterStatus == FloodLink::STATUS_BAHAYA) &&
                      !isMuteActive(now) &&
                      ((now % 1000) < 500);
    driveBuzzer(dangerBeep);
  }
}

// ==================== PROTOKOL FLOODLINK =================
void publishTelemetry(uint32_t now) {
  uint8_t flags = 0;
  if (tofReady)            flags |= FloodLink::FLAG_TOF_READY;
  if (objInView)           flags |= FloodLink::FLAG_OBJ_IN_VIEW;
  if (envReady)            flags |= FloodLink::FLAG_ENV_READY;
  if (lcdReady)            flags |= FloodLink::FLAG_LCD_READY;
  if (isMuteActive(now))   flags |= FloodLink::FLAG_MUTED;
  if (buzzerActive)        flags |= FloodLink::FLAG_BUZZING;

  char body[116];
  snprintf(body, sizeof(body),
           "M=%u,S=%u,D=%d,H=%u,T=%d,R=%d,P=%u,A0=%u,A1=%u,F=%u,D0=%u,W=%u,B=%u",
           (unsigned)currentMode,
           (unsigned)waterStatus,
           (int)effDistMm,
           (unsigned)effHeightMm,
           (int)effTempC10,
           (int)effHumP10,
           (unsigned)effPressHpa,
           (unsigned)potWaterPct,
           (unsigned)potHumPct,
           (unsigned)flags,
           (unsigned)cfg.d0Mm,
           (unsigned)cfg.warnMm,
           (unsigned)cfg.dangerMm);

  FloodLink::sendPacket(Serial, "TEL", NODE_ID, body);
}

void sendAckPacket(const char* cmdKey, const char* result) {
  char body[40];
  snprintf(body, sizeof(body), "%s=%s", cmdKey, result);
  FloodLink::sendPacket(Serial, "ACK", NODE_ID, body);
}

void processCommandPacket(const FloodLink::DecodedPacket& pkt, uint32_t now) {
  if (strcmp(pkt.type, "CMD") != 0) return;
  if (pkt.nodeId != NODE_ID && pkt.nodeId != FloodLink::BROADCAST_ID) return;

  char buf[96];
  strncpy(buf, pkt.body, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* eq = strchr(buf, '=');
  if (!eq) return;
  *eq = '\0';
  const char* key = buf;
  char* val       = eq + 1;

  if (strcmp(key, "PING") == 0 || strcmp(key, "GET") == 0) {
    publishTelemetry(now);
    return;
  }

  if (strcmp(key, "MODE") == 0) {
    int m = atoi(val);
    if (m >= 0 && m <= 2) {
      currentMode = (uint8_t)m;
      buzzerMode  = FloodLink::BUZZ_AUTO;
      sendAckPacket("MODE", "OK");
      instantPush = true;
    } else {
      sendAckPacket("MODE", "TOLAK");
    }
    return;
  }

  if (strcmp(key, "SIM") == 0) {
    char* comma = strchr(val, ',');
    if (comma) {
      *comma = '\0';
      int h  = atoi(val);
      int rh = atoi(comma + 1);
      if (h >= 0 && h <= 2000 && rh >= 0 && rh <= 100) {
        webHeightMm = (uint16_t)h;
        webHumP10   = (int16_t)(rh * 10);
        currentMode = FloodLink::MODE_SIM_WEB;
        sendAckPacket("SIM", "OK");
        instantPush = true;
        return;
      }
    }
    sendAckPacket("SIM", "TOLAK");
    return;
  }

  if (strcmp(key, "MUTE") == 0) {
    int sec = atoi(val);
    if (sec >= 0 && sec <= 120) {
      muteUntilMs = (sec == 0) ? 0 : (now + (uint32_t)sec * 1000UL);
      sendAckPacket("MUTE", "OK");
      instantPush = true;
    } else {
      sendAckPacket("MUTE", "TOLAK");
    }
    return;
  }

  if (strcmp(key, "BUZZ") == 0) {
    int b = atoi(val);
    if (b >= 0 && b <= 2) {
      buzzerMode = (uint8_t)b;
      sendAckPacket("BUZZ", "OK");
      instantPush = true;
    } else {
      sendAckPacket("BUZZ", "TOLAK");
    }
    return;
  }

  if (strcmp(key, "CAL") == 0) {
    if (tofReady && objInView && rawDistMm >= 100 && rawDistMm <= 2000) {
      StoredConfig next = cfg;
      next.d0Mm = (uint16_t)rawDistMm;
      if (validateConfig(next)) {
        cfg = next;
        saveConfigToEeprom();
        sendAckPacket("CAL", "OK");
        instantPush = true;
        return;
      }
    }
    sendAckPacket("CAL", "BELUM_SIAP");
    return;
  }

  if (strcmp(key, "CFG") == 0) {
    char* t1 = strtok(val, ",");
    char* t2 = strtok(nullptr, ",");
    char* t3 = strtok(nullptr, ",");
    char* t4 = strtok(nullptr, ",");
    if (t1 && t2 && t3 && t4) {
      StoredConfig next = cfg;
      next.d0Mm         = (uint16_t)atoi(t1);
      next.warnMm       = (uint16_t)atoi(t2);
      next.dangerMm     = (uint16_t)atoi(t3);
      next.activeBuzzer = (uint8_t)atoi(t4);
      if (validateConfig(next)) {
        cfg = next;
        saveConfigToEeprom();
        sendAckPacket("CFG", "OK");
        instantPush = true;
        return;
      }
    }
    sendAckPacket("CFG", "TOLAK");
  }
}

void pollSerialLink(uint32_t now) {
  FloodLink::DecodedPacket pkt;
  while (Serial.available()) {
    uint8_t ch = (uint8_t)Serial.read();
    if (linkDecoder.pollByte(ch, now, pkt)) {
      processCommandPacket(pkt, now);
    }
  }
}

// ==================== INPUT 3 TOMBOL =====================
void handleShortPress(uint8_t idx, uint32_t now) {
  if (idx == 0) {
    currentMode = (currentMode == FloodLink::MODE_POTENSIO)
                      ? FloodLink::MODE_SENSOR
                      : FloodLink::MODE_POTENSIO;
    buzzerMode  = FloodLink::BUZZ_AUTO;
    instantPush = true;
  } else if (idx == 1) {
    lcdPage = (lcdPage + 1) % 3;
  } else if (idx == 2) {
    muteUntilMs = isMuteActive(now) ? 0 : (now + 30000UL);
    instantPush = true;
  }
}

void handleLongPress(uint8_t idx, uint32_t now) {
  if (idx == 0) {
    if (tofReady && objInView && rawDistMm >= 100 && rawDistMm <= 2000) {
      StoredConfig next = cfg;
      next.d0Mm = (uint16_t)rawDistMm;
      if (validateConfig(next)) {
        cfg = next;
        saveConfigToEeprom();
        instantPush = true;
      }
    }
  } else if (idx == 1) {
    testUntilMs = now + 1200UL;
  }
}

void pollButtons(uint32_t now) {
  for (uint8_t i = 0; i < 3; ++i) {
    bool raw = (digitalRead(buttons[i].pin) == HIGH);
    if (raw != buttons[i].lastRaw) {
      buttons[i].lastRaw  = raw;
      buttons[i].bounceMs = now;
    }
    if (raw != buttons[i].stable && (now - buttons[i].bounceMs) >= 35) {
      buttons[i].stable = raw;
      if (!raw) {
        buttons[i].downMs      = now;
        buttons[i].longHandled = false;
      } else if (!buttons[i].longHandled) {
        handleShortPress(i, now);
      }
    }
    if (!buttons[i].stable && !buttons[i].longHandled && (now - buttons[i].downMs) >= 1800) {
      buttons[i].longHandled = true;
      handleLongPress(i, now);
    }
  }
}

// ==================== TAMPILAN LCD 16x2 ==================
// Seluruh tampilan dirancang ramah tanpa kata "ERROR"
void writeLcdLine(uint8_t row, const char* text) {
  char padded[17];
  memset(padded, ' ', 16);
  size_t n = strlen(text);
  if (n > 16) n = 16;
  memcpy(padded, text, n);
  padded[16] = '\0';
  lcd.setCursor(0, row);
  lcd.print(padded);
}

void renderLcdScreen(uint32_t now) {
  if (!lcdReady) return;

  char rowBuf[20];
  const char* tag = (currentMode == FloodLink::MODE_SENSOR)   ? "SNS"
                  : (currentMode == FloodLink::MODE_POTENSIO) ? "POT"
                                                              : "WEB";

  if (lcdPage == 0) {
    // Halaman 0: Tinggi Air & Status Banjir
    if (waterStatus == FloodLink::STATUS_SIAGA) {
      snprintf(rowBuf, sizeof(rowBuf), "S%u H:Siaga  %s", NODE_ID, tag);
      writeLcdLine(0, rowBuf);
      writeLcdLine(1, isMuteActive(now) ? "SIAGA [SENYAP]" : "SIAGA - Memindai");
    } else {
      snprintf(rowBuf, sizeof(rowBuf), "S%u H:%u.%ucm %s",
               NODE_ID, effHeightMm / 10, effHeightMm % 10, tag);
      writeLcdLine(0, rowBuf);

      if (isMuteActive(now)) {
        snprintf(rowBuf, sizeof(rowBuf), "%s [SENYAP]", FloodLink::statusToText(waterStatus));
      } else if (currentMode == FloodLink::MODE_SENSOR && effDistMm == FloodLink::DIST_NO_OBJECT) {
        strcpy(rowBuf, "AMAN - Kosong");
      } else {
        snprintf(rowBuf, sizeof(rowBuf), "STATUS: %s", FloodLink::statusToText(waterStatus));
      }
      writeLcdLine(1, rowBuf);
    }
  } else if (lcdPage == 1) {
    // Halaman 1: Suhu, Tekanan Udara, & Kelembapan
    if (envReady || currentMode != FloodLink::MODE_SENSOR) {
      snprintf(rowBuf, sizeof(rowBuf), "T:%d.%dC P:%uhP",
               effTempC10 / 10, abs(effTempC10 % 10), effPressHpa);
    } else {
      strcpy(rowBuf, "Lingk: Memindai");
    }
    writeLcdLine(0, rowBuf);

    if (effHumP10 >= 0) {
      snprintf(rowBuf, sizeof(rowBuf), "RH:%d.%d%% M:%s",
               effHumP10 / 10, abs(effHumP10 % 10), tag);
    } else {
      snprintf(rowBuf, sizeof(rowBuf), "RH: Siaga  M:%s", tag);
    }
    writeLcdLine(1, rowBuf);
  } else {
    // Halaman 2: Posisi Potensiometer & Konfigurasi Ambang
    snprintf(rowBuf, sizeof(rowBuf), "A0:%u%% A1:%u%%", potWaterPct, potHumPct);
    writeLcdLine(0, rowBuf);
    snprintf(rowBuf, sizeof(rowBuf), "D0:%u W%u B%u", cfg.d0Mm, cfg.warnMm, cfg.dangerMm);
    writeLcdLine(1, rowBuf);
  }

  if (Wire.getWireTimeoutFlag()) lcdReady = false;
}

// ==================== SETUP & LOOP UTAMA =================
void setup() {
  pinMode(PIN_LED_GREEN,  OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED,    OUTPUT);
  pinMode(PIN_BUZZER,     OUTPUT);

  digitalWrite(PIN_LED_GREEN,  LOW);
  digitalWrite(PIN_LED_YELLOW, LOW);
  digitalWrite(PIN_LED_RED,    LOW);
  digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_LOW ? HIGH : LOW);

  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  pinMode(PIN_BTN_PAGE, INPUT_PULLUP);
  pinMode(PIN_BTN_MUTE, INPUT_PULLUP);

  Serial.begin(FloodLink::UART_BAUD);
  loadConfigFromEeprom();

  Wire.begin();
  configureI2cBus();

  // Kirim paket tanda hidup awal segera setelah Serial siap, bahkan sebelum inisialisasi I2C!
  publishTelemetry(millis());

  lcdReady = probeAnyLcdAddress() && (lcd.begin(16, 2) == 0);
  configureI2cBus();
  if (lcdReady) {
    lcd.backlight();
    writeLcdLine(0, "FLOOD MONITOR");
    char sub[17];
    snprintf(sub, sizeof(sub), "NODE SLAVE %u OK", NODE_ID);
    writeLcdLine(1, sub);
  }

  envReady = probeI2cBusHealthy() ? envSensor.begin() : false;
  initDistanceSensor();
  lastRecoverMs = millis();
}

void loop() {
  uint32_t now = millis();

  pollSerialLink(now);
  pollButtons(now);
  samplePotentiometers(now);
  sampleDistanceSensor(now);

  if (now - lastEnvMs >= 1000) {
    lastEnvMs = now;
    envReady  = envSensor.readSample(rawTempC10, rawHumP10, rawPressHpa);
    if (!envReady) envSensor.ready = false;
  }

  evaluateWaterAndOutputs(now);

  if (now - lastLcdMs >= 300) {
    lastLcdMs = now;
    renderLcdScreen(now);
  }

  // Pemulihan otomatis perangkat I2C setiap 5 detik tanpa memblokir sistem
  if (now - lastRecoverMs >= 5000) {
    lastRecoverMs = now;
    configureI2cBus();
    if (!tofReady) initDistanceSensor();
    if (!envSensor.ready && probeI2cBusHealthy()) envReady = envSensor.begin();
    if (!lcdReady && probeAnyLcdAddress()) {
      lcdReady = (lcd.begin(16, 2) == 0);
      configureI2cBus();
      if (lcdReady) lcd.backlight();
    }
  }

  if (Wire.getWireTimeoutFlag()) {
    tofReady        = false;
    objInView       = false;
    envReady        = false;
    envSensor.ready = false;
    Wire.clearWireTimeoutFlag();
  }

  // Kirim paket telemetri tiap 1 detik atau seketika saat ada perubahan perintah/tombol
  if (instantPush || (now - lastTelMs >= 1000)) {
    lastTelMs   = now;
    instantPush = false;
    publishTelemetry(now);
  }
}
