#pragma once
#include <Wire.h>
#include <math.h>

// ============================================================
// Driver ringan BME280 / BMP280 langsung via Wire (I2C)
// Hemat SRAM & Flash untuk Arduino Nano ATmega328P.
// Deteksi otomatis alamat 0x76 / 0x77 dan chip ID 0x60 (BME) / 0x58 (BMP).
// ============================================================

class EnvSensor {
  uint8_t address = 0;
  uint16_t t1 = 0, p1 = 0;
  int16_t t2 = 0, t3 = 0, p[8] = {}, h2 = 0, h4 = 0, h5 = 0;
  uint8_t h1 = 0, h3 = 0;
  int8_t h6 = 0;

  static uint16_t u16(const uint8_t* b) { return b[0] | ((uint16_t)b[1] << 8); }
  static int16_t signed12(uint16_t x) { return (x & 0x800) ? (int16_t)(x | 0xF000) : (int16_t)x; }

  bool readReg(uint8_t reg, uint8_t* data, uint8_t n) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, n) != n) {
      while (Wire.available()) Wire.read();
      return false;
    }
    for (uint8_t i = 0; i < n; ++i) data[i] = Wire.read();
    return true;
  }

  bool writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

public:
  uint8_t chipId = 0;  // 0x60 = BME280, 0x58 = BMP280
  bool ready = false;

  bool begin() {
    ready = false;
    chipId = 0;
    for (uint8_t a = 0x76; a <= 0x77; ++a) {
      address = a;
      uint8_t id = 0;
      if (readReg(0xD0, &id, 1) && (id == 0x60 || id == 0x58)) {
        chipId = id;
        break;
      }
    }
    if (!chipId || !writeReg(0xE0, 0xB6)) return false;
    delay(3);

    uint8_t status = 0;
    if (!readReg(0xF3, &status, 1) || (status & 1)) return false;

    uint8_t b[24];
    if (!readReg(0x88, b, 24)) return false;
    t1 = u16(b);
    t2 = (int16_t)u16(b + 2);
    t3 = (int16_t)u16(b + 4);
    p1 = u16(b + 6);
    for (uint8_t i = 0; i < 8; ++i) p[i] = (int16_t)u16(b + 8 + 2 * i);
    if (!t1 || !p1 || t1 == 65535 || p1 == 65535) return false;

    if (chipId == 0x60) {
      if (!readReg(0xA1, &h1, 1) || !readReg(0xE1, b, 7)) return false;
      h2 = (int16_t)u16(b);
      h3 = b[2];
      h4 = signed12(((uint16_t)b[3] << 4) | (b[4] & 0x0F));
      h5 = signed12(((uint16_t)b[5] << 4) | (b[4] >> 4));
      h6 = (int8_t)b[6];
      if (!writeReg(0xF2, 0x01)) return false;  // Humidity oversampling x1
    }

    // Normal mode, temp x1, press x1, standby 250ms
    ready = writeReg(0xF5, 0x60) && writeReg(0xF4, 0x27);
    return ready;
  }

  // tempC10 = suhu * 10 (misal 285 = 28.5 C)
  // humP10  = kelembapan * 10 (misal 724 = 72.4%, -1 jika BMP280)
  // pressHpa = tekanan dalam hPa (misal 1012)
  bool readSample(int16_t& tempC10, int16_t& humP10, uint16_t& pressHpa) {
    if (!ready) return false;
    uint8_t b[8];
    if (!readReg(0xF7, b, chipId == 0x60 ? 8 : 6)) {
      ready = false;
      return false;
    }

    int32_t ap = ((uint32_t)b[0] << 12) | ((uint16_t)b[1] << 4) | (b[2] >> 4);
    int32_t at = ((uint32_t)b[3] << 12) | ((uint16_t)b[4] << 4) | (b[5] >> 4);
    if (ap == 0x80000 || at == 0x80000) return false;

    float x = ((float)at / 16384.0f - (float)t1 / 1024.0f) * t2;
    float d = (float)at / 131072.0f - (float)t1 / 8192.0f;
    float fine = x + d * d * t3;
    float t = fine / 5120.0f;

    float a = fine / 2.0f - 64000.0f;
    float q = a * a * p[4] / 32768.0f + a * p[3] * 2.0f;
    q = q / 4.0f + p[2] * 65536.0f;
    float divisor = (1.0f + (p[1] * a * a / 524288.0f + p[0] * a) / 524288.0f / 32768.0f) * p1;
    if (divisor == 0 || !isfinite(divisor)) return false;

    float pa = (1048576.0f - ap - q / 4096.0f) * 6250.0f / divisor;
    pa += (p[7] * pa * pa / 2147483648.0f + pa * p[6] / 32768.0f + p[5]) / 16.0f;
    if (!isfinite(t) || !isfinite(pa) || t < -40 || t > 85 || pa < 30000 || pa > 110000) return false;

    tempC10 = (int16_t)lroundf(t * 10.0f);
    pressHpa = (uint16_t)lroundf(pa / 100.0f);
    humP10 = -1;

    if (chipId == 0x60) {
      uint16_t ah = ((uint16_t)b[6] << 8) | b[7];
      if (ah != 0x8000) {
        float h = fine - 76800.0f;
        h = (ah - (h4 * 64.0f + h5 / 16384.0f * h)) *
            (h2 / 65536.0f * (1.0f + h6 / 67108864.0f * h * (1.0f + h3 / 67108864.0f * h)));
        h *= (1.0f - h1 * h / 524288.0f);
        if (isfinite(h)) {
          if (h < 0.0f) h = 0.0f;
          if (h > 100.0f) h = 100.0f;
          humP10 = (int16_t)lroundf(h * 10.0f);
        }
      }
    }
    return true;
  }
};
