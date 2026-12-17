#ifndef FLOODLINK_PROTOCOL_H
#define FLOODLINK_PROTOCOL_H

#include <Arduino.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// ARSITEKTUR PROTOKOL KOMUNIKASI "FLOODLINK v3" (MULTI-MCU UART)
// ============================================================================
// Format Bingkai (Frame):
//   @<TIPE>|<NODE_ID>|<ISI_KEY_VALUE>#<CRC8_HEX>\n
//
// Contoh Paket:
//   1. Telemetri (Slave -> Master):
//      @TEL|1|M=0,S=1,D=320,H=180,T=285,R=750,P=1010,A0=10,A1=50,F=7,D0=500,W=150,B=300#A4\n
//   2. Perintah (Master -> Slave, ID=0 untuk Broadcast semua Slave):
//      @CMD|1|SIM=240,80#3C\n
//      @CMD|1|MODE=1#9B\n
//      @CMD|0|PING=1#E1\n
//   3. Konfirmasi / Balasan (Slave -> Master):
//      @ACK|1|SIM=OK#7F\n
//
// Keunggulan Desain Baru:
//   - Self-Describing (Key=Value): Mudah dibaca manusia saat debugging & tahan perubahan urutan.
//   - CRC-8-CCITT (Polinomial 0x07): Validasi integritas jauh lebih kuat dibanding XOR biasa.
//   - Node-ID Routing & Broadcast (ID=0): Master dapat mengenali Slave secara otomatis di port
//     UART mana pun tanpa takut kabel/soket Slave 1 & Slave 2 tertukar.
//   - Bebas Kata "ERROR": Membedakan kondisi "SIAGA" (memindai) & "Tanpa Objek" (9999 = Kosong/Aman).
// ============================================================================

namespace FloodLink {

static const uint32_t UART_BAUD    = 38400;
static const uint8_t  MAX_FRAME    = 140;
static const uint8_t  BROADCAST_ID = 0;

// Kode jarak khusus untuk sensor jarak (VL53L0X)
static const int16_t DIST_SCANNING  = -1;    // Sensor sedang inisialisasi / memindai bus
static const int16_t DIST_NO_OBJECT = 9999;  // Sensor aktif, tidak ada objek dalam jangkauan (kosong/aman)

// Mode kerja node Slave
enum OperatingMode : uint8_t {
  MODE_SENSOR   = 0,  // Pembacaan sensor fisik (VL53L0X + BME280)
  MODE_POTENSIO = 1,  // Simulasi perangkat keras via 2 potensiometer/trimmer (A0 & A1)
  MODE_SIM_WEB  = 2   // Simulasi interaktif 2 arah dari Dashboard Web (MQTT)
};

// Status ketinggian air (tanpa kata ERROR)
enum WaterStatus : uint8_t {
  STATUS_SIAGA   = 0,  // Memindai / menunggu kesiapan pembacaan awal
  STATUS_AMAN    = 1,  // Ketinggian air rendah / kosong / tidak ada objek genangan
  STATUS_WASPADA = 2,  // Ketinggian air melewati ambang waspada
  STATUS_BAHAYA  = 3   // Ketinggian air melewati ambang bahaya
};

// Mode kendali Buzzer dari Web
enum BuzzerMode : uint8_t {
  BUZZ_AUTO      = 0,  // Otomatis bunyi saat BAHAYA (kecuali di-mute)
  BUZZ_FORCE_ON  = 1,  // Paksa bunyi dari Web
  BUZZ_FORCE_OFF = 2   // Paksa senyap dari Web
};

// Bitmask status perangkat keras pada field F=<flags>
enum StatusFlags : uint8_t {
  FLAG_TOF_READY   = (1 << 0),  // Modul VL53L0X terhubung di I2C
  FLAG_OBJ_IN_VIEW = (1 << 1),  // Objek permukaan terdeteksi dalam rentang ukur
  FLAG_ENV_READY   = (1 << 2),  // Modul BME280/BMP280 terhubung di I2C
  FLAG_LCD_READY   = (1 << 3),  // Modul LCD 16x2 siap
  FLAG_MUTED       = (1 << 4),  // Alarm sedang disenyapkan sementara (Mute)
  FLAG_BUZZING     = (1 << 5)   // Buzzer sedang aktif berbunyi
};

inline const char* statusToText(uint8_t s) {
  switch (s) {
    case STATUS_AMAN:    return "AMAN";
    case STATUS_WASPADA: return "WASPADA";
    case STATUS_BAHAYA:  return "BAHAYA";
    default:             return "SIAGA";
  }
}

inline const char* modeToText(uint8_t m) {
  switch (m) {
    case MODE_SENSOR:   return "SENSOR";
    case MODE_POTENSIO: return "POTENSIO";
    case MODE_SIM_WEB:  return "SIM_WEB";
    default:            return "SIAGA";
  }
}

// Perhitungan CRC-8-CCITT (Polinomial 0x07, nilai awal 0x00)
// Menghitung checksum seluruh karakter di antara '@' dan '#'
inline uint8_t computeCrc8(const char* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint8_t)data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

inline int8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Mengirim paket lengkap: @<type>|<nodeId>|<body>#<CRC8>\n
inline void sendPacket(Stream& port, const char* type, uint8_t nodeId, const char* body) {
  char core[MAX_FRAME];
  int n = snprintf(core, sizeof(core), "%s|%u|%s", type, (unsigned)nodeId, body);
  if (n <= 0 || (size_t)n >= sizeof(core)) return;

  uint8_t crc = computeCrc8(core, (size_t)n);
  char tail[6];
  snprintf(tail, sizeof(tail), "#%02X\n", crc);

  port.write('@');
  port.print(core);
  port.print(tail);
}

// Struktur hasil urai (decoded) satu bingkai FloodLink
struct DecodedPacket {
  char    type[6];                  // "TEL", "CMD", atau "ACK"
  uint8_t nodeId;                   // 0 (broadcast), 1, atau 2
  char    body[MAX_FRAME - 12];     // Isi pasangan key=value
};

// Mesin penerima karakter UART non-blocking dengan deteksi timeout & validasi CRC-8
class StreamDecoder {
  char     buf[MAX_FRAME];
  uint8_t  len        = 0;
  bool     receiving  = false;
  uint32_t lastByteMs = 0;

public:
  bool pollByte(uint8_t ch, uint32_t nowMs, DecodedPacket& out) {
    // Reset otomatis jika frame menggantung lebih dari 300 ms
    if (receiving && (uint32_t)(nowMs - lastByteMs) > 300) {
      receiving = false;
      len = 0;
    }
    lastByteMs = nowMs;

    if (ch == '@') {
      receiving = true;
      len = 0;
      return false;
    }
    if (!receiving || ch == '\r') return false;

    if (ch == '\n') {
      receiving = false;
      buf[len] = '\0';
      len = 0;

      // Pisahkan penanda CRC '#'
      char* hashPos = strrchr(buf, '#');
      if (!hashPos || hashPos == buf || strlen(hashPos + 1) < 2) return false;

      int8_t hi = hexNibble(hashPos[1]);
      int8_t lo = hexNibble(hashPos[2]);
      if (hi < 0 || lo < 0) return false;

      uint8_t rxCrc = (uint8_t)((hi << 4) | lo);
      size_t coreLen = (size_t)(hashPos - buf);
      if (computeCrc8(buf, coreLen) != rxCrc) return false;
      *hashPos = '\0';

      // Urai 3 bagian utama: TIPE | NODE_ID | BODY
      char* sep1 = strchr(buf, '|');
      if (!sep1) return false;
      *sep1 = '\0';

      char* sep2 = strchr(sep1 + 1, '|');
      if (!sep2) return false;
      *sep2 = '\0';

      strncpy(out.type, buf, sizeof(out.type) - 1);
      out.type[sizeof(out.type) - 1] = '\0';

      out.nodeId = (uint8_t)atoi(sep1 + 1);

      strncpy(out.body, sep2 + 1, sizeof(out.body) - 1);
      out.body[sizeof(out.body) - 1] = '\0';
      return true;
    }

    if (len < MAX_FRAME - 1) {
      buf[len++] = (char)ch;
    } else {
      receiving = false;
      len = 0;
    }
    return false;
  }
};

// Helper ringan membaca nilai integer dari string "M=0,S=1,D=320,..." berdasarkan nama kunci
inline bool getKeyLong(const char* kvList, const char* key, long& outVal) {
  size_t kLen = strlen(key);
  const char* p = kvList;
  while (p && *p) {
    if (strncmp(p, key, kLen) == 0 && p[kLen] == '=') {
      outVal = strtol(p + kLen + 1, nullptr, 10);
      return true;
    }
    p = strchr(p, ',');
    if (p) ++p;
  }
  return false;
}

}  // namespace FloodLink

#endif
