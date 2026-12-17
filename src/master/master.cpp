/*
 * ============================================================================
 * SISTEM MONITORING BANJIR MULTI-MCU — MASTER GATEWAY (ESP32-S3-N16R8 GOOUUU)
 * Arsitektur Protokol: FloodLink v3 (UART CRC-8) <-> MQTT JSON (Mosquitto)
 * ============================================================================
 * Konfigurasi Pin UART Tetap (Sesuai Config.h):
 *   1. Pemetaan Hardware UART:
 *      - Kanal 1 (Serial0): SLAVE1_RX=44 (RX0), SLAVE1_TX=43 (TX0)
 *      - Kanal 2 (Serial1): SLAVE2_RX=15 (G15), SLAVE2_TX=16 (G16)
 *   2. Tampilan Serial Monitor Real-Time Lengkap:
 *      - Menampilkan seketika setiap paket data (@TEL / @ACK) yang masuk dari
 *        Slave 1 & Slave 2 beserta terjemahan nilai sensornya.
 *   3. Konsol USB Native (HWCDC / Port USB-C OTG):
 *      - Log Serial Monitor dikirim via USB Native agar bebas dari pin RX0/TX0.
 * ============================================================================
 */

#include <Arduino.h>
#include "Config.h"
#include "Protocol.h"

#if ENABLE_MQTT
  #include <WiFi.h>
  #include <PubSubClient.h>
  #include <freertos/FreeRTOS.h>
  #include <freertos/task.h>
  #include <freertos/queue.h>
#endif

// ==================== STRUKTUR PIN & TELEMETRI ===========
struct PinPair {
  int8_t rx;
  int8_t tx;
};

// Kanal 0 (Serial0) -> SLAVE1_RX=44 (RX0), SLAVE1_TX=43 (TX0):
static const PinPair CH0_CANDIDATES[] = {
  { SLAVE1_RX, SLAVE1_TX },  // Utama: RX=44, TX=43
  { SLAVE1_TX, SLAVE1_RX }   // Cadangan bila RX/TX disilang: RX=43, TX=44
};

// Kanal 1 (Serial1) -> SLAVE2_RX=15 (G15), SLAVE2_TX=16 (G16):
static const PinPair CH1_CANDIDATES[] = {
  { SLAVE2_RX, SLAVE2_TX },  // Utama: RX=15, TX=16
  { SLAVE2_TX, SLAVE2_RX },  // Cadangan bila RX/TX disilang: RX=16, TX=15
  { 18, 17 }                 // Cadangan manual (ketik 'scan' di konsol jika diperlukan)
};

static const uint8_t CH0_CAND_COUNT = sizeof(CH0_CANDIDATES) / sizeof(CH0_CANDIDATES[0]);
static const uint8_t CH1_CAND_COUNT = sizeof(CH1_CANDIDATES) / sizeof(CH1_CANDIDATES[0]);

struct UartPortTracker {
  PinPair  activePins;
  uint8_t  candIdx      = 0;
  bool     locked       = false;
  uint32_t lastValidMs  = 0;
  uint32_t lastSwitchMs = 0;
  uint32_t rxBytes      = 0;
  uint32_t validPackets = 0;
  uint8_t  sampleBuf[24];
  uint8_t  sampleLen    = 0;
};

struct NodeState {
  bool     hasSeen     = false;
  uint32_t lastSeenMs  = 0;
  uint32_t rxCount     = 0;
  int8_t   uartChannel = -1;
  uint8_t  mode        = FloodLink::MODE_SENSOR;
  uint8_t  status      = FloodLink::STATUS_SIAGA;
  int16_t  distMm      = FloodLink::DIST_SCANNING;
  uint16_t heightMm    = 0;
  int16_t  tempC10     = 0;
  int16_t  humP10      = -1;
  uint16_t pressHpa    = 0;
  uint8_t  potWaterPct = 0;
  uint8_t  potHumPct   = 0;
  uint8_t  flags       = 0;
  uint16_t d0Mm        = 500;
  uint16_t warnMm      = 150;
  uint16_t dangerMm    = 300;
  char     lastRaw[FloodLink::MAX_FRAME];
};

struct TelemetryBundle {
  char jsonNode[2][580];
};

struct CommandItem {
  uint8_t targetId;
  char    cmdBody[64];
};

struct AckItem {
  uint8_t nodeId;
  char    detail[48];
};

// ==================== OBJEK & STATE GLOBAL ===============
//   - Kanal 1 memakai Serial0 (UART0 -> SLAVE1_RX=44, SLAVE1_TX=43)
//   - Kanal 2 memakai Serial1 (UART1 -> SLAVE2_RX=15, SLAVE2_TX=16)
HardwareSerial*          uartChannels[2] = { &Serial0, &Serial1 };
UartPortTracker          portTrackers[2];
FloodLink::StreamDecoder decoders[2];
NodeState                nodes[2];
TelemetryBundle          snapBuf;

bool showSlaveLive = true;   // DEFAULT AKTIF: Tampilkan langsung setiap paket yang dikirim Slave!
bool showRawFrame  = true;   // DEFAULT AKTIF: Tampilkan juga frame mentah @TEL|... dari Slave
bool showJsonLog   = false;  // Cetak JSON mentah berkala (bisa dinyalakan dengan ketik 'json')
bool enablePinScan = false;  // DEFAULT DIKUNCI TETAP KE SLAVE1(44,43) & SLAVE2(15,16)!

char    cliLine[128];
uint8_t cliPos = 0;

uint32_t lastSnapMs    = 0;
uint32_t lastPingMs    = 0;
uint32_t lastSummaryMs = 0;

#if ENABLE_MQTT
QueueHandle_t qTelemetry = nullptr;
QueueHandle_t qCommands  = nullptr;
QueueHandle_t qAcks      = nullptr;
volatile bool isWifiUp   = false;
volatile bool isMqttUp   = false;
#endif

// ==================== MANAJEMEN KANAL UART ===============
void applyChannelPins(uint8_t ch, PinPair pair, uint32_t now) {
  int8_t prevTx = portTrackers[ch].activePins.tx;
  uartChannels[ch]->end();
  if (prevTx >= 0 && prevTx != pair.tx && prevTx != pair.rx) {
    pinMode(prevTx, INPUT);
  }
  uartChannels[ch]->setRxBufferSize(1024);
  uartChannels[ch]->begin(FloodLink::UART_BAUD, SERIAL_8N1, pair.rx, pair.tx);

  portTrackers[ch].activePins   = pair;
  portTrackers[ch].lastSwitchMs = now;
}

void autoScanInactiveChannels(uint32_t now) {
  if (!enablePinScan) return;

  for (uint8_t ch = 0; ch < 2; ++ch) {
    UartPortTracker& tr = portTrackers[ch];
    if (tr.locked && (uint32_t)(now - tr.lastValidMs) <= 8000) continue;
    if (tr.locked && (uint32_t)(now - tr.lastValidMs) > 8000)  tr.locked = false;

    if ((uint32_t)(now - tr.lastSwitchMs) >= 3000) {
      uint8_t count = (ch == 0) ? CH0_CAND_COUNT : CH1_CAND_COUNT;
      tr.candIdx    = (tr.candIdx + 1) % count;
      PinPair next  = (ch == 0) ? CH0_CANDIDATES[tr.candIdx] : CH1_CANDIDATES[tr.candIdx];

      applyChannelPins(ch, next, now);
      FloodLink::sendPacket(*uartChannels[ch], "CMD", FloodLink::BROADCAST_ID, "PING=1");
      Serial.printf("[SCAN] Kanal %u mencoba pin RX=GPIO%d, TX=GPIO%d ...\n",
                    ch + 1, next.rx, next.tx);
    }
  }
}

// ==================== CETAK DATA SLAVE KE SERIAL MONITOR ==
void printSlaveTelemetryLine(uint8_t slaveId, uint8_t uartCh, const NodeState& n, const char* rawBody) {
  char distTxt[20];
  if (n.distMm == FloodLink::DIST_SCANNING) {
    strcpy(distTxt, "Memindai");
  } else if (n.distMm == FloodLink::DIST_NO_OBJECT) {
    strcpy(distTxt, "TanpaObjek");
  } else {
    snprintf(distTxt, sizeof(distTxt), "%d mm", (int)n.distMm);
  }

  char tempTxt[16] = "Siaga";
  char humTxt[16]  = "Siaga";
  char prsTxt[16]  = "Siaga";

  if ((n.flags & FloodLink::FLAG_ENV_READY) || n.mode != FloodLink::MODE_SENSOR) {
    snprintf(tempTxt, sizeof(tempTxt), "%s%d.%d C",
             (n.tempC10 < 0 && n.tempC10 > -10) ? "-" : "",
             n.tempC10 / 10, abs(n.tempC10 % 10));
    snprintf(prsTxt, sizeof(prsTxt), "%u hPa", (unsigned)n.pressHpa);
  }
  if (n.humP10 >= 0) {
    snprintf(humTxt, sizeof(humTxt), "%d.%d%%", n.humP10 / 10, abs(n.humP10 % 10));
  }

  if (showRawFrame) {
    Serial.printf("[SLAVE %u -> MASTER | Ch%u RX:G%d TX:G%d | #%lu] @TEL|%u|%s\n",
                  slaveId, uartCh + 1,
                  portTrackers[uartCh].activePins.rx,
                  portTrackers[uartCh].activePins.tx,
                  (unsigned long)n.rxCount,
                  slaveId, rawBody);
  }

  Serial.printf("   └─ Mode:%-8s | Status:%-7s | Tinggi:%4u mm (%2u.%u cm) | Jarak:%-10s | Suhu:%-7s | RH:%-6s | Tek:%-8s | Pot:%u%%/%u%%\n",
                FloodLink::modeToText(n.mode),
                FloodLink::statusToText(n.status),
                (unsigned)n.heightMm,
                (unsigned)(n.heightMm / 10), (unsigned)(n.heightMm % 10),
                distTxt, tempTxt, humTxt, prsTxt,
                (unsigned)n.potWaterPct, (unsigned)n.potHumPct);
}

void printDiagnosticsSummary(uint32_t now) {
  Serial.println(F("----------------------------------------------------------------------------------------"));
  for (uint8_t i = 0; i < 2; ++i) {
    const NodeState& n = nodes[i];
    bool online = n.hasSeen && ((uint32_t)(now - n.lastSeenMs) <= 4500);
    const UartPortTracker& tr = portTrackers[i];

    Serial.printf("[DIAG KANAL %u | RX:GPIO%d TX:GPIO%d] ByteMasuk:%lu | PaketValid:%lu | Slave %u: %s",
                  i + 1, tr.activePins.rx, tr.activePins.tx,
                  (unsigned long)tr.rxBytes, (unsigned long)tr.validPackets,
                  i + 1, online ? "ONLINE" : "BELUM TERHUBUNG");

    if (!online && tr.rxBytes > 0 && tr.validPackets == 0) {
      Serial.print(F(" (Ada sinyal masuk tapi bukan FloodLink/beda baud! Contoh byte: "));
      for (uint8_t k = 0; k < tr.sampleLen; ++k) {
        uint8_t c = tr.sampleBuf[k];
        if (c >= 32 && c <= 126) Serial.write(c);
        else Serial.printf("<%02X>", c);
      }
      Serial.print(')');
    } else if (!online && tr.rxBytes == 0 && tr.activePins.rx == 44) {
      Serial.print(F(" (0 byte di RX0/GPIO44 -> Cabut kabel USB dari port kanan/CH343, gunakan port USB-C KIRI/OTG!)"));
    }
    Serial.println();
  }
#if ENABLE_MQTT
  Serial.printf("[JARINGAN] Wi-Fi: %s (%s) | Broker MQTT (%s:%u): %s\n",
                isWifiUp ? "TERHUBUNG" : "MENYAMBUNG...",
                isWifiUp ? WiFi.localIP().toString().c_str() : "-",
                MQTT_HOST, MQTT_PORT,
                isMqttUp ? "TERHUBUNG" : "MENUNGGU BROKER");
#endif
  Serial.println(F("----------------------------------------------------------------------------------------"));
}

// ==================== PEMBENTUK JSON MQTT ================
void formatNodeJson(uint8_t idx, uint32_t now, char* out, size_t cap) {
  const NodeState& n = nodes[idx];
  bool online  = n.hasSeen && ((uint32_t)(now - n.lastSeenMs) <= 4500);
  uint32_t age = n.hasSeen ? (uint32_t)(now - n.lastSeenMs) : 0;

  int rxPin = -1, txPin = -1;
  if (n.uartChannel >= 0 && n.uartChannel <= 1) {
    rxPin = portTrackers[n.uartChannel].activePins.rx;
    txPin = portTrackers[n.uartChannel].activePins.tx;
  }

  const char* distState = "OFFLINE";
  char distVal[12]   = "null";
  char heightVal[12] = "null";
  char tempVal[12]   = "null";
  char humVal[12]    = "null";
  char pressVal[12]  = "null";

  if (online) {
    if (n.distMm == FloodLink::DIST_SCANNING) {
      distState = "MEMINDAI";
    } else if (n.distMm == FloodLink::DIST_NO_OBJECT) {
      distState = "TANPA_OBJEK";
      snprintf(heightVal, sizeof(heightVal), "%u", (unsigned)n.heightMm);
    } else {
      distState = "TERUKUR";
      snprintf(distVal, sizeof(distVal), "%d", (int)n.distMm);
      snprintf(heightVal, sizeof(heightVal), "%u", (unsigned)n.heightMm);
    }

    if (n.status != FloodLink::STATUS_SIAGA) {
      snprintf(heightVal, sizeof(heightVal), "%u", (unsigned)n.heightMm);
    }

    if ((n.flags & FloodLink::FLAG_ENV_READY) || n.mode != FloodLink::MODE_SENSOR) {
      snprintf(tempVal, sizeof(tempVal), "%s%d.%d",
               (n.tempC10 < 0 && n.tempC10 > -10) ? "-" : "",
               n.tempC10 / 10, abs(n.tempC10 % 10));
      snprintf(pressVal, sizeof(pressVal), "%u", (unsigned)n.pressHpa);
    }

    if (n.humP10 >= 0) {
      snprintf(humVal, sizeof(humVal), "%d.%d", n.humP10 / 10, abs(n.humP10 % 10));
    }
  }

  snprintf(out, cap,
           "{\"id\":%u,\"online\":%s,\"age_ms\":%lu,\"uart_ch\":%d,\"rx_pin\":%d,\"tx_pin\":%d,"
           "\"mode\":\"%s\",\"mode_id\":%u,\"state\":\"%s\",\"dist_state\":\"%s\","
           "\"distance_mm\":%s,\"height_mm\":%s,\"temp_c\":%s,\"humidity_pct\":%s,\"pressure_hpa\":%s,"
           "\"pot1_pct\":%u,\"pot2_pct\":%u,"
           "\"tof_ready\":%s,\"obj_detected\":%s,\"env_ready\":%s,\"lcd_ready\":%s,"
           "\"muted\":%s,\"buzzer_on\":%s,"
           "\"cfg\":{\"d0_mm\":%u,\"warn_mm\":%u,\"danger_mm\":%u}}",
           (unsigned)(idx + 1),
           online ? "true" : "false",
           (unsigned long)age,
           (int)n.uartChannel, rxPin, txPin,
           online ? FloodLink::modeToText(n.mode) : "OFFLINE",
           (unsigned)n.mode,
           online ? FloodLink::statusToText(n.status) : "OFFLINE",
           distState,
           distVal, heightVal, tempVal, humVal, pressVal,
           (unsigned)n.potWaterPct, (unsigned)n.potHumPct,
           (online && (n.flags & FloodLink::FLAG_TOF_READY))   ? "true" : "false",
           (online && (n.flags & FloodLink::FLAG_OBJ_IN_VIEW)) ? "true" : "false",
           (online && (n.flags & FloodLink::FLAG_ENV_READY))   ? "true" : "false",
           (online && (n.flags & FloodLink::FLAG_LCD_READY))   ? "true" : "false",
           (online && (n.flags & FloodLink::FLAG_MUTED))       ? "true" : "false",
           (online && (n.flags & FloodLink::FLAG_BUZZING))     ? "true" : "false",
           (unsigned)n.d0Mm, (unsigned)n.warnMm, (unsigned)n.dangerMm);
}

// ==================== PENGIRIMAN PERINTAH UART ===========
void transmitCommandToSlave(uint8_t slaveId, const char* kvBody) {
  if (slaveId > 2 || !kvBody || !*kvBody) return;

  if (slaveId == FloodLink::BROADCAST_ID) {
    FloodLink::sendPacket(*uartChannels[0], "CMD", 0, kvBody);
    FloodLink::sendPacket(*uartChannels[1], "CMD", 0, kvBody);
    return;
  }

  int8_t ch = nodes[slaveId - 1].uartChannel;
  if (ch >= 0 && ch <= 1) {
    FloodLink::sendPacket(*uartChannels[ch], "CMD", slaveId, kvBody);
    if (showRawFrame && strcmp(kvBody, "PING=1") != 0) {
      Serial.printf("[MASTER -> SLAVE %u | Ch%d] @CMD|%u|%s\n", slaveId, ch + 1, slaveId, kvBody);
    }
  } else {
    FloodLink::sendPacket(*uartChannels[0], "CMD", slaveId, kvBody);
    FloodLink::sendPacket(*uartChannels[1], "CMD", slaveId, kvBody);
  }
}

void routeWebCommand(uint8_t slaveId, const char* rawCmd) {
  if (slaveId < 1 || slaveId > 2 || !rawCmd || !*rawCmd) return;

  char normalized[64];
  strncpy(normalized, rawCmd, sizeof(normalized) - 1);
  normalized[sizeof(normalized) - 1] = '\0';

  char* colon = strchr(normalized, ':');
  if (colon && !strchr(normalized, '=')) {
    *colon = '=';
  }

  if (!strchr(normalized, '=')) {
    size_t l = strlen(normalized);
    if (l + 2 < sizeof(normalized)) {
      strcat(normalized, "=1");
    }
  }

  Serial.printf("[WEB MQTT -> SLAVE %u] Perintah: %s\n", slaveId, normalized);
  transmitCommandToSlave(slaveId, normalized);
}

// ==================== PEMROSES PAKET MASUK SLAVE =========
void handleIncomingPacket(uint8_t uartCh, const FloodLink::DecodedPacket& pkt, uint32_t now) {
  if (pkt.nodeId < 1 || pkt.nodeId > 2) return;
  uint8_t idx = pkt.nodeId - 1;

  portTrackers[uartCh].validPackets++;
  if (!portTrackers[uartCh].locked) {
    portTrackers[uartCh].locked = true;
    Serial.printf("\n>>> [TERHUBUNG!] Slave %u terkunci di Kanal %u (RX=GPIO%d, TX=GPIO%d) <<<\n\n",
                  pkt.nodeId, uartCh + 1,
                  portTrackers[uartCh].activePins.rx,
                  portTrackers[uartCh].activePins.tx);
  }
  portTrackers[uartCh].lastValidMs = now;
  nodes[idx].uartChannel           = (int8_t)uartCh;

  if (strcmp(pkt.type, "ACK") == 0) {
    Serial.printf("[SLAVE %u -> MASTER | ACK] %s\n", pkt.nodeId, pkt.body);
#if ENABLE_MQTT
    if (qAcks) {
      AckItem ack = {};
      ack.nodeId  = pkt.nodeId;
      strncpy(ack.detail, pkt.body, sizeof(ack.detail) - 1);
      xQueueSend(qAcks, &ack, 0);
    }
#endif
    return;
  }

  if (strcmp(pkt.type, "TEL") != 0) return;

  NodeState& n = nodes[idx];
  long v = 0;

  n.hasSeen    = true;
  n.lastSeenMs = now;
  n.rxCount++;
  strncpy(n.lastRaw, pkt.body, sizeof(n.lastRaw) - 1);
  n.lastRaw[sizeof(n.lastRaw) - 1] = '\0';

  if (FloodLink::getKeyLong(pkt.body, "M",  v)) n.mode        = (uint8_t)v;
  if (FloodLink::getKeyLong(pkt.body, "S",  v)) n.status      = (uint8_t)v;
  if (FloodLink::getKeyLong(pkt.body, "D",  v)) n.distMm      = (int16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "H",  v)) n.heightMm    = (uint16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "T",  v)) n.tempC10     = (int16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "R",  v)) n.humP10      = (int16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "P",  v)) n.pressHpa    = (uint16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "A0", v)) n.potWaterPct = (uint8_t)v;
  if (FloodLink::getKeyLong(pkt.body, "A1", v)) n.potHumPct   = (uint8_t)v;
  if (FloodLink::getKeyLong(pkt.body, "F",  v)) n.flags       = (uint8_t)v;
  if (FloodLink::getKeyLong(pkt.body, "D0", v)) n.d0Mm        = (uint16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "W",  v)) n.warnMm      = (uint16_t)v;
  if (FloodLink::getKeyLong(pkt.body, "B",  v)) n.dangerMm    = (uint16_t)v;

  if (showSlaveLive) {
    printSlaveTelemetryLine(pkt.nodeId, uartCh, n, pkt.body);
  }
}

void serviceUartChannels(uint32_t now) {
  FloodLink::DecodedPacket pkt;
  for (uint8_t ch = 0; ch < 2; ++ch) {
    uint16_t quota = 256;
    while (uartChannels[ch]->available() && quota--) {
      uint8_t b = (uint8_t)uartChannels[ch]->read();
      UartPortTracker& tr = portTrackers[ch];
      tr.rxBytes++;
      if (tr.sampleLen < sizeof(tr.sampleBuf)) {
        tr.sampleBuf[tr.sampleLen++] = b;
      } else if (!tr.locked && (tr.rxBytes % 64 == 0)) {
        tr.sampleLen = 0;
      }

      if (decoders[ch].pollByte(b, now, pkt)) {
        handleIncomingPacket(ch, pkt, now);
      }
    }
  }
}

// ==================== TASK WI-FI & MQTT (CORE 0) =========
#if ENABLE_MQTT
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  CommandItem item = {};
  if (strcmp(topic, TOPIC_SLAVE1_CMD) == 0)      item.targetId = 1;
  else if (strcmp(topic, TOPIC_SLAVE2_CMD) == 0) item.targetId = 2;
  else return;

  size_t n = (length < sizeof(item.cmdBody) - 1) ? length : (sizeof(item.cmdBody) - 1);
  memcpy(item.cmdBody, payload, n);
  item.cmdBody[n] = '\0';

  if (qCommands) {
    xQueueSend(qCommands, &item, 0);
  }
}

void mqttWorkerTask(void*) {
  WiFiClient   netClient;
  PubSubClient mqtt(netClient);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(768);
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(onMqttMessage);

  WiFi.mode(WIFI_STA);
  if (WIFI_SSID[0] != '\0') {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  char clientId[40];
  snprintf(clientId, sizeof(clientId), "floodlink-s3-%08lx",
           (unsigned long)(ESP.getEfuseMac() & 0xFFFFFFFF));

  uint32_t lastWifiAttempt = 0;
  uint32_t lastMqttAttempt = 0;
  uint32_t lastTelemetryTx = 0;
  uint32_t lastStatusTx    = 0;

  TelemetryBundle bundle = {};
  bool hasBundle = false;

  for (;;) {
    if (xQueueReceive(qTelemetry, &bundle, 0) == pdTRUE) {
      hasBundle = true;
    }

    uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      isWifiUp = false;
      isMqttUp = false;
      if (now - lastWifiAttempt >= 10000) {
        lastWifiAttempt = now;
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS);
      }
    } else {
      isWifiUp = true;
      if (!mqtt.connected()) {
        isMqttUp = false;
        if (now - lastMqttAttempt >= 4000) {
          lastMqttAttempt = now;
          bool connected = false;
          if (MQTT_USER[0] != '\0') {
            connected = mqtt.connect(clientId, MQTT_USER, MQTT_PASS,
                                     TOPIC_MASTER_STATUS, 1, true, "{\"online\":false}");
          } else {
            connected = mqtt.connect(clientId,
                                     TOPIC_MASTER_STATUS, 1, true, "{\"online\":false}");
          }
          if (connected) {
            isMqttUp = true;
            mqtt.subscribe(TOPIC_SLAVE1_CMD);
            mqtt.subscribe(TOPIC_SLAVE2_CMD);
            char statusJson[140];
            snprintf(statusJson, sizeof(statusJson),
                     "{\"online\":true,\"ip\":\"%s\",\"rssi\":%d,\"proto\":\"FloodLink-v3\"}",
                     WiFi.localIP().toString().c_str(), WiFi.RSSI());
            mqtt.publish(TOPIC_MASTER_STATUS, statusJson, true);
          }
        }
      } else {
        isMqttUp = true;
        mqtt.loop();

        AckItem ack;
        while (qAcks && xQueueReceive(qAcks, &ack, 0) == pdTRUE) {
          char ackJson[112];
          snprintf(ackJson, sizeof(ackJson), "{\"slave\":%u,\"ack\":\"%s\"}",
                   (unsigned)ack.nodeId, ack.detail);
          mqtt.publish(TOPIC_MASTER_ACK, ackJson, false);
        }

        if (hasBundle && (now - lastTelemetryTx >= 1000)) {
          lastTelemetryTx = now;
          xQueueReceive(qTelemetry, &bundle, 0);
          mqtt.publish(TOPIC_SLAVE1_DATA, bundle.jsonNode[0], false);
          mqtt.publish(TOPIC_SLAVE2_DATA, bundle.jsonNode[1], false);
        }

        if (now - lastStatusTx >= 10000) {
          lastStatusTx = now;
          char statusJson[160];
          snprintf(statusJson, sizeof(statusJson),
                   "{\"online\":true,\"ip\":\"%s\",\"rssi\":%d,\"uptime_s\":%lu,\"proto\":\"FloodLink-v3\"}",
                   WiFi.localIP().toString().c_str(), WiFi.RSSI(), (unsigned long)(now / 1000));
          mqtt.publish(TOPIC_MASTER_STATUS, statusJson, true);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
#endif

// ==================== KONSOL SERIAL INTERAKTIF ===========
void printConsoleGuide() {
  Serial.println(F("\n=== KONSOL SERIAL MASTER ESP32-S3 (GOOUUU N16R8 42-PIN) ==="));
  Serial.println(F("  status                        : Diagnostik lengkap byte UART, pin aktif, & JSON"));
  Serial.println(F("  live                          : Nyalakan/matikan tampilan langsung data dari Slave"));
  Serial.println(F("  raw                           : Nyalakan/matikan baris paket mentah @TEL|..."));
  Serial.println(F("  json                          : Nyalakan/matikan tampilan JSON MQTT berkala"));
  Serial.println(F("  scan                          : Aktifkan/matikan pemindai pin UART cadangan"));
  Serial.println(F("  ping                          : Minta Slave 1 & Slave 2 mengirim data sekarang"));
  Serial.println(F("  mode <1|2> <0|1|2>            : 0=SENSOR, 1=POTENSIO, 2=SIM_WEB"));
  Serial.println(F("  sim <1|2> <tinggi_mm> <rh_%>  : Simulasi ketinggian air & kelembapan"));
  Serial.println(F("  mute <1|2> <detik 0..120>     : Senyapkan buzzer sementara (0 = aktifkan)"));
  Serial.println(F("  buzz <1|2> <0|1|2>            : 0=AUTO, 1=PAKSA NYALA, 2=PAKSA SENYAP"));
  Serial.println(F("  cal <1|2>                     : Kalibrasi jarak dasar wadah kosong (D0)"));
  Serial.println(F("  cfg <1|2> <d0> <w> <b> <akt>  : Atur D0, Waspada, Bahaya, BuzzerAktif(1/0)"));
  Serial.println(F("===========================================================\n"));
}

void executeConsoleCommand(char* line) {
  char* argv[8];
  uint8_t argc = 0;
  char* ctx = nullptr;
  for (char* tok = strtok_r(line, " \t", &ctx); tok && argc < 8; tok = strtok_r(nullptr, " \t", &ctx)) {
    argv[argc++] = tok;
  }
  if (argc == 0) return;

  if (strcmp(argv[0], "help") == 0) {
    printConsoleGuide();
  } else if (strcmp(argv[0], "status") == 0) {
    uint32_t now = millis();
    printDiagnosticsSummary(now);
    for (uint8_t i = 0; i < 2; ++i) {
      formatNodeJson(i, now, snapBuf.jsonNode[i], sizeof(snapBuf.jsonNode[i]));
      Serial.println(snapBuf.jsonNode[i]);
    }
  } else if (strcmp(argv[0], "live") == 0) {
    showSlaveLive = !showSlaveLive;
    Serial.printf("Tampilan Langsung Data Slave: %s\n", showSlaveLive ? "AKTIF" : "NONAKTIF");
  } else if (strcmp(argv[0], "raw") == 0) {
    showRawFrame = !showRawFrame;
    Serial.printf("Tampilan Frame Mentah @TEL: %s\n", showRawFrame ? "AKTIF" : "NONAKTIF");
  } else if (strcmp(argv[0], "json") == 0 || strcmp(argv[0], "log") == 0) {
    showJsonLog = !showJsonLog;
    Serial.printf("Tampilan JSON Berkala: %s\n", showJsonLog ? "AKTIF" : "NONAKTIF");
  } else if (strcmp(argv[0], "scan") == 0) {
    enablePinScan = !enablePinScan;
    if (!enablePinScan) {
      uint32_t now = millis();
      applyChannelPins(0, CH0_CANDIDATES[0], now);
      applyChannelPins(1, CH1_CANDIDATES[0], now);
    }
    Serial.printf("Auto-Scan Pin Cadangan: %s\n", enablePinScan ? "AKTIF" : "DIKUNCI KE SLAVE1(44,43) & SLAVE2(15,16)");
  } else if (strcmp(argv[0], "ping") == 0) {
    transmitCommandToSlave(FloodLink::BROADCAST_ID, "PING=1");
  } else if (argc >= 2) {
    int id = atoi(argv[1]);
    if (id < 1 || id > 2) {
      Serial.println(F("Info: Nomor Slave harus 1 atau 2"));
      return;
    }
    char kv[64];
    if (strcmp(argv[0], "cal") == 0) {
      transmitCommandToSlave(id, "CAL=1");
    } else if (strcmp(argv[0], "mode") == 0 && argc == 3) {
      snprintf(kv, sizeof(kv), "MODE=%s", argv[2]);
      transmitCommandToSlave(id, kv);
    } else if (strcmp(argv[0], "sim") == 0 && argc == 4) {
      snprintf(kv, sizeof(kv), "SIM=%s,%s", argv[2], argv[3]);
      transmitCommandToSlave(id, kv);
    } else if (strcmp(argv[0], "mute") == 0 && argc == 3) {
      snprintf(kv, sizeof(kv), "MUTE=%s", argv[2]);
      transmitCommandToSlave(id, kv);
    } else if (strcmp(argv[0], "buzz") == 0 && argc == 3) {
      snprintf(kv, sizeof(kv), "BUZZ=%s", argv[2]);
      transmitCommandToSlave(id, kv);
    } else if (strcmp(argv[0], "cfg") == 0 && argc == 6) {
      snprintf(kv, sizeof(kv), "CFG=%s,%s,%s,%s", argv[2], argv[3], argv[4], argv[5]);
      transmitCommandToSlave(id, kv);
    } else {
      Serial.println(F("Info: Format perintah belum sesuai. Ketik 'help' untuk panduan."));
    }
  } else {
    Serial.println(F("Info: Perintah tidak dikenali. Ketik 'help' untuk daftar perintah."));
  }
}

void serviceUsbConsole() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cliLine[cliPos] = '\0';
      executeConsoleCommand(cliLine);
      cliPos = 0;
    } else if (cliPos < sizeof(cliLine) - 1) {
      cliLine[cliPos++] = c;
    }
  }
}

// ==================== SETUP & LOOP UTAMA =================
void setup() {
  // Serial mengarah ke USB-C Native (USB/OTG)
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  delay(400);

  uint32_t now = millis();
  portTrackers[0].activePins = { -1, -1 };
  portTrackers[1].activePins = { -1, -1 };

  // Inisialisasi langsung sesuai definisi Config.h:
  // - Serial0: SLAVE1_RX=44, SLAVE1_TX=43
  // - Serial1: SLAVE2_RX=15, SLAVE2_TX=16
  applyChannelPins(0, { SLAVE1_RX, SLAVE1_TX }, now);
  applyChannelPins(1, { SLAVE2_RX, SLAVE2_TX }, now);

#if ENABLE_MQTT
  qTelemetry = xQueueCreate(1, sizeof(TelemetryBundle));
  qCommands  = xQueueCreate(10, sizeof(CommandItem));
  qAcks      = xQueueCreate(10, sizeof(AckItem));
  xTaskCreatePinnedToCore(mqttWorkerTask, "mqttWorker", 6144, nullptr, 1, nullptr, 0);
#endif

  Serial.println(F("\n========================================================================================"));
  Serial.println(F("  MASTER ESP32-S3 FLOODLINK v3 — PIN TETAP (44/43 & 15/16)"));
  Serial.println(F("  PENTING: Gunakan Port USB-C OTG agar chip USB TTL (CH343) tidak menahan jalur RX0/44!"));
  Serial.printf ("  Serial0 (Kanal 1): SLAVE1_RX=%d, SLAVE1_TX=%d @ %lu bps\n",
                 SLAVE1_RX, SLAVE1_TX, (unsigned long)FloodLink::UART_BAUD);
  Serial.printf ("  Serial1 (Kanal 2): SLAVE2_RX=%d, SLAVE2_TX=%d @ %lu bps\n",
                 SLAVE2_RX, SLAVE2_TX, (unsigned long)FloodLink::UART_BAUD);
  Serial.println(F("========================================================================================"));
  printConsoleGuide();

  transmitCommandToSlave(FloodLink::BROADCAST_ID, "PING=1");
}

void loop() {
  uint32_t now = millis();

  serviceUartChannels(now);
  autoScanInactiveChannels(now);
  serviceUsbConsole();

#if ENABLE_MQTT
  CommandItem cmd;
  while (qCommands && xQueueReceive(qCommands, &cmd, 0) == pdTRUE) {
    routeWebCommand(cmd.targetId, cmd.cmdBody);
  }
#endif

  if (now - lastPingMs >= 2500) {
    lastPingMs = now;
    for (uint8_t i = 0; i < 2; ++i) {
      if (!nodes[i].hasSeen || (uint32_t)(now - nodes[i].lastSeenMs) > 2500) {
        transmitCommandToSlave(i + 1, "PING=1");
      }
    }
  }

  if (now - lastSnapMs >= 1000) {
    lastSnapMs = now;
    for (uint8_t i = 0; i < 2; ++i) {
      formatNodeJson(i, now, snapBuf.jsonNode[i], sizeof(snapBuf.jsonNode[i]));
    }
#if ENABLE_MQTT
    if (qTelemetry) xQueueOverwrite(qTelemetry, &snapBuf);
#endif
    if (showJsonLog) {
      Serial.println(snapBuf.jsonNode[0]);
      Serial.println(snapBuf.jsonNode[1]);
    }
  }

  // Ringkasan diagnostik setiap 5 detik agar kamu bisa memantau jumlah byte masuk di kedua kanal
  if (now - lastSummaryMs >= 5000) {
    lastSummaryMs = now;
    printDiagnosticsSummary(now);
  }

  delay(2);
}
