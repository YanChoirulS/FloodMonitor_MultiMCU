#pragma once
#include <stdint.h>

// ============================================================================
// KONFIGURASI MASTER ESP32-S3 (PIN UART PCB, WI-FI, & BROKER MOSQUITTO)
// ============================================================================

// Pemetaan Pin UART Tetap pada Board GOOUUU ESP32-S3-N16R8:
//   - Slave 1: RX = GPIO 44 (RX0), TX = GPIO 43 (TX0) -> Serial0
//   - Slave 2: RX = GPIO 15 (G15), TX = GPIO 16 (G16) -> Serial1
static const int SLAVE1_RX = 42, SLAVE1_TX = 43;
static const int SLAVE2_RX = 15, SLAVE2_TX = 16;

// Aktifkan modul jaringan Wi-Fi & MQTT (1 = Aktif, 0 = Hanya UART & USB Debug)
#define ENABLE_MQTT 1

// Kredensial Jaringan Wi-Fi (pastikan pita 2.4 GHz untuk ESP32-S3)
static const char WIFI_SSID[] = "POCO X7 Pro";
static const char WIFI_PASS[] = "11000010";

// Alamat IP Laptop/PC yang menjalankan Mosquitto Broker (cek via `ipconfig`)
static const char     MQTT_HOST[] = "10.174.114.17";
static const uint16_t MQTT_PORT   = 1883;

// Kredensial Broker MQTT (kosongkan jika allow_anonymous true)
static const char MQTT_USER[] = "";
static const char MQTT_PASS[] = "";

// Daftar Topik MQTT (Komunikasi 2 Arah)
static const char TOPIC_MASTER_STATUS[] = "banjir/master/status";
static const char TOPIC_MASTER_ACK[]    = "banjir/master/ack";
static const char TOPIC_SLAVE1_DATA[]   = "banjir/slave1/telemetry";
static const char TOPIC_SLAVE2_DATA[]   = "banjir/slave2/telemetry";
static const char TOPIC_SLAVE1_CMD[]    = "banjir/slave1/cmd";
static const char TOPIC_SLAVE2_CMD[]    = "banjir/slave2/cmd";
