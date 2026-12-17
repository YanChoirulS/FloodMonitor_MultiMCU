# 🌊 Flood Monitor Multi-MCU — Sistem Monitoring Ketinggian Air & Peringatan Banjir Berbasis IoT

![PlatformIO](https://img.shields.io/badge/PlatformIO-Multi--Env-orange?logo=platformio)
![ESP32-S3](https://img.shields.io/badge/Master-ESP32--S3--N16R8-059669?logo=espressif)
![Arduino Nano](https://img.shields.io/badge/Slave-2x%20Arduino%20Nano%20328P-00979D?logo=arduino)
![Language](https://img.shields.io/badge/Firmware-Embedded%20C%2B%2B-00599C?logo=cplusplus)
![Protocol](https://img.shields.io/badge/Protocol-FloodLink%20v3%20%7C%20MQTT%20WS-7C3AED)
![Dashboard](https://img.shields.io/badge/Dashboard-HTML5%20%2B%20MQTT.js-0284C7)

Sistem peringatan dini banjir **Multi-MCU** terintegrasi dalam satu **PCB Custom Single-Board** yang menggabungkan **1× ESP32-S3-N16R8 (Master Gateway Dual-Core FreeRTOS)** dengan **2× Arduino Nano ATmega328P (Slave Edge Node)**. Dirancang dengan prinsip **otonomi lokal (*fail-safe edge autonomy*)**—peringatan LCD, LED, dan buzzer di lokasi tetap bekerja 100% mandiri meskipun koneksi Wi-Fi terputus—sekaligus mendukung **pemantauan dan kendali dua arah *real-time*** melalui protokol kustom **FloodLink v3 (CRC-8)** dan **MQTT WebSockets** tanpa biaya langganan cloud.

> **Mata Kuliah:** Workshop Mikrokontroler Lanjut & Teknik Antarmuka  
> **Program Studi:** D4 Teknik Elektronika — Politeknik Elektronika Negeri Surabaya (PENS)  
> **Dosen Pengampu:** Taufiqurrahman, S.ST, MT

---

## ✨ Fitur Utama

### 1. Arsitektur Master–Slave Tangguh (*Fail-Safe Multi-MCU*)
- **Master (`ESP32-S3-N16R8` — Dual-Core FreeRTOS):**
  - **Core 1:** Parsing UART non-blocking (`UART0` & `UART1` @ `38400 bps`), validasi `CRC-8-CCITT`, *auto-routing* berbasis `NODE_ID` (tahan kabel tertukar), *Watchdog* `PING` (2,5 detik) & deteksi `OFFLINE` (4,5 detik), serta antarmuka CLI interaktif via USB-C OTG (`115200 bps`).
  - **Core 0:** Menangani Wi-Fi 2,4 GHz dan klien MQTT (`PubSubClient`) secara terisolasi sehingga *reconnect* Wi-Fi tidak pernah memblokir pembacaan UART.
  - **Sinkronisasi Thread-Safe:** Pertukaran data antar-core melalui **3 FreeRTOS Queue** (`qTelemetry`, `qCommands`, `qAcks`) + dukungan **MQTT Last Will & Testament (LWT)**.
- **Slave 1 & Slave 2 (`Arduino Nano ATmega328P`):**
  - Bekerja mandiri di dua titik pantau berbeda (`NODE_ID = 1` & `2`).
  - Akuisisi non-blocking sensor jarak laser **VL53L0X** (`40 ms`) + driver register **BME280/BMP280** (*auto-detect* `0x76/0x77` & chip ID `0x60/0x58`).
  - Bus I2C `100 kHz` dilengkapi **hardware timeout 25 ms** dan **auto-recovery 5 detik** (anti-*hang*).

### 2. Pengolahan Sinyal Stabil & EEPROM Persisten
- **Filter Median 3 Sampel** pada `VL53L0X` untuk membuang lonjakan (*spike*) akibat riak permukaan air, serta rata-rata 4 sampel (aritmetika 32-bit) pada input analog potensiometer (`A0/A1`).
- **Perhitungan Tinggi Air:** $H = D_0 - d$ terhadap jarak referensi dasar $D_0$ (default `500 mm`).
- **4 Status Kondisi + Histeresis 10 mm:** `SIAGA`, `AMAN` (`< 150 mm`), `WASPADA` (`150–299 mm`), dan `BAHAYA` (`≥ 300 mm`) tanpa *chattering* pada LED/buzzer.
- **EEPROM Ber-CRC-8:** Konfigurasi `D0`, batas `Waspada`, `Bahaya`, dan tipe buzzer disimpan permanen di EEPROM dengan signature `0xF10D` + checksum `CRC-8` serta validasi rentang `10 <= Waspada < Bahaya <= (D0 - 20)`.

### 3. Kendali 2 Arah, 3 Mode Operasi, & Web Dashboard *Zero-Backend*
- **3 Mode Operasi Bawaan:** `SENSOR` (fisik), `POTENSIO` (simulasi analog lokal `A0/A1`), dan `SIM_WEB` (simulasi jarak jauh dari dashboard untuk uji kesiapsiagaan tanpa membasahi alat).
- **3 Push Button Fisik per Slave (`INPUT_PULLUP`, debounce `35 ms`, tahan `1,8 detik`):**
  - `D7`: Klik = `Sensor ↔ Potensio` | Tahan `1,8s` = Kalibrasi dasar `D0` ke EEPROM.
  - `D8`: Klik = Ganti 3 halaman LCD 16×2 | Tahan `1,8s` = Tes 3 LED + Buzzer (`1,2s`).
  - `D9`: Klik = Toggle Mute buzzer `30 detik`.
- **Single-File Web Dashboard (`data/index.html`):** HTML5 + CSS3 + Vanilla JS + `MQTT.js` over WebSockets (`:9001`), deteksi IP broker otomatis 4 prioritas, animasi tangki dinamis, validasi batas 2 lapis, log konfirmasi `@ACK`, dan akses multi-perangkat (PC & HP) via LAN.

---

## 🏗️ Arsitektur Sistem

```mermaid
flowchart LR
    WEB["Web Dashboard<br/>(data/index.html • MQTT.js)<br/>PC / Smartphone"] <-->|"MQTT WebSockets :9001"| BROKER["Eclipse Mosquitto<br/>TCP :1883 | WS :9001<br/>Retained & LWT"]
    BROKER <-->|"Wi-Fi 2.4 GHz<br/>MQTT TCP :1883"| MASTER["Master ESP32-S3-N16R8<br/>Core 0: Wi-Fi & MQTT<br/>Core 1: UART FloodLink v3"]
    CLI["PC Serial Monitor<br/>USB-C OTG 115200 bps"] <--> MASTER

    MASTER <-->|"UART0 (TX:G43, RX:G42)<br/>38400 bps • Divider 1.5k/2.7k"| S1["Slave 1 — Arduino Nano<br/>NODE_ID = 1 • EEPROM<br/>VL53L0X + BME280 + LCD 16x2<br/>3 LED • Buzzer NPN • 3 PB • 2 Pot"]
    MASTER <-->|"UART1 (TX:G16, RX:G15)<br/>38400 bps • Divider 1.5k/2.7k"| S2["Slave 2 — Arduino Nano<br/>NODE_ID = 2 • EEPROM<br/>VL53L0X + BME280 + LCD 16x2<br/>3 LED • Buzzer NPN • 3 PB • 2 Pot"]
```

---

## 🔌 Pemetaan Pin & Spesifikasi Elektronika

### Master — GOOUUU ESP32-S3-N16R8
| Kanal | Pin TX | Pin RX | Keterangan |
| :--- | :---: | :---: | :--- |
| **UART0 (Slave 1)** | `GPIO 43` | `GPIO 42` | RX0 di-remap via GPIO Matrix ke `GPIO 42` untuk menghindari konflik chip USB-TTL onboard pada `GPIO 44` |
| **UART1 (Slave 2)** | `GPIO 16` | `GPIO 15` | 38400 bps, 8N1 (galat clock UBRR Nano hanya `+0,16%`) |
| **USB Debug / CLI** | USB-C OTG | USB-C OTG | `-DARDUINO_USB_CDC_ON_BOOT=1` @ `115200 bps` |

### Slave 1 & Slave 2 — Arduino Nano ATmega328P
| Pin | Fungsi | Detail Elektronika |
| :--- | :--- | :--- |
| `D0 (RX)` / `D1 (TX)` | UART FloodLink v3 (`38400 bps`) | Jalur `TX (5V)` menuju RX ESP32-S3 melewati **Voltage Divider `1,5 kΩ / 2,7 kΩ`** (`→ 3,21V`) |
| `A4 (SDA)` / `A5 (SCL)` | Bus I2C (`100 kHz`) | `VL53L0X` (`0x29`, `+5V`), `BME280/BMP280` (`0x76/0x77`, `+3,3V`), `LCD 16×2 I2C` (`0x27/0x3F`) |
| `D3`, `D4`, `D5` | LED Hijau, Kuning, Merah | Resistor pembatas arus `220 Ω` per LED |
| `D6` | Buzzer Alarm | Driver transistor **NPN** dengan resistor basis `1 kΩ` |
| `D7`, `D8`, `D9` | 3× Push Button | `INPUT_PULLUP` internal (aktif `LOW` ke GND) |
| `A0`, `A1` | 2× Potensiometer / Trimpot | Simulasi tinggi air (`0..D0 mm`) & kelembapan (`0..100%`) |
| **Catu Daya PCB** | DC Adaptor `12V` → Saklar → **Mini360** | Step-down terregulasi stabil ke `+5V` |

---

## 📡 Protokol FloodLink v3 & Topik MQTT

### Format Frame UART (`include/Protocol.h`)
Parser ditulis dengan gaya **Embedded C++ (Zero-String)** menggunakan array `char[]` tetap agar bebas fragmentasi SRAM 2 KB ATmega328P, dengan checksum **CRC-8-CCITT (polinomial `0x07`)**:

```text
@<TIPE>|<NODE_ID>|<KEY=VALUE,...>#<CRC8_HEX>\n
```

- **Telemetri (`Slave → Master`):** `@TEL|1|M=0,S=1,D=320,H=180,T=285,R=750,P=1010,A0=10,A1=50,F=7,D0=500,W=150,B=300#A4`
- **Perintah (`Master → Slave`):** `@CMD|1|SIM=240,80#3C` *(ID `0` = broadcast)*
- **Konfirmasi (`Slave → Master`):** `@ACK|1|SIM=OK#7F`

### Pemetaan 6 Topik MQTT
| Topik MQTT | Arah | Fungsi & Payload |
| :--- | :---: | :--- |
| `banjir/slave1/telemetry` | Master → Web | JSON telemetri lengkap Node 1 (setiap 1 detik / *instant push*) |
| `banjir/slave2/telemetry` | Master → Web | JSON telemetri lengkap Node 2 (setiap 1 detik / *instant push*) |
| `banjir/slave1/cmd` | Web → Slave 1 | `MODE=0..2`, `SIM=H,RH`, `MUTE=0..120`, `BUZZ=0..2`, `CAL=1`, `CFG=D0,W,B,A` |
| `banjir/slave2/cmd` | Web → Slave 2 | `MODE=0..2`, `SIM=H,RH`, `MUTE=0..120`, `BUZZ=0..2`, `CAL=1`, `CFG=D0,W,B,A` |
| `banjir/master/ack` | Slave → Web | Konfirmasi eksekusi perintah (`{"slave":1,"ack":"CFG=OK"}`) |
| `banjir/master/status` | Master → Web | Status online/IP/RSSI Master (**Retained** + **LWT** `{"online":false}`) |

---

## 📁 Struktur Proyek

```text
Flood_Monitor/
├── platformio.ini              # Konfigurasi multi-environment (master_esp32, slave1_nano, slave2_nano)
├── include/
│   └── Protocol.h              # Shared header protokol FloodLink v3 (CRC-8, StreamDecoder, bitmask)
├── src/
│   ├── master/
│   │   ├── Config.h            # Konfigurasi pin UART, Wi-Fi, IP Broker, & topik MQTT
│   │   └── master.cpp          # Firmware ESP32-S3 Dual-Core FreeRTOS + USB CLI
│   ├── slave1/
│   │   ├── EnvSensor.h         # Driver register BME280/BMP280 auto-detect
│   │   └── slave1.cpp          # Firmware Arduino Nano Slave 1 (NODE_ID = 1)
│   └── slave2/
│       ├── EnvSensor.h         # Driver register BME280/BMP280 auto-detect
│       └── slave2.cpp          # Firmware Arduino Nano Slave 2 (NODE_ID = 2)
├── brokerweb/
│   └── mosquitto_ws.conf       # Konfigurasi Mosquitto dual-listener (TCP 1883 & WebSocket 9001)
├── data/
│   └── index.html              # Web Dashboard real-time 2 arah (HTML5 + CSS3 + MQTT.js)
├── Poster_A3/                  # Aset poster pameran A3
└── Narasi_PDF/                 # Dokumentasi & materi presentasi
```

---

## 🚀 Cara Menjalankan (Quick Start)

### Prasyarat
- [VS Code + PlatformIO IDE](https://platformio.org/)
- [Eclipse Mosquitto](https://mosquitto.org/download/) (MQTT Broker)
- Python 3 (opsional, untuk menyajikan `index.html` ke perangkat lain di jaringan lokal)

### 1. Konfigurasi Wi-Fi & IP Broker
Buka `src/master/Config.h`, lalu sesuaikan kredensial Wi-Fi 2,4 GHz dan alamat IP laptop yang menjalankan Mosquitto (cek dengan `ipconfig` di Windows):
```cpp
static const char WIFI_SSID[] = "NAMA_WIFI_2.4GHZ";
static const char WIFI_PASS[] = "PASSWORD_WIFI";
static const char MQTT_HOST[] = "192.168.x.x"; // IP Laptop Broker
```

### 2. Build & Upload Firmware (PlatformIO)
Sesuaikan `upload_port` di `platformio.ini` (misal `COM12` untuk ESP32-S3, `COM5` untuk Arduino Nano), lalu jalankan:
```bash
# Upload Master ESP32-S3
pio run -e master_esp32 -t upload

# Upload Slave 1 Arduino Nano
pio run -e slave1_nano -t upload

# Upload Slave 2 Arduino Nano
pio run -e slave2_nano -t upload
```

### 3. Jalankan Mosquitto Broker (TCP 1883 & WebSockets 9001)
Pastikan port TCP `1883` dan `9001` sudah diizinkan (*Inbound Rules*) pada Windows Firewall, lalu jalankan:
```powershell
mosquitto -c "brokerweb\mosquitto_ws.conf" -v
```

### 4. Buka Web Dashboard (Lokal maupun Multi-Device HP/PC)
- **Di laptop yang sama:** Buka langsung `data/index.html` di browser, pastikan host `localhost` port `9001`, lalu klik **Hubungkan MQTT**.
- **Dari HP atau laptop lain (1 jaringan Wi-Fi/Hotspot):** Jalankan HTTP server lokal di port `8000`:
  ```powershell
  python -m http.server 8000 --directory "data"
  ```
  Lalu buka di browser HP: `http://<IP-Laptop-Anda>:8000` — alamat IP broker akan terdeteksi otomatis.

---

## 💻 Perintah CLI Serial Monitor Master (`115200 bps`)

Master ESP32-S3 menyediakan konsol diagnostik langsung melalui port USB-C OTG:

| Perintah | Fungsi |
| :--- | :--- |
| `help` | Menampilkan daftar perintah CLI |
| `status` | Diagnostik byte UART, pin aktif, status Wi-Fi/MQTT, & JSON snapshot |
| `live` / `raw` / `json` | Toggle tampilan data live Slave, frame mentah `@TEL`, atau JSON MQTT |
| `ping` | Meminta Slave 1 & Slave 2 mengirim telemetri seketika |
| `mode <1\|2> <0\|1\|2>` | Ubah mode (`0=SENSOR`, `1=POTENSIO`, `2=SIM_WEB`) |
| `sim <1\|2> <tinggi_mm> <rh_%>` | Kirim simulasi tinggi air & kelembapan |
| `mute <1\|2> <0..120>` | Senyapkan buzzer sekian detik (`0` = batal) |
| `buzz <1\|2> <0\|1\|2>` | Mode buzzer (`0=AUTO`, `1=PAKSA NYALA`, `2=PAKSA SENYAP`) |
| `cal <1\|2>` | Kalibrasi jarak dasar wadah (`D0`) dari sensor saat ini ke EEPROM |
| `cfg <1\|2> <d0> <w> <b> <akt>` | Simpan `D0`, `Waspada`, `Bahaya`, & tipe buzzer (`1/0`) ke EEPROM |

---

## 👥 Tim Pengembang

**Program Studi D4 Teknik Elektronika — Politeknik Elektronika Negeri Surabaya (PENS)**

| No | Nama | NRP |
| :---: | :--- | :---: |
| 1 | M. Daniel Prakusye W. | `2123600012` |
| 2 | Yan Choirul Susanto | `2123600023` |
| 3 | Muhammad Nabil | `2123600025` |
| 4 | Darda Drestanala | `2123600027` |

---

## 📄 Lisensi

Proyek ini dikembangkan untuk keperluan akademik pada mata kuliah **Workshop Mikrokontroler Lanjut & Teknik Antarmuka (PENS)**. Bebas dipelajari dan dikembangkan lebih lanjut dengan menyertakan atribusi.
