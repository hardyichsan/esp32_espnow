/*
 * ============================================================
 *  SKETCH 2 dari 3  -  NODE FIRMWARE
 *  ESP32-C3 Super Mini + AHT10  |  push model via ESP-NOW
 * ------------------------------------------------------------
 *  WIRING (ESP32-C3 Super Mini):
 *    AHT10 VCC -> 3V3
 *    AHT10 GND -> GND
 *    AHT10 SDA -> GPIO5
 *    AHT10 SCL -> GPIO6
 *    LED status = onboard GPIO8 (active LOW), blink saat TX
 *  Power: USB-C 5V, always-on (tanpa sleep).
 *
 *  LIBRARY (Library Manager):
 *    - "Adafruit AHTX0"  (+ Adafruit BusIO, Adafruit Unified Sensor)
 *
 *  SEBELUM FLASH tiap unit:
 *    1. Ganti NODE_ID = 1..4 (berbeda tiap board).
 *    2. Isi GATEWAY_MAC dengan STA MAC gateway (dari mac_finder).
 *    3. Set WIFI_CHANNEL = channel router yang dipakai gateway
 *       (router HARUS di-fix ke channel ini, matikan auto-channel).
 * ============================================================
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>

// -------------------- KONFIGURASI --------------------
#define NODE_ID        1                                   // GANTI 1..4 tiap unit
uint8_t GATEWAY_MAC[6] = {0x24, 0x6F, 0x28, 0x00, 0x00, 0x00}; // ISI dari mac_finder
#define WIFI_CHANNEL   6                                   // channel router (fixed)

#define SDA_PIN        5
#define SCL_PIN        6
#define LED_PIN        8                                   // onboard, active LOW

#define PUSH_BASE_MS   10000                               // interval push 10 detik
#define PUSH_JITTER_MS 2000                                // + 0..2 detik (anti-sinkron)
// -----------------------------------------------------

// Struktur payload HARUS identik dengan gateway.ino
typedef struct __attribute__((packed)) {
  uint8_t  node_id;
  float    temperature;
  float    humidity;
  uint16_t seq;
  uint8_t  status;        // bit0 = sensor OK
} sensor_packet_t;

Adafruit_AHTX0 aht;
bool     sensorOk    = false;
uint16_t seqCounter  = 0;
uint32_t lastPush    = 0;
uint32_t nextInterval = PUSH_BASE_MS;

// Send callback: OK = ACK diterima di layer MAC gateway.
// GAGAL berulang => channel mismatch atau GATEWAY_MAC salah.
void onSent(const uint8_t *mac, esp_now_send_status_t status) {
  Serial.printf("TX %s (ch=%d)\n",
                status == ESP_NOW_SEND_SUCCESS ? "OK" : "GAGAL",
                WiFi.channel());
}

void blinkTx() {
  digitalWrite(LED_PIN, LOW);   // nyala (active low)
  delay(10);
  digitalWrite(LED_PIN, HIGH);  // mati
}

void pushReading() {
  sensor_packet_t pkt;
  pkt.node_id = NODE_ID;
  pkt.seq     = seqCounter++;
  pkt.status  = 0;

  if (sensorOk) {
    sensors_event_t humidity, temp;
    if (aht.getEvent(&humidity, &temp)) {
      pkt.temperature = temp.temperature;
      pkt.humidity    = humidity.relative_humidity;
      pkt.status     |= 0x01;             // sensor OK
    } else {
      pkt.temperature = NAN;
      pkt.humidity    = NAN;
    }
  } else {
    pkt.temperature = NAN;
    pkt.humidity    = NAN;
  }

  esp_now_send(GATEWAY_MAC, (uint8_t*)&pkt, sizeof(pkt));
  blinkTx();

  Serial.printf("Node %u TX  T=%.1f  H=%.1f  seq=%u  ok=%d\n",
                pkt.node_id, pkt.temperature, pkt.humidity,
                pkt.seq, (pkt.status & 0x01));
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);            // LED mati

  Wire.begin(SDA_PIN, SCL_PIN);
  sensorOk = aht.begin();
  if (!sensorOk) Serial.println("PERINGATAN: AHT10 tidak terdeteksi (cek wiring/0x38).");

  // Node hanya ESP-NOW: mode STA tapi TIDAK connect router.
  WiFi.mode(WIFI_STA);

  // FIX intermittent #1: cegah auto-reconnect ke AP tersimpan di NVS.
  // Tanpa ini, board yang pernah dipakai proyek lain bisa diam-diam
  // connect ke AP lama dan MEMINDAHKAN channel -> paket tidak sampai.
  WiFi.disconnect(false, true);     // putus + hapus creds tersimpan
  WiFi.setAutoReconnect(false);
  WiFi.persistent(false);

  // FIX intermittent #2: matikan modem sleep. Radio yang tidur
  // membuat sebagian paket ESP-NOW hilang tanpa error.
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);

  // Channel di-set manual agar cocok dengan channel gateway (= channel router).
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init GAGAL, restart...");
    ESP.restart();
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, GATEWAY_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("PERINGATAN: gagal add gateway sebagai peer.");
  }

  // Diagnostik: pastikan paket benar-benar terkirim di layer MAC.
  esp_now_register_send_cb(onSent);

  randomSeed(esp_random());
  nextInterval = PUSH_BASE_MS + random(0, PUSH_JITTER_MS);
  // Verifikasi channel AKTIF, bukan yang diminta. Harus sama dgn gateway.
  Serial.printf("Node %u siap. Channel aktif: %d (WIFI_CHANNEL=%d)\n",
                NODE_ID, WiFi.channel(), WIFI_CHANNEL);
}

void loop() {
  uint32_t now = millis();
  if (now - lastPush >= nextInterval) {
    lastPush     = now;
    nextInterval = PUSH_BASE_MS + random(0, PUSH_JITTER_MS);
    pushReading();
  }
}
