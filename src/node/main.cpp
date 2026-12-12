/*
 * NODE FIRMWARE (PlatformIO)  -  ESP32-C3 Super Mini + AHT10/AHT20, push via ESP-NOW
 * Port dari node.ino. Perubahan tahap 1: compile fix (guard versi core pada send
 * callback), driver AHT dengan validasi, I2C recovery, logging diagnostik.
 * Perilaku push (interval, jitter, payload) TIDAK diubah.
 *
 * Wiring: AHT SDA->GPIO5, SCL->GPIO6, VCC->3V3, GND->GND. LED onboard GPIO8 (active LOW).
 * Satu firmware untuk semua unit: MAC gateway dan nomor node didapat lewat auto-pairing.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Preferences.h>
#include "protocol.h"
#include "aht_sensor.h"

// -------------------- KONFIGURASI --------------------
#ifndef NODE_ID
#define NODE_ID 0              // nomor yang DIMINTA saat pairing; 0 = gateway yang menentukan
#endif
uint8_t GATEWAY_MAC[6] = {0};  // diisi dari NVS hasil auto-pairing
uint8_t nodeId = 0;            // 1..4 setelah berpasangan
uint8_t wantId = NODE_ID;
bool    paired = false;
#define PAIR_WAIT_MS   150     // tunggu balasan per channel
#define PAIR_RETRY_MS  3000UL
#define BOOT_BTN_PIN   9       // tombol BOOT C3 SuperMini: tahan 5 s saat berjalan = lepas pasangan
// Channel default = ESPNOW_CHANNEL (include/protocol.h). Channel aktif bisa berubah lewat
// channel hunting dan disimpan di NVS.
#define WIFI_CHANNEL   ESPNOW_CHANNEL
#define HUNT_AFTER_FAILS   3      // gagal ACK beruntun sebelum hunting
#define HUNT_ACK_WAIT_MS   300    // tunggu send-callback per channel
#define HUNT_BACKOFF_MIN   60000UL
#define HUNT_BACKOFF_MAX   600000UL

#define SDA_PIN        5
#define SCL_PIN        6
#define LED_PIN        8                                   // onboard, active LOW

#define PUSH_BASE_MS   10000
#define PUSH_JITTER_MS 2000

#define SENSOR_FAILS_BEFORE_RECOVERY 3   // gagal beruntun -> bus recovery + re-init
// -----------------------------------------------------

Preferences prefs;
uint8_t  activeChannel = WIFI_CHANNEL;
uint8_t  storedChannel = WIFI_CHANNEL;
uint32_t nextHuntAt = 0, huntBackoff = HUNT_BACKOFF_MIN;
// Kompensasi suhu & duty radio, diatur lewat serial (tanpa rebuild), disimpan di NVS "node".
float calT = 0.0f;        // offset self-heating (C), DIKURANGKAN dari bacaan. 0 = tanpa koreksi.
float calH = 0.0f;        // trim RH (%) setelah koreksi fisika, dari kalibrasi dengan acuan
bool  radioDuty = true;   // true: radio WiFi mati di antara pengiriman (kurangi panas)
bool  radioOn   = true;
AhtSensor aht;
bool     sensorOk     = false;
uint16_t seqCounter   = 0;
uint32_t lastPush     = 0;
uint32_t nextInterval = PUSH_BASE_MS;
uint8_t  sensorFails  = 0;
uint32_t recoveries   = 0;

// Diisi dari callback WiFi task, dicetak dari loop() (hindari Serial di callback).
volatile bool     sentPending = false;
volatile bool     sentOk      = false;
volatile uint16_t sentSeq     = 0;
uint16_t lastSentSeq = 0;
uint32_t txOk = 0, txFail = 0, txFailStreak = 0;

static void printMac(const char *label, const uint8_t *m) {
  Serial.printf("%s%02X:%02X:%02X:%02X:%02X:%02X", label, m[0], m[1], m[2], m[3], m[4], m[5]);
}

// Send callback. Signature berbeda antara core 2.x dan 3.x (README: jangan hapus guard).
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
#else
void onSent(const uint8_t *mac, esp_now_send_status_t status) {
#endif
  sentOk = (status == ESP_NOW_SEND_SUCCESS);
  sentSeq = lastSentSeq;
  sentPending = true;
}

volatile uint8_t gwReportedCh = 0;      // diisi balasan 'CHN' dari gateway
volatile bool pairGot = false;           // diisi balasan 'PAK' (hanya diterima saat belum berpasangan)
uint8_t pairMac[6]; volatile uint8_t pairId = 0, pairCh = 0;
static void handleGatewayMsg(const uint8_t *mac, const uint8_t *data, int len) {
  if (!paired && !pairGot && len == (int)sizeof(pair_ack_t) && data[0] == 'P' && data[1] == 'A' && data[2] == 'K' &&
      data[3] >= 1 && data[3] <= 4 && data[4] >= 1 && data[4] <= 13) {
    memcpy(pairMac, mac, 6); pairId = data[3]; pairCh = data[4]; pairGot = true;
    return;
  }
  if (len == (int)sizeof(chan_packet_t) && memcmp(mac, GATEWAY_MAC, 6) == 0 &&
      data[0] == 'C' && data[1] == 'H' && data[2] == 'N' && data[3] >= 1 && data[3] <= 13)
    gwReportedCh = data[3];
}
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleGatewayMsg(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleGatewayMsg(mac, data, len); }
#endif

static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static bool addGatewayPeer() {
  if (!esp_now_is_peer_exist(BCAST)) {
    esp_now_peer_info_t b = {};
    memcpy(b.peer_addr, BCAST, 6); b.ifidx = WIFI_IF_STA;
    esp_now_add_peer(&b);
  }
  if (!paired) return true;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, GATEWAY_MAC, 6);
  peer.channel = 0;                 // 0 = pakai channel aktif (agar channel hunting bisa pindah)
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  esp_err_t prc = esp_now_add_peer(&peer);
  if (prc != ESP_OK) Serial.printf("PERINGATAN: add_peer gagal: %s\n", esp_err_to_name(prc));
  return prc == ESP_OK;
}
void onSent(const uint8_t *mac, esp_now_send_status_t status);

static void radioUp() {
  if (radioOn) return;
  esp_wifi_start();
  esp_wifi_set_ps(WIFI_PS_NONE);
#ifdef NODE_TXPOWER
  WiFi.setTxPower(NODE_TXPOWER);
#endif
  esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init GAGAL, restart..."); delay(100); ESP.restart(); }
  addGatewayPeer();
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
  radioOn = true;
}
static void radioDown() {
  if (!radioOn) return;
  esp_now_deinit();
  esp_wifi_stop();
  radioOn = false;
}

// Koreksi self-heating. Titik embun (tekanan uap) tidak berubah oleh pemanasan lokal, jadi
// RH dikoreksi dengan rasio tekanan uap jenuh (Magnus), bukan offset sembarang.
static float satVap(float t) { return exp(17.62f * t / (243.12f + t)); }
static void compensate(float &t, float &h) {
  if (isnan(t) || isnan(h) || (calT == 0.0f && calH == 0.0f)) return;
  float tc = t - calT;
  float hc = h * satVap(t) / satVap(tc) + calH;
  t = tc;
  h = constrain(hc, 0.0f, 100.0f);
}

static void showConfig() {
  Serial.printf("[CFG] paired=%d gw=%02X:%02X:%02X:%02X:%02X:%02X ", paired, GATEWAY_MAC[0], GATEWAY_MAC[1],
                GATEWAY_MAC[2], GATEWAY_MAC[3], GATEWAY_MAC[4], GATEWAY_MAC[5]);
  Serial.printf("node=%d calT=%.2f C calH=%.2f %% duty=%s cpu=%u MHz ch=%u\n", nodeId, calT, calH,
                radioDuty ? "on" : "off", (unsigned)getCpuFrequencyMhz(), activeChannel);
}
static void applyDuty() {
  setCpuFrequencyMhz(radioDuty ? 80 : 160);
  if (radioDuty) radioDown(); else radioUp();
}
static void unpair() {
  prefs.begin("node", false); prefs.remove("gw"); prefs.remove("id"); prefs.end();
  Serial.println("[PAIR] pasangan dihapus, restart...");
  delay(200);
  ESP.restart();
}
static void handleCmd(String c) {
  c.trim();
  if (c == "unpair") unpair();
  if (c.startsWith("id ")) {                 // minta nomor tertentu, lalu pairing ulang
    int v = c.substring(3).toInt();
    if (v < 0 || v > 4) { Serial.println("[CFG] id harus 0..4"); return; }
    prefs.begin("node", false); prefs.putUChar("want", v); prefs.end();
    Serial.printf("[PAIR] nomor diminta=%d\n", v);
    unpair();
  }
  if (c.startsWith("cal t ") || c.startsWith("cal h ")) {
    float v = c.substring(6).toFloat();
    bool isT = c.charAt(4) == 't';
    if (fabs(v) > (isT ? 15.0f : 20.0f)) { Serial.println("[CFG] ditolak: di luar batas (T +-15, H +-20)"); return; }
    (isT ? calT : calH) = v;
    prefs.begin("node", false); prefs.putFloat(isT ? "calT" : "calH", v); prefs.end();
  } else if (c == "duty on" || c == "duty off") {
    radioDuty = (c == "duty on");
    prefs.begin("node", false); prefs.putBool("duty", radioDuty); prefs.end();
    applyDuty();
  } else if (c != "show") {
    Serial.println("[CFG] perintah: cal t <C> | cal h <%> | duty on|off | show | id <0..4> | unpair");
    return;
  }
  showConfig();
}
static void serialService() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (buf.length()) handleCmd(buf); buf = ""; }
    else if (buf.length() < 40) buf += ch;
  }
}

void blinkTx() {
  digitalWrite(LED_PIN, LOW);
  delay(10);
  digitalWrite(LED_PIN, HIGH);
}

static const char *flagsToStr(uint8_t f, char *buf, size_t n) {
  buf[0] = 0;
  if (f & ST_SENSOR_OK)    strlcat(buf, "OK ", n);
  if (f & ST_BUSY_TIMEOUT) strlcat(buf, "BUSY_TIMEOUT ", n);
  if (f & ST_CRC_FAIL)     strlcat(buf, "CRC_FAIL ", n);
  if (f & ST_NOT_CALIB)    strlcat(buf, "NOT_CALIB ", n);
  if (f & ST_RANGE_FAIL)   strlcat(buf, "RANGE_FAIL ", n);
  if (f & ST_I2C_FAIL)     strlcat(buf, "I2C_FAIL ", n);
  if (f & ST_RECOVERED)    strlcat(buf, "RECOVERED ", n);
  return buf;
}

// Baca sensor dengan satu retry; recovery bus setelah gagal beruntun.
static uint8_t readSensor(float &t, float &h) {
  uint8_t extra = 0;
  AhtReading r;

  if (!sensorOk) {                       // sensor belum/tidak hidup: coba hidupkan lagi
    Serial.println("[AHT] sensor belum OK, mencoba recovery + re-init...");
    aht.recoverBus();
    recoveries++;
    sensorOk = aht.initSensor();
    extra |= ST_RECOVERED;
    if (!sensorOk) { t = h = NAN; return ST_I2C_FAIL | extra; }
  }

  aht.read(r);
  if (!(r.flags & ST_SENSOR_OK)) {       // retry sekali
    char b[80];
    Serial.printf("[AHT] bacaan gagal (%sstatus=0x%02X), retry\n", flagsToStr(r.flags, b, sizeof b), r.statusByte);
    delay(100);
    aht.read(r);
  }

  char b[80];
  if (r.flags & ST_SENSOR_OK) {
    sensorFails = 0;
    t = r.temperature; h = r.humidity;
    Serial.printf("[AHT] status=0x%02X rawH=0x%05lX rawT=0x%05lX bytes=%d crc=%s -> T=%.2f H=%.2f\n",
                  r.statusByte, (unsigned long)r.rawH, (unsigned long)r.rawT, r.bytesRead,
                  r.crcChecked ? "ok" : "n/a", t, h);
    return ST_SENSOR_OK | extra;
  }

  sensorFails++;
  t = h = NAN;
  Serial.printf("[AHT] FAULT %s(status=0x%02X rawH=0x%05lX rawT=0x%05lX bytes=%d) gagal_beruntun=%u\n",
                flagsToStr(r.flags, b, sizeof b), r.statusByte,
                (unsigned long)r.rawH, (unsigned long)r.rawT, r.bytesRead, sensorFails);

  if (sensorFails >= SENSOR_FAILS_BEFORE_RECOVERY) {
    recoveries++;
    Serial.printf("[AHT] %u gagal beruntun -> bus recovery #%lu + re-init\n", sensorFails, (unsigned long)recoveries);
    aht.recoverBus();
    sensorOk = aht.initSensor();
    sensorFails = 0;
    extra |= ST_RECOVERED;
  }
  return (r.flags & ~ST_SENSOR_OK) | extra;
}

// Channel hunting: dipanggil setelah HUNT_AFTER_FAILS kegagalan ACK beruntun (router/gateway
// pindah channel). Kirim probe 4 byte tiap channel; ACK MAC dari gateway = channel benar.
// Jika tidak ada yang meng-ACK (gateway mati), kembali ke channel semula.
static bool probeChannel(uint8_t ch) {
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  probe_packet_t pr = {{'P', 'R', 'B'}, nodeId};
  sentPending = false;
  if (esp_now_send(GATEWAY_MAC, (uint8_t *)&pr, sizeof(pr)) != ESP_OK) return false;
  uint32_t t0 = millis();
  while (!sentPending && millis() - t0 < HUNT_ACK_WAIT_MS) delay(2);
  bool ok = sentPending && sentOk;
  sentPending = false;
  return ok;
}

// Kanal bertetangga saling tumpang tindih di 2.4 GHz: pada jarak dekat probe di ch N+-1/2 juga
// di-ACK. Karena itu scan mengumpulkan jumlah ACK semua channel (HUNT_TRIES kali), lalu
// memilih pusat massa (center of mass) dan memverifikasinya, bukan channel pertama yang menjawab.
#define HUNT_TRIES 3
static void huntChannel(const char *why) {
  Serial.printf("[HUNT] %s (ch aktif=%u, gagal beruntun=%lu), scan 1..13 x%d ...\n", why, activeChannel, (unsigned long)txFailStreak, HUNT_TRIES);
  uint32_t t0 = millis();
  uint8_t acks[14] = {0};
  uint32_t total = 0; float wsum = 0;
  gwReportedCh = 0;
  for (uint8_t ch = 1; ch <= 13 && !gwReportedCh; ch++)
    for (int k = 0; k < HUNT_TRIES && !gwReportedCh; k++)
      if (probeChannel(ch)) {
        acks[ch]++; total++; wsum += ch;
        uint32_t w0 = millis();
        while (!gwReportedCh && millis() - w0 < 100) delay(2);   // tunggu balasan channel
      }
  if (total) {
    int center = (int)(wsum / total + 0.5f);
    int best = 1;
    for (int ch = 1; ch <= 13; ch++) if (acks[ch] > acks[best]) best = ch;
    int pick = gwReportedCh ? gwReportedCh : center;   // balasan gateway = pasti; tanpa itu (gateway lama) tebakan
    int ver = 0; for (int k = 0; k < 3; k++) if (probeChannel(pick)) ver++;
    if (ver == 0) pick = best;                   // pusat massa tidak menjawab: pakai channel dgn ACK terbanyak
    char hist[80] = ""; for (int ch = 1; ch <= 13; ch++) if (acks[ch]) { char t[10]; snprintf(t, sizeof t, "%d:%u ", ch, acks[ch]); strlcat(hist, t, sizeof hist); }
    Serial.printf("[HUNT] ACK per channel: %s| pusat=%d terbanyak=%d verifikasi=%d/3 -> pilih ch=%d (%lu ms) %s\n", hist, center, best, ver, pick,
                  (unsigned long)(millis() - t0), pick == storedChannel ? "(sama dgn tersimpan)" : "(BERUBAH, simpan NVS)");
    activeChannel = pick;
    if (pick != storedChannel) { prefs.begin("node", false); prefs.putUChar("ch", pick); prefs.end(); storedChannel = pick; }
    esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);
    txFailStreak = 0; huntBackoff = HUNT_BACKOFF_MIN; nextHuntAt = 0;
  } else {
    esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);
    Serial.printf("[HUNT] tidak ada ACK di ch 1..13 (%lu ms): gateway mati/di luar jangkauan. Kembali ke ch=%u, coba lagi %lu s.\n",
                  (unsigned long)(millis() - t0), activeChannel, (unsigned long)(huntBackoff / 1000));
    nextHuntAt = millis() + huntBackoff;
    huntBackoff = min(huntBackoff * 2, HUNT_BACKOFF_MAX);
  }
}

// Satu putaran pairing: broadcast permintaan di channel 1..13 sampai gateway (mode pairing) menjawab.
static void pairSweep() {
  pair_req_t rq = {{'P', 'R', 'Q'}, wantId};
  for (uint8_t ch = 1; ch <= 13 && !pairGot; ch++) {
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    esp_now_send(BCAST, (uint8_t *)&rq, sizeof(rq));
    uint32_t t0 = millis();
    while (!pairGot && millis() - t0 < PAIR_WAIT_MS) delay(2);
  }
  sentPending = false;
  if (!pairGot) {
    esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);
    Serial.println("[PAIR] belum ada jawaban. Aktifkan mode pairing di gateway (tahan tombol saat menyalakan).");
    return;
  }
  memcpy(GATEWAY_MAC, pairMac, 6);
  nodeId = pairId;
  activeChannel = storedChannel = pairCh;
  prefs.begin("node", false);
  prefs.putBytes("gw", GATEWAY_MAC, 6); prefs.putUChar("id", nodeId); prefs.putUChar("ch", activeChannel);
  prefs.end();
  paired = true;
  esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);
  addGatewayPeer();
  printMac("[PAIR] berhasil, gateway ", GATEWAY_MAC);
  Serial.printf(" -> saya node %u, ch %u\n", nodeId, activeChannel);
  applyDuty();
}

// Tombol BOOT ditahan 5 s (setelah menyala) = lepas pasangan. Restart setelah tombol dilepas.
static void bootButtonService() {
  static uint32_t since = 0;
  if (digitalRead(BOOT_BTN_PIN) == HIGH) { since = 0; return; }
  if (!since) since = millis();
  if (millis() - since < 5000) return;
  for (int i = 0; i < 6; i++) { digitalWrite(LED_PIN, i % 2); delay(100); }
  digitalWrite(LED_PIN, HIGH);
  while (digitalRead(BOOT_BTN_PIN) == LOW) delay(10);
  unpair();
}

void pushReading() {
  sensor_packet_t pkt;
  pkt.node_id = nodeId;
  pkt.seq     = seqCounter++;
  float t, h;                       // field packed tidak bisa di-bind ke float&
  pkt.status      = readSensor(t, h);   // dibaca saat radio masih mati (mode duty)
  float rawT = t, rawH = h;
  compensate(t, h);
  if (!isnan(t) && (calT != 0.0f || calH != 0.0f))
    Serial.printf("[CAL] mentah T=%.2f H=%.2f -> T=%.2f H=%.2f\n", rawT, rawH, t, h);
  if (radioDuty) radioUp();
  pkt.temperature = t;
  pkt.humidity    = h;

  lastSentSeq = pkt.seq;
  sentPending = false;
  esp_err_t rc = esp_now_send(GATEWAY_MAC, (uint8_t *)&pkt, sizeof(pkt));
  blinkTx();

  char b[80];
  Serial.printf("[TX] node=%u seq=%u T=%.2f H=%.2f status=0x%02X(%s) esp_now_send=%s(%d) ch=%u heap=%u\n",
                pkt.node_id, pkt.seq, pkt.temperature, pkt.humidity, pkt.status,
                flagsToStr(pkt.status, b, sizeof b), esp_err_to_name(rc), (int)rc,
                (unsigned)WiFi.channel(), (unsigned)ESP.getFreeHeap());
  if (rc != ESP_OK) { txFail++; txFailStreak++; }
  if (radioDuty) {                       // tunggu send-callback, lalu matikan radio
    uint32_t t0 = millis();
    while (rc == ESP_OK && !sentPending && millis() - t0 < 300) delay(2);
    radioDown();
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);   // tunggu USB CDC (C3)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  prefs.begin("node", true);
  paired = prefs.getBytes("gw", GATEWAY_MAC, 6) == 6;
  nodeId = prefs.getUChar("id", 0);
  wantId = prefs.getUChar("want", NODE_ID);
  prefs.end();
  if (nodeId < 1 || nodeId > 4) paired = false;

  Serial.println();
  Serial.println("=========== NODE BOOT ===========");
  Serial.printf("core=%d.%d.%d  reset_reason=%d  node_id=%d\n",
                ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH,
                (int)esp_reset_reason(), nodeId);

  sensorOk = aht.begin(SDA_PIN, SCL_PIN);
  if (!sensorOk) Serial.println("PERINGATAN: AHT tidak siap. Paket tetap dikirim dgn status fault, re-init otomatis tiap push.");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);       // buang kredensial AP tersimpan di NVS
  WiFi.setAutoReconnect(false);
  WiFi.persistent(false);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
#ifdef NODE_TXPOWER
  WiFi.setTxPower(NODE_TXPOWER);   // eksperimen: sebagian ESP32-C3 SuperMini bermasalah di power penuh
#endif
  prefs.begin("node", true);
  activeChannel = storedChannel = prefs.getUChar("ch", WIFI_CHANNEL);
  prefs.end();
  if (activeChannel < 1 || activeChannel > 13) activeChannel = storedChannel = WIFI_CHANNEL;
  esp_wifi_set_channel(activeChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init GAGAL, restart...");
    delay(100);
    ESP.restart();
  }

  addGatewayPeer();
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);

  uint8_t mac[6]; esp_wifi_get_mac(WIFI_IF_STA, mac);
  uint8_t pch = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pch, &sc);
  printMac("STA MAC     : ", mac); Serial.println();
  printMac("Gateway MAC : ", GATEWAY_MAC); Serial.println();
  Serial.printf("Channel     : aktif=%u tersimpan/default=%u %s\n", pch, activeChannel, pch == activeChannel ? "(OK)" : "(MISMATCH!)");
  { int8_t qp = 0; esp_wifi_get_max_tx_power(&qp); Serial.printf("TX power    : %.2f dBm (quarter-dBm=%d)\n", qp * 0.25f, qp); }
  Serial.printf("Payload     : %u byte, interval %d..%d ms\n", (unsigned)sizeof(sensor_packet_t), PUSH_BASE_MS, PUSH_BASE_MS + PUSH_JITTER_MS);
  if (!paired) Serial.println("BELUM BERPASANGAN: mencari gateway yang sedang mode pairing.");
  Serial.println("=================================");

  if (paired) huntChannel("hunt saat boot");      // sinkronkan channel dgn gateway/router sekarang
  randomSeed(esp_random());
  nextInterval = PUSH_BASE_MS + random(0, PUSH_JITTER_MS);

  prefs.begin("node", true);
  calT = prefs.getFloat("calT", 0.0f);
  calH = prefs.getFloat("calH", 0.0f);
  radioDuty = prefs.getBool("duty", true);
  prefs.end();
  if (paired) applyDuty();            // belum berpasangan: radio tetap menyala
  showConfig();
}

void loop() {
  if (sentPending) {
    sentPending = false;
    if (sentOk) { txOk++; txFailStreak = 0; } else { txFail++; txFailStreak++; }
    Serial.printf("[SEND_CB] seq=%u %s  ok=%lu fail=%lu streak_fail=%lu%s\n",
                  sentSeq, sentOk ? "ACK_OK" : "GAGAL (no ACK: channel/MAC salah atau gateway mati)",
                  (unsigned long)txOk, (unsigned long)txFail, (unsigned long)txFailStreak,
                  txFailStreak >= 3 ? "  <-- cek GATEWAY_MAC & WIFI_CHANNEL" : "");
  }

  uint32_t now = millis();
  serialService();
  bootButtonService();
  if (!paired) {
    static uint32_t lastSweep = 0;
    if (!lastSweep || now - lastSweep >= PAIR_RETRY_MS) {
      digitalWrite(LED_PIN, LOW);
      pairSweep();
      digitalWrite(LED_PIN, HIGH);
      lastSweep = millis();
    }
    delay(10);
    return;
  }
  if (txFailStreak >= HUNT_AFTER_FAILS && now >= nextHuntAt) {
    radioUp();
    huntChannel("ACK gagal beruntun");
    if (radioDuty) radioDown();
  }
  if (now - lastPush >= nextInterval) {
    lastPush     = now;
    nextInterval = PUSH_BASE_MS + random(0, PUSH_JITTER_MS);
    pushReading();
  }
  delay(10);   // beri CPU idle (WFI), jangan spin 100%
}
