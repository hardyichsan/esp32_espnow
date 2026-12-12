/*
 * GATEWAY FIRMWARE (PlatformIO)  -  ESP32 DevKit
 * ESP-NOW collect -> LCD / buzzer -> Blynk (WiFi)
 *
 * Tahap 2 (perbaikan perilaku), dibanding gateway.ino:
 *  1. Alarm threshold LATCH per node. Hanya hilang jika node itu mengirim data valid yang
 *     "well inside" (hysteresis) CLEAR_CONFIRM kali berturut-turut, atau operator ACK paksa.
 *     Node yang offline TIDAK menghapus alarm.
 *  2. Node offline dan sensor fault = alarm FAULT terpisah (pola buzzer berbeda, indikator 'F').
 *  3. Config portal WiFiManager non-blocking. Portal TIDAK dibuka otomatis jika kredensial
 *     sudah tersimpan (router belum naik setelah power outage). Monitoring jalan terus.
 *  4. Reconnect WiFi dikendalikan sendiri: backoff, kredensial + BSSID + channel dikunci,
 *     tanpa WiFi.reconnect() tiap 5 s. Blynk jalan di task sendiri (connect() bisa memblokir).
 *  5. Channel terakhir disimpan di NVS agar gateway tetap di channel yang sama saat router mati.
 *
 *  WIRING: LCD I2C 20x4 SDA=GPIO21 SCL=GPIO22 | tombol GPIO27->GND | buzzer aktif GPIO26.
 *  Tombol: pendek = ganti halaman | saat buzzer bunyi = MUTE | tahan >=3 s saat normal = buka/tutup
 *          portal | lepas setelah 3..8 s saat ada alarm = ACK paksa; tahan 8 s = portal.
 *          Tahan saat menyalakan/reset = mode pairing node 60 s (serial: pair, pair list, pair clear).
 */

// --- Blynk IoT: define HARUS sebelum include Blynk ---
// Rahasia Blynk di include/blynk_secrets.h (tidak ikut git); tanpa file itu dipakai placeholder.
#if __has_include("blynk_secrets.h")
#include "blynk_secrets.h"
#else
#include "blynk_secrets.example.h"
#endif
// #define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <BlynkSimpleEsp32.h>
#include "protocol.h"

// 1 = promiscuous sniffer (frame mgmt saja) untuk RSSI paket ESP-NOW (core 2.0.17 tidak memberi RSSI).
#define ENABLE_RSSI_SNIFF 1
#define BLYNK_HAS_V10 0   // template saat ini hanya V0..V9

// -------------------- KONFIGURASI --------------------
#define NUM_NODES        4
uint8_t NODE_MAC[NUM_NODES][6] = {{0}};     // hasil auto-pairing (NVS "pair"); nol = slot kosong
#define PAIR_WINDOW_MS   60000UL
#define NODES_EXPECTED_MASK 0x0F            // bit i = node i+1 terpasang (offline => alarm fault)

#define LCD_ADDR         0x27
#define PIN_SDA          21
#define PIN_SCL          22
#define PIN_BUTTON       27
#define PIN_BUZZER       26

#define AP_NAME          "Gateway-Setup"
#define AP_PASS          "12345678"         // min 8 char, GANTI

#define BLYNK_UPLOAD_MS  60000UL
#define NODE_TIMEOUT_MS  45000UL            // node offline jika diam > 45 detik
#define NEVER_SEEN_GRACE_MS 90000UL         // node belum pernah terdengar -> fault setelah ini
#define LCD_REFRESH_MS   500UL
#define LONGPRESS_MS     3000UL
#define PORTAL_HOLD_MS   8000UL             // tahan selama ini = portal, apa pun status alarm
#define SHORTPRESS_MAX   1000UL

#define HYST_T           2.0f
#define HYST_H           3.0f
#define CLEAR_CONFIRM    3                  // sampel valid "well inside" beruntun untuk clear latch
#define FAULT_CONFIRM    2                  // paket sensor-fault beruntun sebelum jadi alarm fault
#define THR_MUTE_REARM_MS   600000UL        // mute alarm threshold hangus 10 menit (jika masih aktif)
#define FAULT_MUTE_REARM_MS 1800000UL

#define WIFI_ATTEMPT_TIMEOUT_MS 15000UL
#define PORTAL_TIMEOUT_S 180
// -----------------------------------------------------

typedef struct {
  float    temperature;
  float    humidity;
  uint16_t last_seq;
  uint32_t last_seen_ms;
  uint8_t  last_status;
} node_state_t;

struct Thresholds { float tMin, tMax, hMin, hMax; };

node_state_t nodes[NUM_NODES];
Thresholds   th = {15.0f, 40.0f, 30.0f, 80.0f};
Preferences  prefs;
LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);

// WiFiManager: STA harus tetap aktif saat portal (ESP-NOW menerima di MAC STA). Anggota
// _disableSTAConn/_disableSTA protected, jadi lewat subclass.
class GwWiFiManager : public WiFiManager {
 public:
  void keepStaDuringPortal() { _disableSTAConn = false; _disableSTA = false; _usermode = WIFI_STA; }
};
GwWiFiManager wm;

// ---- state alarm (ditulis dari WiFi task di processSample, dibaca dari loop) ----
static portMUX_TYPE maskMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t thrMask       = 0;   // latch: bit i = node i+1 pernah/sedang di luar rentang
volatile uint8_t sensFaultMask = 0;   // sensor fault terkonfirmasi
uint8_t inRangeStreak[NUM_NODES], faultStreak[NUM_NODES];
uint8_t violSide[NUM_NODES];      // sisi batas yang dilanggar (VIOL_*), untuk hysteresis per sisi
#define VIOL_T_HI 1
#define VIOL_T_LO 2
#define VIOL_H_HI 4
#define VIOL_H_LO 8
uint8_t offlineMask = 0, faultMask = 0;          // dihitung di loop
uint8_t prevThrMask = 0, prevFaultMask = 0;
bool    alarmActive = false;                     // = thrMask != 0
bool    muteThr = false, muteFault = false;
uint32_t muteThrAt = 0, muteFaultAt = 0;
volatile uint32_t chirpStart = 0; volatile uint8_t chirpCount = 0;   // bunyi konfirmasi tombol
volatile uint8_t buzzMode = 0;
volatile float vioT = NAN, vioH = NAN; volatile uint8_t vioNode = 0;   // sampel pemicu latch terakhir                   // 0 off, 1 threshold, 2 fault

uint8_t  lcdPage = 0;                // 0=data, 1=konektivitas, 2=threshold/alarm, 3=setup portal
uint32_t lastLcdRefresh = 0;
uint32_t bootMillis     = 0;
bool     paramsToSave   = false;

char tminBuf[8], tmaxBuf[8], hminBuf[8], hmaxBuf[8];
WiFiManagerParameter *p_tmin, *p_tmax, *p_hmin, *p_hmax;

// ---- state jaringan ----
uint8_t  gwChannel = ESPNOW_CHANNEL;    // channel terakhir yang diketahui (NVS)
uint8_t  gwBssid[6]; bool hasBssid = false;
bool     wifiWasUp = false, wifiConnecting = false;
uint32_t wifiAttemptStart = 0, nextWifiTry = 0;
uint8_t  wifiAttemptNo = 0, wifiBackoffIdx = 0;
uint32_t nextPortalTry = 0, portalStartedAt = 0;
bool     portalWasActive = false;
String   savedSsid, savedPsk;

#define MAX_NETS 5
struct WifiEntry { char ssid[33]; char pass[65]; };
WifiEntry nets[MAX_NETS]; uint8_t netCount = 0;   // urut: paling baru dipakai di depan
bool     scanRunning = false;
uint32_t scanStartedAt = 0;
uint8_t  failsSinceScan = 0;

bool nodeOnline(int i);
void diagLoop();
uint32_t pairUntil = 0;           // != 0: mode pairing aktif sampai millis() ini
char     pairMsg[21] = "";
bool     btnIgnore = false;       // tombol masih ditahan sejak boot: abaikan sampai dilepas

static bool slotEmpty(int i) { static const uint8_t z[6] = {0}; return memcmp(NODE_MAC[i], z, 6) == 0; }
void loadPairs() {
  prefs.begin("pair", true);
  if (prefs.getBytesLength("macs") == sizeof(NODE_MAC)) prefs.getBytes("macs", NODE_MAC, sizeof(NODE_MAC));
  prefs.end();
}
void savePairs() { prefs.begin("pair", false); prefs.putBytes("macs", NODE_MAC, sizeof(NODE_MAC)); prefs.end(); }
void pairingStart() {
  pairUntil = millis() + PAIR_WINDOW_MS; if (!pairUntil) pairUntil = 1;
  strcpy(pairMsg, "menunggu node...");
  lastLcdRefresh = 0;
  Serial.println("[PAIR] mode pairing AKTIF 60 s");
}
// Nomor untuk node ini: yang sudah dikenal tetap; nomor yang diminta bila kosong/offline;
// selain itu slot kosong, lalu slot yang offline (unit pengganti). -1 = penuh.
int assignSlot(const uint8_t *mac, uint8_t want) {
  int cur = -1;
  for (int i = 0; i < NUM_NODES; i++) if (memcmp(NODE_MAC[i], mac, 6) == 0) cur = i;
  int pick = -1;
  if (want >= 1 && want <= NUM_NODES && (cur == want - 1 || slotEmpty(want - 1) || !nodeOnline(want - 1))) pick = want - 1;
  if (pick < 0) pick = cur;
  for (int i = 0; i < NUM_NODES && pick < 0; i++) if (slotEmpty(i) && !nodeOnline(i)) pick = i;
  for (int i = 0; i < NUM_NODES && pick < 0; i++) if (!nodeOnline(i)) pick = i;
  if (pick < 0) return -1;
  if (cur >= 0 && cur != pick) memset(NODE_MAC[cur], 0, 6);
  if (memcmp(NODE_MAC[pick], mac, 6) != 0 || (cur >= 0 && cur != pick)) { memcpy(NODE_MAC[pick], mac, 6); savePairs(); }
  return pick;
}

// ============================================================
//  NVS
// ============================================================
void loadThresholds() {
  prefs.begin("cfg", true);
  th.tMin = prefs.getFloat("tmin", 15.0f);
  th.tMax = prefs.getFloat("tmax", 40.0f);
  th.hMin = prefs.getFloat("hmin", 30.0f);
  th.hMax = prefs.getFloat("hmax", 80.0f);
  prefs.end();
}
void saveThresholds() {
  prefs.begin("cfg", false);
  prefs.putFloat("tmin", th.tMin);
  prefs.putFloat("tmax", th.tMax);
  prefs.putFloat("hmin", th.hMin);
  prefs.putFloat("hmax", th.hMax);
  prefs.end();
  Serial.printf("Threshold tersimpan: T[%.1f..%.1f] H[%.1f..%.1f]\n", th.tMin, th.tMax, th.hMin, th.hMax);
}
void loadNetPrefs() {
  prefs.begin("net", true);
  gwChannel = prefs.getUChar("ch", ESPNOW_CHANNEL);
  hasBssid  = prefs.getBytes("bssid", gwBssid, 6) == 6;
  prefs.end();
  if (gwChannel < 1 || gwChannel > 13) gwChannel = ESPNOW_CHANNEL;
}
void saveNetPrefs(uint8_t ch, const uint8_t *bssid) {
  prefs.begin("net", false);
  if (prefs.getUChar("ch", 0) != ch) prefs.putUChar("ch", ch);
  uint8_t old[6];
  if (prefs.getBytes("bssid", old, 6) != 6 || memcmp(old, bssid, 6) != 0) prefs.putBytes("bssid", bssid, 6);
  prefs.end();
  gwChannel = ch;
  memcpy(gwBssid, bssid, 6); hasBssid = true;
}

void saveNets() {
  prefs.begin("wifilist", false);
  if (netCount) prefs.putBytes("nets", nets, netCount * sizeof(WifiEntry));
  else prefs.remove("nets");
  prefs.end();
}
void loadNets() {
  prefs.begin("wifilist", true);
  size_t len = prefs.getBytesLength("nets");
  netCount = 0;
  if (len && len <= sizeof(nets) && len % sizeof(WifiEntry) == 0 && prefs.getBytes("nets", nets, len) == len)
    netCount = len / sizeof(WifiEntry);
  prefs.end();
}
int findNet(const String &ssid) {
  for (int i = 0; i < netCount; i++) if (ssid == nets[i].ssid) return i;
  return -1;
}
// Taruh jaringan ini di urutan pertama; yang paling lama tidak dipakai terbuang.
void rememberNet(const String &ssid, const String &pass) {
  if (!ssid.length()) return;
  int i = findNet(ssid);
  if (i == 0 && pass == nets[0].pass) return;       // sudah benar: hemat tulis flash
  if (i < 0) { i = netCount < MAX_NETS ? netCount++ : MAX_NETS - 1; }
  for (; i > 0; i--) nets[i] = nets[i - 1];
  memset(&nets[0], 0, sizeof(WifiEntry));
  strncpy(nets[0].ssid, ssid.c_str(), 32); strncpy(nets[0].pass, pass.c_str(), 64);
  saveNets();
  Serial.printf("[WIFI] daftar tersimpan: %u jaringan, terbaru=%s\n", netCount, nets[0].ssid);
}

// ============================================================
//  Diagnostik (serial). Callback ESP-NOW jalan di WiFi task: jangan print di sana.
// ============================================================
enum DiagKind : uint8_t { DIAG_OK, DIAG_BAD_LEN, DIAG_BAD_ID, DIAG_PROBE, DIAG_PAIR, DIAG_FOREIGN };
struct DiagEvent {
  uint8_t  mac[6];
  uint8_t  kind;
  int      len;
  int8_t   rssi;
  uint8_t  node_id;
  uint16_t seq;
  uint8_t  status;
  float    t, h;
  uint32_t ms;
};
struct NodeDiag { uint32_t rx = 0, lost = 0, dup = 0, resets = 0, badMac = 0, probes = 0; bool seen = false; uint16_t lastSeq = 0; int8_t rssi = 0; };

static QueueHandle_t diagQ = nullptr;
static NodeDiag      diagNode[NUM_NODES];
static uint32_t      diagBadLen = 0, diagBadId = 0, diagQDrop = 0, lastSummary = 0;

struct RssiEntry { uint8_t mac[6]; int8_t rssi; uint32_t ms; };
static RssiEntry rssiTab[8];
static portMUX_TYPE rssiMux = portMUX_INITIALIZER_UNLOCKED;

static void rssiStore(const uint8_t *mac, int8_t rssi) {
  portENTER_CRITICAL(&rssiMux);
  int slot = -1; uint32_t oldest = 0xFFFFFFFF; int oldIdx = 0;
  for (int i = 0; i < 8; i++) {
    if (rssiTab[i].ms && memcmp(rssiTab[i].mac, mac, 6) == 0) { slot = i; break; }
    if (rssiTab[i].ms < oldest) { oldest = rssiTab[i].ms; oldIdx = i; }
  }
  if (slot < 0) slot = oldIdx;
  memcpy(rssiTab[slot].mac, mac, 6);
  rssiTab[slot].rssi = rssi;
  rssiTab[slot].ms = millis() | 1;
  portEXIT_CRITICAL(&rssiMux);
}
static int8_t rssiLookup(const uint8_t *mac) {
  int8_t r = 0;
  portENTER_CRITICAL(&rssiMux);
  for (int i = 0; i < 8; i++) if (rssiTab[i].ms && memcmp(rssiTab[i].mac, mac, 6) == 0) { r = rssiTab[i].rssi; break; }
  portEXIT_CRITICAL(&rssiMux);
  return r;
}

#if ENABLE_RSSI_SNIFF
static void IRAM_ATTR sniffCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  const uint8_t *f = p->payload;
  if (p->rx_ctrl.sig_len < 28) return;
  if (f[0] != 0xD0 || f[24] != 127 || f[25] != 0x18 || f[26] != 0xFE || f[27] != 0x34) return;
  rssiStore(f + 10, (int8_t)p->rx_ctrl.rssi);
}
static void startRssiSniffer() {
  wifi_promiscuous_filter_t flt = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT };
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(sniffCb);
  esp_err_t e = esp_wifi_set_promiscuous(true);
  Serial.printf("RSSI sniffer: %s\n", e == ESP_OK ? "aktif" : esp_err_to_name(e));
}
#endif

static void diagPush(const uint8_t *mac, const sensor_packet_t *pkt, int len, DiagKind kind, uint8_t probeNode = 0) {
  if (!diagQ) return;
  DiagEvent e = {};
  memcpy(e.mac, mac, 6);
  e.kind = kind; e.len = len; e.ms = millis();
  e.rssi = rssiLookup(mac);
  if (pkt) { e.node_id = pkt->node_id; e.seq = pkt->seq; e.status = pkt->status; e.t = pkt->temperature; e.h = pkt->humidity; }
  else e.node_id = probeNode;
  if (xQueueSend(diagQ, &e, 0) != pdTRUE) diagQDrop++;
}

// Balas probe channel-hunting dengan channel radio saat ini (dipanggil dari loop, bukan callback).
static void replyChannel(const uint8_t *mac) {
  if (!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, mac, 6);
    p.channel = 0; p.ifidx = WIFI_IF_STA; p.encrypt = false;
    if (esp_now_add_peer(&p) != ESP_OK) return;
  }
  uint8_t pch = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pch, &sc);
  chan_packet_t r = {{'C', 'H', 'N'}, pch};
  esp_now_send(mac, (uint8_t *)&r, sizeof(r));
}

static void diagPrintEvent(const DiagEvent &e) {
  char m[18];
  snprintf(m, sizeof m, "%02X:%02X:%02X:%02X:%02X:%02X", e.mac[0], e.mac[1], e.mac[2], e.mac[3], e.mac[4], e.mac[5]);
  if (e.kind == DIAG_BAD_LEN) {
    diagBadLen++;
    Serial.printf("[RX] DIBUANG panjang=%d (harus %u) dari %s -> struct node/gateway beda versi?\n", e.len, (unsigned)sizeof(sensor_packet_t), m);
    return;
  }
  if (e.kind == DIAG_BAD_ID) {
    diagBadId++;
    Serial.printf("[RX] DIBUANG node_id=%u di luar 1..%d dari %s\n", e.node_id, NUM_NODES, m);
    return;
  }
  if (e.kind == DIAG_PAIR) {
    if (!pairUntil) { Serial.printf("[PAIR] permintaan dari %s diabaikan (mode pairing tidak aktif)\n", m); return; }
    int slot = assignSlot(e.mac, e.node_id);
    if (slot < 0) { Serial.printf("[PAIR] %s ditolak: semua 4 slot terisi dan online\n", m); strcpy(pairMsg, "slot penuh"); return; }
    if (!esp_now_is_peer_exist(e.mac)) {
      esp_now_peer_info_t p = {};
      memcpy(p.peer_addr, e.mac, 6); p.ifidx = WIFI_IF_STA;
      esp_now_add_peer(&p);
    }
    uint8_t pch = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pch, &sc);
    pair_ack_t ak = {{'P', 'A', 'K'}, (uint8_t)(slot + 1), pch};
    esp_now_send(e.mac, (uint8_t *)&ak, sizeof(ak));
    Serial.printf("[PAIR] %s -> node %d (ch %u)\n", m, slot + 1, pch);
    snprintf(pairMsg, sizeof pairMsg, "OK: node %d", slot + 1);
    pairUntil = millis() + PAIR_WINDOW_MS; lastLcdRefresh = 0;   // perpanjang untuk node berikutnya
    return;
  }
  if (e.kind == DIAG_FOREIGN) {
    diagNode[e.node_id - 1].badMac++;
    Serial.printf("[RX] DIBUANG: node_id=%u dari %s, slot itu dipasangkan dengan unit lain\n", e.node_id, m);
    return;
  }
  if (e.kind == DIAG_PROBE) {
    replyChannel(e.mac);
    if (e.node_id >= 1 && e.node_id <= NUM_NODES) diagNode[e.node_id - 1].probes++;
    Serial.printf("[PROBE] node=%u dari %s rssi=%d (node sedang channel-hunting, channel gateway=%u)\n", e.node_id, m, (int)e.rssi, gwChannel);
    return;
  }
  NodeDiag &d = diagNode[e.node_id - 1];
  const char *note = "";
  char gap[40] = "";
  if (d.seen) {
    uint16_t diff = (uint16_t)(e.seq - d.lastSeq);
    if (diff == 0)               { d.dup++; note = " DUPLIKAT"; }
    else if (diff == 1)          { }
    else if (diff < 1000)        { d.lost += diff - 1; snprintf(gap, sizeof gap, " HILANG=%u", diff - 1); }
    else                         { d.resets++; note = " SEQ-MUNDUR(node reboot?)"; }
  }
  d.seen = true; d.lastSeq = e.seq; d.rx++; d.rssi = e.rssi;

  bool macOk = !slotEmpty(e.node_id - 1);   // unit lain sudah dibuang di handleRecv

  char rs[8];
  if (e.rssi) snprintf(rs, sizeof rs, "%d", (int)e.rssi); else strcpy(rs, "n/a");
  Serial.printf("[RX] node=%u seq=%u T=%.2f H=%.2f status=0x%02X rssi=%s mac=%s%s%s%s\n",
                e.node_id, e.seq, e.t, e.h, e.status, rs, m, macOk ? "" : " (belum dipasangkan)", gap, note);
  if (!(e.status & ST_SENSOR_OK))
    Serial.printf("[FAULT] node=%u sensor fault bits=0x%02X%s%s%s%s%s%s\n", e.node_id, e.status,
                  (e.status & ST_BUSY_TIMEOUT) ? " BUSY_TIMEOUT" : "", (e.status & ST_CRC_FAIL) ? " CRC_FAIL" : "",
                  (e.status & ST_NOT_CALIB) ? " NOT_CALIB" : "", (e.status & ST_RANGE_FAIL) ? " RANGE_FAIL" : "",
                  (e.status & ST_I2C_FAIL) ? " I2C_FAIL" : "", (e.status & ST_RECOVERED) ? " RECOVERED" : "");
  else if (e.status & ST_RECOVERED)
    Serial.printf("[INFO] node=%u habis I2C recovery\n", e.node_id);
}

static void maskStr(uint8_t mask, char *out, size_t n) {   // mis. "1,3" atau "-"
  out[0] = 0;
  for (int i = 0; i < NUM_NODES; i++) if (mask & (1 << i)) { char t[4]; snprintf(t, sizeof t, "%s%d", out[0] ? "," : "", i + 1); strlcat(out, t, n); }
  if (!out[0]) strlcpy(out, "-", n);
}

void diagLoop() {
  DiagEvent e;
  while (diagQ && xQueueReceive(diagQ, &e, 0) == pdTRUE) diagPrintEvent(e);

  if (millis() - lastSummary < 30000UL) return;
  lastSummary = millis();
  uint8_t pch = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pch, &sc);
  char a[12], b[12], c[12];
  maskStr(thrMask, a, sizeof a); maskStr(faultMask, b, sizeof b); maskStr(offlineMask, c, sizeof c);
  Serial.printf("[SUM] up=%lus ch=%u(stored=%u) wifi=%s rssi_ap=%d blynk=%d portal=%d heap=%u thr_latch=%s fault=%s offline=%s mute(thr=%d,flt=%d) bad_len=%lu bad_id=%lu q_drop=%lu\n",
                (unsigned long)(millis() / 1000), pch, gwChannel, WiFi.status() == WL_CONNECTED ? "UP" : "DOWN",
                WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0, (int)Blynk.connected(), (int)wm.getConfigPortalActive(),
                (unsigned)ESP.getFreeHeap(), a, b, c, (int)muteThr, (int)muteFault,
                (unsigned long)diagBadLen, (unsigned long)diagBadId, (unsigned long)diagQDrop);
  for (int i = 0; i < NUM_NODES; i++) {
    const NodeDiag &d = diagNode[i];
    uint32_t age = nodes[i].last_seen_ms ? (millis() - nodes[i].last_seen_ms) / 1000 : 0;
    uint32_t tot = d.rx + d.lost;
    Serial.printf("[SUM]  N%d %s age=%lus rx=%lu lost=%lu (%.1f%%) dup=%lu resets=%lu badmac=%lu probes=%lu rssi=%d\n", i + 1,
                  nodeOnline(i) ? "ONLINE " : (d.seen ? "OFFLINE" : "NEVER  "), (unsigned long)age,
                  (unsigned long)d.rx, (unsigned long)d.lost, tot ? 100.0f * d.lost / tot : 0.0f, (unsigned long)d.dup,
                  (unsigned long)d.resets, (unsigned long)d.badMac, (unsigned long)d.probes, (int)d.rssi);
  }
}

// ============================================================
//  ESP-NOW receive
// ============================================================
// Dipanggil dari WiFi task. Update latch tidak boleh terlewat walau loop() sedang sibuk.
static void processSample(int idx, const sensor_packet_t &pkt) {
  const uint8_t bit = 1 << idx;
  bool valid = (pkt.status & ST_SENSOR_OK) && !isnan(pkt.temperature) && !isnan(pkt.humidity);
  if (!valid) {
    inRangeStreak[idx] = 0;
    if (faultStreak[idx] < 255) faultStreak[idx]++;
    if (faultStreak[idx] >= FAULT_CONFIRM) { portENTER_CRITICAL(&maskMux); sensFaultMask |= bit; portEXIT_CRITICAL(&maskMux); }
    return;       // data tidak valid: TIDAK menghapus latch threshold
  }
  faultStreak[idx] = 0;
  float t = pkt.temperature, h = pkt.humidity;
  uint8_t side = (t > th.tMax ? VIOL_T_HI : 0) | (t < th.tMin ? VIOL_T_LO : 0) |
                 (h > th.hMax ? VIOL_H_HI : 0) | (h < th.hMin ? VIOL_H_LO : 0);
  portENTER_CRITICAL(&maskMux);
  sensFaultMask &= ~bit;
  if (side) {
    thrMask |= bit; violSide[idx] |= side; inRangeStreak[idx] = 0; vioT = t; vioH = h; vioNode = idx + 1;
  } else if (thrMask & bit) {
    // Hysteresis hanya pada sisi yang dilanggar. Menuntut jarak dari KEDUA sisi membuat latch
    // tidak pernah hilang bila jendela threshold sempit (mis. 30..35 C).
    uint8_t v = violSide[idx];
    bool recovered = !((v & VIOL_T_HI) && t > th.tMax - HYST_T) && !((v & VIOL_T_LO) && t < th.tMin + HYST_T) &&
                     !((v & VIOL_H_HI) && h > th.hMax - HYST_H) && !((v & VIOL_H_LO) && h < th.hMin + HYST_H);
    if (recovered) { if (++inRangeStreak[idx] >= CLEAR_CONFIRM) { thrMask &= ~bit; violSide[idx] = 0; } }
    else inRangeStreak[idx] = 0;
  } else violSide[idx] = 0;
  portEXIT_CRITICAL(&maskMux);
}

void handleRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len == (int)sizeof(probe_packet_t) && data[0] == 'P' && data[1] == 'R' && data[2] == 'B') {
    diagPush(mac, nullptr, len, DIAG_PROBE, data[3]);
    return;
  }
  if (len == (int)sizeof(pair_req_t) && data[0] == 'P' && data[1] == 'R' && data[2] == 'Q') {
    diagPush(mac, nullptr, len, DIAG_PAIR, data[3]);
    return;
  }
  if (len != (int)sizeof(sensor_packet_t)) { diagPush(mac, nullptr, len, DIAG_BAD_LEN); return; }
  sensor_packet_t pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.node_id < 1 || pkt.node_id > NUM_NODES) { diagPush(mac, &pkt, len, DIAG_BAD_ID); return; }
  if (!slotEmpty(pkt.node_id - 1) && memcmp(mac, NODE_MAC[pkt.node_id - 1], 6) != 0) {
    diagPush(mac, &pkt, len, DIAG_FOREIGN);
    return;
  }
  diagPush(mac, &pkt, len, DIAG_OK);

  int idx = pkt.node_id - 1;
  bool ok = (pkt.status & ST_SENSOR_OK) != 0;
  nodes[idx].temperature = ok ? pkt.temperature : NAN;
  nodes[idx].humidity    = ok ? pkt.humidity    : NAN;
  nodes[idx].last_seq    = pkt.seq;
  nodes[idx].last_status = pkt.status;
  nodes[idx].last_seen_ms = millis();
  processSample(idx, pkt);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handleRecv(info->src_addr, data, len); }
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handleRecv(mac, data, len); }
#endif

bool nodeOnline(int i) {
  return nodes[i].last_seen_ms != 0 && (millis() - nodes[i].last_seen_ms) < NODE_TIMEOUT_MS;
}
int onlineCount() { int c = 0; for (int i = 0; i < NUM_NODES; i++) if (nodeOnline(i)) c++; return c; }

void initEspNow() {
  if (!diagQ) diagQ = xQueueCreate(16, sizeof(DiagEvent));
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init GAGAL, restart...");
    delay(100);
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);
#if ENABLE_RSSI_SNIFF
  startRssiSniffer();
#endif
  uint8_t pch = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pch, &sc);
  Serial.printf("ESP-NOW siap. channel(esp_wifi)=%u stored=%u\n", pch, gwChannel);
}

// Watchdog: WiFiManager/WiFi mode change bisa mematikan ESP-NOW. Cek tiap 2 s.
void ensureEspNow() {
  static uint32_t last = 0;
  if (millis() - last < 2000) return;
  last = millis();
  if (WiFi.getMode() == WIFI_OFF) { Serial.println("[RADIO] mode OFF, nyalakan STA"); WiFi.mode(WIFI_STA); WiFi.setSleep(false); }
  esp_now_peer_num_t pn;
  if (esp_now_get_peer_num(&pn) == ESP_ERR_ESPNOW_NOT_INIT) { Serial.println("[RADIO] ESP-NOW mati, init ulang"); initEspNow(); }
#if ENABLE_RSSI_SNIFF
  bool pm = false; esp_wifi_get_promiscuous(&pm);
  if (!pm) { esp_wifi_set_promiscuous_filter(nullptr); startRssiSniffer(); }
#endif
}

// ============================================================
//  Alarm & buzzer
// ============================================================
void evaluateAlarm() {
  uint8_t off = 0;
  for (int i = 0; i < NUM_NODES; i++) {
    if (!(NODES_EXPECTED_MASK & (1 << i))) continue;
    bool offline = nodes[i].last_seen_ms ? !nodeOnline(i) : ((millis() - bootMillis) > NEVER_SEEN_GRACE_MS);
    if (offline) off |= (1 << i);
  }
  offlineMask = off;
  uint8_t thr = thrMask;
  uint8_t flt = (sensFaultMask | off) & NODES_EXPECTED_MASK;
  faultMask = flt;
  alarmActive = (thr != 0);

  // alarm baru -> re-arm buzzer; mute hangus periodik jika kondisi masih ada
  if (thr & ~prevThrMask) { muteThr = false; }
  if (flt & ~prevFaultMask) { muteFault = false; }
  if (muteThr && thr && millis() - muteThrAt > THR_MUTE_REARM_MS) { muteThr = false; Serial.println("[ALARM] mute threshold hangus, buzzer bunyi lagi"); }
  if (muteFault && flt && millis() - muteFaultAt > FAULT_MUTE_REARM_MS) { muteFault = false; }
  if (!thr) muteThr = false;
  if (!flt) muteFault = false;

  if (thr != prevThrMask || flt != prevFaultMask) {
    char a[12], b[12], c[12];
    maskStr(thr, a, sizeof a); maskStr(flt, b, sizeof b); maskStr(off, c, sizeof c);
    Serial.printf("[ALARM] threshold_latch=%s fault=%s (offline=%s) pemicu_terakhir=N%u T=%.2f H=%.2f batas T[%.1f..%.1f] H[%.1f..%.1f]\n",
                  a, b, c, (unsigned)vioNode, (float)vioT, (float)vioH, th.tMin, th.tMax, th.hMin, th.hMax);
    prevThrMask = thr; prevFaultMask = flt;
  }
  buzzMode = (thr && !muteThr) ? 1 : ((flt && !muteFault) ? 2 : 0);
}

// Buzzer di task sendiri: pola tetap benar walau loop() sibuk (portal save, dll).
static void buzzerTask(void *) {
  for (;;) {
    uint8_t m = buzzMode;
    uint32_t ph;
    bool on = false;
    if (m == 1)      { ph = millis() % 300;  on = ph < 150; }     // threshold: beep-beep cepat
    else if (m == 2) { ph = millis() % 2000; on = ph < 300; }     // fault/offline: 1 beep panjang tiap 2 s
    uint32_t dt = millis() - chirpStart;
    if (chirpCount && dt < (uint32_t)chirpCount * 160) on = (dt % 160) < 80;
    else chirpCount = 0;
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ACK paksa: hapus latch threshold untuk node yang tidak bisa mengonfirmasi (offline/sensor fault).
// Node online dengan data di luar rentang akan latch lagi pada sampel berikutnya.
void ackLatched() {
  uint8_t clear = 0;
  for (int i = 0; i < NUM_NODES; i++) if (!nodeOnline(i) || (sensFaultMask & (1 << i))) clear |= (1 << i);
  portENTER_CRITICAL(&maskMux);
  thrMask &= ~clear;
  portEXIT_CRITICAL(&maskMux);
  Serial.printf("[ALARM] ACK operator: latch node offline/fault dihapus (mask=0x%02X)\n", clear);
}

// ============================================================
//  WiFiManager / portal (non-blocking)
// ============================================================
void refreshParams() {
  dtostrf(th.tMin, 0, 1, tminBuf); dtostrf(th.tMax, 0, 1, tmaxBuf);
  dtostrf(th.hMin, 0, 1, hminBuf); dtostrf(th.hMax, 0, 1, hmaxBuf);
  p_tmin->setValue(tminBuf, 8); p_tmax->setValue(tmaxBuf, 8);
  p_hmin->setValue(hminBuf, 8); p_hmax->setValue(hmaxBuf, 8);
}
void buildParams() {
  dtostrf(th.tMin, 0, 1, tminBuf); dtostrf(th.tMax, 0, 1, tmaxBuf);
  dtostrf(th.hMin, 0, 1, hminBuf); dtostrf(th.hMax, 0, 1, hmaxBuf);
  p_tmin = new WiFiManagerParameter("tmin", "Suhu Min (C)", tminBuf, 8);
  p_tmax = new WiFiManagerParameter("tmax", "Suhu Max (C)", tmaxBuf, 8);
  p_hmin = new WiFiManagerParameter("hmin", "Hum Min (%)",  hminBuf, 8);
  p_hmax = new WiFiManagerParameter("hmax", "Hum Max (%)",  hmaxBuf, 8);
  wm.addParameter(p_tmin); wm.addParameter(p_tmax); wm.addParameter(p_hmin); wm.addParameter(p_hmax);
}
void applyParamsFromPortal() {
  Thresholds old = th;
  th.tMin = atof(p_tmin->getValue()); th.tMax = atof(p_tmax->getValue());
  th.hMin = atof(p_hmin->getValue()); th.hMax = atof(p_hmax->getValue());
  if (th.tMin < th.tMax && th.hMin < th.hMax) saveThresholds();
  else { Serial.println("Threshold tidak valid (min>=max), diabaikan."); th = old; }
}
void saveParamCallback() { paramsToSave = true; }
void apCallback(WiFiManager *) { Serial.printf("[PORTAL] AP '%s' aktif (channel %u)\n", AP_NAME, gwChannel); }

bool wifiHasCreds() { return savedSsid.length() > 0; }
// WiFi.SSID() di core 2.0.17 hanya mengembalikan AP yang SEDANG terhubung. Kredensial tersimpan
// harus dibaca dari esp_wifi_get_config.
void loadSavedCreds() {
  wifi_config_t c;
  savedSsid = ""; savedPsk = "";
  if (esp_wifi_get_config(WIFI_IF_STA, &c) == ESP_OK && c.sta.ssid[0]) {
    savedSsid = String((const char *)c.sta.ssid);
    savedPsk  = String((const char *)c.sta.password);
  }
}

void portalStart() {
  if (wm.getConfigPortalActive()) return;
  refreshParams();
  paramsToSave = false;
  wm.setWiFiAPChannel(gwChannel);          // AP satu channel dengan ESP-NOW (jika STA belum connect)
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
  Serial.println("[PORTAL] start (non-blocking), monitoring tetap jalan");
  wifiConnecting = false;                  // jeda upaya connect sendiri selama portal
  if (scanRunning) { scanRunning = false; WiFi.scanDelete(); }
  portalStartedAt = millis();
  wm.startConfigPortal(AP_NAME, AP_PASS);
  lcdPage = 3;
}
void portalStop() {
  if (!wm.getConfigPortalActive()) return;
  Serial.println("[PORTAL] stop oleh operator");
  wm.stopConfigPortal();
}

// ============================================================
//  WiFi: reconnect terkendali (backoff, kunci channel/BSSID)
// ============================================================
static const uint32_t WIFI_BACKOFF_S[] = {5, 10, 20, 40, 60, 120};

void lockChannel() {            // saat tidak connect: diam di channel node
  if (WiFi.getMode() & WIFI_AP) return;   // AP portal sudah di channel yang sama
  esp_wifi_set_channel(gwChannel, WIFI_SECOND_CHAN_NONE);
}

void wifiOnUp() {
  uint8_t ch = WiFi.channel();
  const uint8_t *b = WiFi.BSSID();
  loadSavedCreds(); rememberNet(savedSsid, savedPsk); failsSinceScan = 0;
  Serial.printf("[WIFI] UP ssid=%s ip=%s ch=%u rssi=%d\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), ch, WiFi.RSSI());
  if (ch != gwChannel) Serial.printf("[WIFI] CHANNEL ROUTER %u != tersimpan %u. Node harus channel-hunting (perlu ~1-3 menit).\n", ch, gwChannel);
  if (b) saveNetPrefs(ch, b);
  wifiBackoffIdx = 0; wifiAttemptNo = 0; wifiConnecting = false;
}
void wifiOnDown() {
  Serial.printf("[WIFI] DOWN. Kunci kembali ke channel %u, coba lagi dgn backoff.\n", gwChannel);
  wifiConnecting = false;
  nextWifiTry = millis() + 5000;
  lockChannel();
}

void wifiBeginAttempt() {
  bool locked = hasBssid && (wifiAttemptNo % 4 != 3);   // tiap percobaan ke-4 tanpa BSSID (router ganti AP/channel)
  Serial.printf("[WIFI] connect #%u ssid=%s %s ch=%u\n", wifiAttemptNo + 1, savedSsid.c_str(),
                locked ? "BSSID-locked" : "channel-hint", gwChannel);
  WiFi.begin(savedSsid.c_str(), savedPsk.c_str(), gwChannel, locked ? gwBssid : nullptr, true);
  wifiConnecting = true;
  wifiAttemptStart = millis();
}

// Setelah 2x gagal: cari jaringan tersimpan lain yang terlihat, pilih sinyal terkuat.
// Scan memindah-mindah channel, jadi paket node bisa hilang sesaat (~2-3 s); hanya saat WiFi putus.
void scanService() {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING && millis() - scanStartedAt < 15000) return;
  scanRunning = false;
  int best = -1, bestAp = -1, bestRssi = -127;
  for (int a = 0; a < n; a++) {
    int i = findNet(WiFi.SSID(a));
    if (i >= 0 && WiFi.RSSI(a) > bestRssi) { best = i; bestAp = a; bestRssi = WiFi.RSSI(a); }
  }
  if (best >= 0) {
    savedSsid = nets[best].ssid; savedPsk = nets[best].pass;
    uint8_t bssid[6]; memcpy(bssid, WiFi.BSSID(bestAp), 6);
    uint8_t ch = WiFi.channel(bestAp);
    Serial.printf("[WIFI] scan: pilih '%s' ch=%u rssi=%d\n", savedSsid.c_str(), ch, bestRssi);
    hasBssid = false;
    WiFi.begin(savedSsid.c_str(), savedPsk.c_str(), ch, bssid, true);
    wifiConnecting = true; wifiAttemptStart = millis();
  } else {
    Serial.println("[WIFI] scan: tidak ada jaringan tersimpan yang terlihat");
    lockChannel();
  }
  WiFi.scanDelete();
}

void wifiService() {
  // Portal aktif: proses portal, jeda upaya connect sendiri.
  if (wm.getConfigPortalActive()) {
    portalWasActive = true;
    wm.process();
    if (paramsToSave) { paramsToSave = false; applyParamsFromPortal(); }
    if (!wm.getConfigPortalActive()) goto portal_ended;
    return;
  }
portal_ended:
  if (portalWasActive) {
    portalWasActive = false;
    Serial.println("[PORTAL] selesai");
    if (paramsToSave) { paramsToSave = false; applyParamsFromPortal(); }
    loadSavedCreds();   // mungkin kredensial baru
    wifiAttemptNo = 0; wifiBackoffIdx = 0; nextWifiTry = millis();
    if (lcdPage == 3) lcdPage = 0;
    lastLcdRefresh = 0;
    lockChannel();
  }

  bool up = (WiFi.status() == WL_CONNECTED);
  if (up) {
    if (!wifiWasUp) { wifiWasUp = true; wifiOnUp(); }
    return;
  }
  if (wifiWasUp) { wifiWasUp = false; wifiOnDown(); }

  if (!wifiHasCreds()) {                    // belum pernah di-setup: buka portal (non-blocking)
    if (millis() >= nextPortalTry) { nextPortalTry = millis() + 30000; portalStart(); }
    return;
  }

  if (scanRunning) { scanService(); return; }

  if (wifiConnecting) {
    if (millis() - wifiAttemptStart > WIFI_ATTEMPT_TIMEOUT_MS) {
      uint32_t d = WIFI_BACKOFF_S[wifiBackoffIdx] * 1000UL;
      Serial.printf("[WIFI] gagal (status=%d). Percobaan berikut %lu s lagi (router belum naik? portal TIDAK dibuka).\n",
                    (int)WiFi.status(), (unsigned long)(d / 1000));
      WiFi.disconnect(false, false);
      wifiConnecting = false;
      wifiAttemptNo++;
      if (wifiBackoffIdx < (sizeof(WIFI_BACKOFF_S) / sizeof(WIFI_BACKOFF_S[0])) - 1) wifiBackoffIdx++;
      nextWifiTry = millis() + d;
      lockChannel();
      if (netCount > 1 && ++failsSinceScan >= 2) {
        failsSinceScan = 0;
        scanRunning = WiFi.scanNetworks(true) == WIFI_SCAN_RUNNING;
        scanStartedAt = millis();
      }
    }
    return;
  }
  if (millis() >= nextWifiTry) wifiBeginAttempt();
}

// Provisioning lewat serial (password tidak ada di source): "wifi SSID|PASSWORD" atau "wifi clear".
void handleSerialCmd(String c) {
  c.trim();
  if (c == "pair") pairingStart();
  else if (c == "pair list") {
    for (int i = 0; i < NUM_NODES; i++)
      Serial.printf("[PAIR] node %d: %02X:%02X:%02X:%02X:%02X:%02X%s\n", i + 1, NODE_MAC[i][0], NODE_MAC[i][1], NODE_MAC[i][2],
                    NODE_MAC[i][3], NODE_MAC[i][4], NODE_MAC[i][5], slotEmpty(i) ? " (kosong)" : "");
  } else if (c == "pair clear") {
    memset(NODE_MAC, 0, sizeof(NODE_MAC)); savePairs();
    Serial.println("[PAIR] semua slot dikosongkan");
  } else if (c.startsWith("wifi clear")) {
    WiFi.disconnect(false, true);
    savedSsid = ""; savedPsk = ""; wifiConnecting = false;
    netCount = 0; saveNets();
    Serial.println("[WIFI] semua kredensial dihapus");
  } else if (c == "wifi list") {
    Serial.printf("[WIFI] %u/%u jaringan tersimpan:\n", netCount, MAX_NETS);
    for (int i = 0; i < netCount; i++) Serial.printf("  %d. %s\n", i + 1, nets[i].ssid);
  } else if (c.startsWith("wifi forget ")) {
    int i = findNet(c.substring(12));
    if (i < 0) { Serial.println("[WIFI] SSID tidak ada di daftar"); return; }
    for (; i + 1 < netCount; i++) nets[i] = nets[i + 1];
    netCount--; saveNets();
    Serial.println("[WIFI] dihapus dari daftar");
  } else if (c.startsWith("wifi ")) {
    int bar = c.indexOf('|');
    String ssid = c.substring(5, bar < 0 ? c.length() : bar);
    String pass = bar < 0 ? "" : c.substring(bar + 1);
    if (ssid.length() == 0 || ssid.length() > 32) { Serial.println("[WIFI] SSID kosong/terlalu panjang"); return; }
    savedSsid = ssid; savedPsk = pass;
    hasBssid = false;                          // router baru: jangan pakai BSSID lama
    WiFi.begin(savedSsid.c_str(), savedPsk.c_str(), gwChannel, nullptr, true);   // tersimpan di NVS (persistent)
    wifiConnecting = true; wifiAttemptStart = millis(); wifiAttemptNo = 0; wifiBackoffIdx = 0;
    Serial.printf("[WIFI] kredensial baru disimpan ke NVS (ssid=%s, pass %u char), mencoba connect\n", savedSsid.c_str(), (unsigned)pass.length());
  }
}
void serialService() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (buf.length()) handleSerialCmd(buf); buf = ""; }
    else if (buf.length() < 120) buf += ch;
  }
}

// ============================================================
//  Tombol (non-blocking)
// ============================================================
bool soundingNow() { return (thrMask && !muteThr) || (faultMask && !muteFault); }

void chirp(uint8_t n) { chirpStart = millis(); chirpCount = n; }

// Tekan pendek = mute (bila bunyi) / ganti halaman LCD.
// Tanpa alarm: tahan 3 s = buka/tutup portal.
// Ada alarm: lepas setelah 3..8 s = ACK paksa; tahan 8 s = buka/tutup portal (latch tidak diubah).
void handleButton() {
  static bool     stable = HIGH, lastRaw = HIGH;
  static uint32_t lastChange = 0, downTime = 0;
  static bool     done = false, consumed = false, ackArmed = false;

  bool raw = digitalRead(PIN_BUTTON);
  if (btnIgnore) { if (raw == HIGH) btnIgnore = false; return; }
  if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }

  if ((millis() - lastChange) > 30 && raw != stable) {
    stable = raw;
    if (stable == LOW) {
      downTime = millis(); done = false; consumed = false; ackArmed = false;
      if (soundingNow()) {                  // buzzer bunyi -> MUTE yang sedang bunyi
        if (thrMask && !muteThr)     { muteThr = true;   muteThrAt = millis(); }
        if (faultMask && !muteFault) { muteFault = true; muteFaultAt = millis(); }
        consumed = true;
        Serial.println("[ALARM] buzzer di-mute.");
      }
    } else {
      uint32_t dur = millis() - downTime;
      if (!done && ackArmed) ackLatched();
      else if (!done && !consumed && dur < SHORTPRESS_MAX) {
        uint8_t pages = wm.getConfigPortalActive() ? 4 : 3;
        lcdPage = (lcdPage + 1) % pages;
        lastLcdRefresh = 0;
      }
    }
  }

  if (stable != LOW || done) return;
  uint32_t held = millis() - downTime;
  bool alarm = thrMask || faultMask;
  if (held >= PORTAL_HOLD_MS || (held >= LONGPRESS_MS && !alarm && !consumed)) {
    done = true; chirp(2);
    if (wm.getConfigPortalActive()) portalStop(); else portalStart();
  } else if (held >= LONGPRESS_MS && alarm && !consumed && !ackArmed) {
    ackArmed = true; chirp(1);             // lepas sekarang = ACK paksa
  }
}

// ============================================================
//  LCD
// ============================================================
void lcdLine(uint8_t row, const String &s) {
  String p = s;
  while (p.length() < 20) p += ' ';
  if (p.length() > 20) p = p.substring(0, 20);
  lcd.setCursor(0, row);
  lcd.print(p);
}

void drawPageData() {
  bool portal = wm.getConfigPortalActive();
  char ind[4] = {
    portal ? 'P' : ((WiFi.status() == WL_CONNECTED) ? 'W' : ' '),
    Blynk.connected() ? 'B' : ' ',
    thrMask ? '!' : ' ',
    faultMask ? 'F' : ' '
  };
  for (int i = 0; i < NUM_NODES; i++) {
    char buf[24];
    bool latched = thrMask & (1 << i);
    if (nodeOnline(i) && !isnan(nodes[i].temperature)) {
      snprintf(buf, sizeof(buf), "N%d %5.1fC %5.1f%%%s", i + 1, nodes[i].temperature, nodes[i].humidity, latched ? "!" : "");
    } else if (nodeOnline(i)) {
      snprintf(buf, sizeof(buf), "N%d SENSOR ERR%s", i + 1, latched ? " !" : "");
    } else if (nodes[i].last_seen_ms || (NODES_EXPECTED_MASK & (1 << i)) == 0) {
      snprintf(buf, sizeof(buf), "N%d OFFLINE%s", i + 1, latched ? " ALM!" : "");
    } else {
      snprintf(buf, sizeof(buf), "N%d --.-C  --.-%%", i + 1);
    }
    String line = buf;
    while (line.length() < 19) line += ' ';
    line = line.substring(0, 19);
    line += ind[i];
    lcdLine(i, line);
  }
}

void drawPageConn() {
  uint32_t up = (millis() - bootMillis) / 1000;
  char ut[16];
  snprintf(ut, sizeof(ut), "%02lu:%02lu:%02lu", (unsigned long)(up / 3600), (unsigned long)((up % 3600) / 60), (unsigned long)(up % 60));
  bool wup = WiFi.status() == WL_CONNECTED;
  lcdLine(0, "WiFi:" + (wup ? WiFi.SSID() : String(wifiHasCreds() ? "(retry)" : "(belum setup)")));
  lcdLine(1, "IP:" + (wup ? WiFi.localIP().toString() : String("-")) + " c" + String(gwChannel));
  lcdLine(2, "RSSI:" + String(wup ? WiFi.RSSI() : 0) + " Blynk:" + (Blynk.connected() ? "OK" : "OFF"));
  lcdLine(3, "Uptime:" + String(ut));
}

void drawPageThreshold() {
  char l1[24], l2[24], l3[40], a[12], b[12];
  snprintf(l1, sizeof(l1), "Suhu %.1f-%.1fC", th.tMin, th.tMax);
  snprintf(l2, sizeof(l2), "Hum  %.1f-%.1f%%", th.hMin, th.hMax);
  maskStr(thrMask, a, sizeof a); maskStr(faultMask, b, sizeof b);
  snprintf(l3, sizeof(l3), "ALM:%s FLT:%s%s", a, b, ((thrMask && muteThr) || (faultMask && muteFault)) ? " M" : "");
  lcdLine(0, "Threshold global");
  lcdLine(1, l1);
  lcdLine(2, l2);
  lcdLine(3, l3);
}

void drawPageSetup() {
  lcdLine(0, "  MODE SETUP WIFI");
  lcdLine(1, String("SSID:") + AP_NAME);
  lcdLine(2, String("Pass:") + AP_PASS);
  lcdLine(3, "192.168.4.1 tahan=exit");
}

void refreshLcd() {
  if (millis() - lastLcdRefresh < LCD_REFRESH_MS) return;
  lastLcdRefresh = millis();
  if (pairUntil) {
    int32_t left = (int32_t)(pairUntil - millis());
    if (left > 0) {
      lcdLine(0, "PAIRING"); lcdLine(1, pairMsg);
      lcdLine(2, String("sisa ") + String(left / 1000) + " s"); lcdLine(3, "nyalakan node");
      return;
    }
    pairUntil = 0;
    Serial.println("[PAIR] mode pairing selesai");
  }
  if (lcdPage == 3 && !wm.getConfigPortalActive()) lcdPage = 0;
  switch (lcdPage) {
    case 0: drawPageData();      break;
    case 1: drawPageConn();      break;
    case 2: drawPageThreshold(); break;
    case 3: drawPageSetup();     break;
  }
}

// ============================================================
//  Blynk: task sendiri (connect()/run() bisa memblokir saat internet putus)
// ============================================================
void uploadBlynk() {
  const int vTemp[NUM_NODES] = {0, 2, 4, 6};
  const int vHum[NUM_NODES]  = {1, 3, 5, 7};
  for (int i = 0; i < NUM_NODES; i++) {
    if (nodeOnline(i) && !isnan(nodes[i].temperature)) {
      Blynk.virtualWrite(vTemp[i], nodes[i].temperature);
      Blynk.virtualWrite(vHum[i],  nodes[i].humidity);
    }
  }
  Blynk.virtualWrite(8, thrMask ? 1 : 0);       // V8 = alarm threshold (latched)
  Blynk.virtualWrite(9, onlineCount());         // V9 = jumlah node online
#if BLYNK_HAS_V10
  Blynk.virtualWrite(10, (int)faultMask);       // V10 = bitmask fault/offline (opsional, buat datastream dulu)
#endif
}

static void blynkTask(void *) {
  uint32_t nextTry = 0, backoff = 5000, lastUp = 0;
  bool tokenLogged = false;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      if (Blynk.connected()) {
        Blynk.run();
        backoff = 5000;
        if (millis() - lastUp >= BLYNK_UPLOAD_MS || lastUp == 0) { lastUp = millis(); uploadBlynk(); }
      } else if (millis() >= nextTry) {
        Serial.printf("[BLYNK] connect (timeout 8 s, task terpisah)...\n");
        bool ok = Blynk.connect(8000);
        if (ok) { Serial.println("[BLYNK] connected"); backoff = 5000; lastUp = 0; }
        else {
          if (Blynk.isTokenInvalid() && !tokenLogged) { tokenLogged = true; Serial.println("[BLYNK] AUTH TOKEN TIDAK VALID (isi BLYNK_AUTH_TOKEN)"); }
          nextTry = millis() + backoff;
          Serial.printf("[BLYNK] gagal, coba lagi %lu s\n", (unsigned long)(backoff / 1000));
          backoff = (backoff * 2 > 300000UL) ? 300000UL : backoff * 2;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  bootMillis = millis();
  delay(300);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  lcdLine(0, "Gateway booting...");

  loadThresholds();
  loadNetPrefs();
  loadNets();
  loadPairs();
  buildParams();

  WiFi.mode(WIFI_STA);
  WiFi.persistent(true);
  WiFi.setAutoReconnect(false);          // reconnect dikendalikan wifiService() (tanpa scan multi-channel liar)
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(gwChannel, WIFI_SECOND_CHAN_NONE);
  loadSavedCreds();

  wm.keepStaDuringPortal();
  wm.setAPCallback(apCallback);
  wm.setSaveParamsCallback(saveParamCallback);
  wm.setConfigPortalBlocking(false);
  wm.setBreakAfterConfig(true);
  wm.setConnectTimeout(15);
  wm.setSaveConnectTimeout(15);
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
  wm.setAPClientCheck(true);

  uint8_t mac[6]; esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.println("\n=========== GATEWAY BOOT (tahap 2) ===========");
  Serial.printf("core=%d.%d.%d  reset_reason=%d  payload=%u byte\n", ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH, (int)esp_reset_reason(), (unsigned)sizeof(sensor_packet_t));
  Serial.printf("STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  for (int i = 0; i < NUM_NODES; i++)
    Serial.printf("NODE_MAC[%d] = %02X:%02X:%02X:%02X:%02X:%02X\n", i + 1, NODE_MAC[i][0], NODE_MAC[i][1], NODE_MAC[i][2], NODE_MAC[i][3], NODE_MAC[i][4], NODE_MAC[i][5]);
  Serial.printf("Threshold aktif: T[%.1f..%.1f] H[%.1f..%.1f]\n", th.tMin, th.tMax, th.hMin, th.hMax);
  Serial.printf("WiFi tersimpan: %s | channel NVS=%u | BSSID NVS=%s\n",
                wifiHasCreds() ? savedSsid.c_str() : "(tidak ada -> portal)", gwChannel, hasBssid ? "ada" : "tidak");
  Serial.println("==============================================");

  initEspNow();       // ESP-NOW hidup SEBELUM WiFi connect: monitoring tidak menunggu router

  Blynk.config(BLYNK_AUTH_TOKEN);
  xTaskCreatePinnedToCore(buzzerTask, "buzz", 2048, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(blynkTask, "blynk", 8192, nullptr, 1, nullptr, 1);

  lcd.clear();
  lastLcdRefresh = 0;
  nextWifiTry = millis();

  // Tombol ditahan saat menyalakan/reset = mode pairing.
  uint32_t h0 = millis();
  while (digitalRead(PIN_BUTTON) == LOW && millis() - h0 < 1000) delay(10);
  if (millis() - h0 >= 1000) { btnIgnore = true; pairingStart(); }
}

void loop() {
  serialService();
  wifiService();
  handleButton();
  evaluateAlarm();
  refreshLcd();
  ensureEspNow();
  diagLoop();
}
