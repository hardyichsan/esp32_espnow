/*
 * ============================================================
 *  SKETCH 3 dari 3  -  GATEWAY FIRMWARE
 *  ESP32 DevKit | collect ESP-NOW -> LCD/Buzzer -> Blynk (WiFi)
 * ------------------------------------------------------------
 *  WIRING (ESP32 DevKit):
 *    LCD I2C 20x4 (via level shifter, LCD 5V):
 *       SDA -> GPIO21 , SCL -> GPIO22 , VCC -> 5V , GND -> GND
 *    Push button : GPIO27 -> tombol -> GND  (INPUT_PULLUP)
 *    Buzzer aktif: (+) -> GPIO26 , (-) -> GND (direct, active HIGH)
 *    Semua GND harus common.
 *  Power: USB 5V, always-on.
 *
 *  LIBRARY (Library Manager):
 *    - "WiFiManager" by tzapu
 *    - "LiquidCrystal I2C" by Frank de Brabander (atau marcoschwartz)
 *    - "Blynk" by Volodymyr Shymanskyy  (Blynk IoT)
 *
 *  KONFIGURASI WAJIB:
 *    1. Isi 4x STA MAC node (dari mac_finder) di NODE_MAC[].
 *    2. Isi BLYNK_TEMPLATE_ID / NAME / AUTH_TOKEN dari Blynk console.
 *    3. Cek alamat I2C LCD (0x27 atau 0x3F).
 *
 *  PERILAKU:
 *    - Node push tiap ~10s; gateway cache nilai terbaru.
 *    - Upload ke Blynk tiap 60s.
 *    - Alarm global (OR): buzzer beep-beep jika ADA node ONLINE
 *      dengan suhu ATAU humidity di luar rentang. Node offline
 *      TIDAK memicu buzzer (hanya tampil "--.-" di LCD).
 *    - Tombol: tekan singkat = ganti halaman LCD;
 *              tekan saat alarm = MUTE (buzzer diam, indikator tetap);
 *              tahan >=3s saat normal = buka config portal (AP).
 *    - WiFi putus: ESP-NOW & LCD tetap jalan, hanya Blynk OFF.
 * ============================================================
 */

// --- Blynk IoT: define HARUS sebelum include Blynk ---
#define BLYNK_TEMPLATE_ID   "TMPL_ISI_DISINI"
#define BLYNK_TEMPLATE_NAME "Gateway Monitor"
#define BLYNK_AUTH_TOKEN    "TOKEN_ISI_DISINI"
// #define BLYNK_PRINT Serial

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <BlynkSimpleEsp32.h>

// -------------------- KONFIGURASI --------------------
#define NUM_NODES        4
uint8_t NODE_MAC[NUM_NODES][6] = {          // ISI dari mac_finder (urut node 1..4)
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x01},     // Node 1
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x02},     // Node 2
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x03},     // Node 3
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x04},     // Node 4
};

#define LCD_ADDR         0x27               // atau 0x3F
#define PIN_SDA          21
#define PIN_SCL          22
#define PIN_BUTTON       27
#define PIN_BUZZER       26

#define AP_NAME          "Gateway-Setup"
#define AP_PASS          "12345678"         // min 8 char, GANTI

#define BLYNK_UPLOAD_MS  60000UL            // upload tiap 60 detik
#define NODE_TIMEOUT_MS  45000UL            // node offline jika diam > 45 detik
#define LCD_REFRESH_MS   500UL
#define LONGPRESS_MS     3000UL
#define SHORTPRESS_MAX   1000UL

#define HYST_T           2.0f               // hysteresis suhu (C)
#define HYST_H           3.0f               // hysteresis humidity (%)
// -----------------------------------------------------

// Struktur payload HARUS identik dengan node.ino
typedef struct __attribute__((packed)) {
  uint8_t  node_id;
  float    temperature;
  float    humidity;
  uint16_t seq;
  uint8_t  status;
} sensor_packet_t;

typedef struct {
  float    temperature;
  float    humidity;
  uint16_t last_seq;
  uint32_t last_seen_ms;
} node_state_t;

struct Thresholds { float tMin, tMax, hMin, hMax; };

node_state_t nodes[NUM_NODES];
Thresholds   th = {15.0f, 40.0f, 30.0f, 80.0f};
Preferences  prefs;
LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);
WiFiManager  wm;

bool  alarmActive = false;
bool  muted       = false;
uint8_t lcdPage   = 0;               // 0=data, 1=konektivitas, 2=threshold
uint32_t lastBlynkUpload = 0;
uint32_t lastLcdRefresh  = 0;
uint32_t lastWifiTry     = 0;
uint32_t bootMillis      = 0;
bool  paramsToSave = false;

// WiFiManager custom params (dibuat dinamis di setup agar isi = nilai NVS)
char tminBuf[8], tmaxBuf[8], hminBuf[8], hmaxBuf[8];
WiFiManagerParameter *p_tmin, *p_tmax, *p_hmin, *p_hmax;

// ---------------- NVS threshold ----------------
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
  Serial.printf("Threshold tersimpan: T[%.1f..%.1f] H[%.1f..%.1f]\n",
                th.tMin, th.tMax, th.hMin, th.hMax);
}

// --------------- ESP-NOW receive ---------------
void handleRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != (int)sizeof(sensor_packet_t)) return;
  sensor_packet_t pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.node_id < 1 || pkt.node_id > NUM_NODES) return;

  int idx = pkt.node_id - 1;
  // status bit0=0 -> sensor fault; simpan NAN agar tampil "--.-"
  nodes[idx].temperature = (pkt.status & 0x01) ? pkt.temperature : NAN;
  nodes[idx].humidity    = (pkt.status & 0x01) ? pkt.humidity    : NAN;
  nodes[idx].last_seq    = pkt.seq;
  nodes[idx].last_seen_ms = millis();
}

// Adapter signature recv-callback (beda antara core 2.x dan 3.x)
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handleRecv(info->src_addr, data, len);
}
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  handleRecv(mac, data, len);
}
#endif

bool nodeOnline(int i) {
  return nodes[i].last_seen_ms != 0 &&
         (millis() - nodes[i].last_seen_ms) < NODE_TIMEOUT_MS;
}
int onlineCount() {
  int c = 0;
  for (int i = 0; i < NUM_NODES; i++) if (nodeOnline(i)) c++;
  return c;
}

// ---------------- Alarm & buzzer ----------------
void evaluateAlarm() {
  bool anyOut = false;
  bool allWellInside = true;

  for (int i = 0; i < NUM_NODES; i++) {
    if (!nodeOnline(i)) continue;
    float t = nodes[i].temperature, h = nodes[i].humidity;
    if (isnan(t) || isnan(h)) continue;

    if (t < th.tMin || t > th.tMax || h < th.hMin || h > th.hMax) anyOut = true;

    bool inside = (t >= th.tMin + HYST_T && t <= th.tMax - HYST_T &&
                   h >= th.hMin + HYST_H && h <= th.hMax - HYST_H);
    if (!inside) allWellInside = false;
  }

  if (anyOut) {
    if (!alarmActive) { alarmActive = true; muted = false; }   // alarm baru -> re-arm buzzer
  } else if (allWellInside) {
    if (alarmActive) { alarmActive = false; muted = false; }   // kondisi aman -> reset
  }
}

void updateBuzzer() {
  if (alarmActive && !muted) {
    uint32_t phase = millis() % 300;             // beep-beep: 150ms ON, 150ms OFF
    digitalWrite(PIN_BUZZER, phase < 150 ? HIGH : LOW);
  } else {
    digitalWrite(PIN_BUZZER, LOW);
  }
}

// ---------------- Tombol (non-blocking) ----------------
void enterConfigPortal();
void handleButton() {
  static bool     stable = HIGH;
  static bool     lastRaw = HIGH;
  static uint32_t lastChange = 0;
  static uint32_t downTime = 0;
  static bool     longFired = false;
  static bool     consumed  = false;   // true jika press dipakai utk mute

  bool raw = digitalRead(PIN_BUTTON);
  if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }

  if ((millis() - lastChange) > 30 && raw != stable) {
    stable = raw;
    if (stable == LOW) {                 // baru ditekan
      downTime  = millis();
      longFired = false;
      consumed  = false;
      if (alarmActive && !muted) {        // saat alarm -> MUTE, disable fungsi lain
        muted = true;
        consumed = true;
        Serial.println("Buzzer di-mute.");
      }
    } else {                             // baru dilepas
      uint32_t dur = millis() - downTime;
      if (!longFired && !consumed && dur < SHORTPRESS_MAX) {
        lcdPage = (lcdPage + 1) % 3;     // short press -> ganti halaman
        lastLcdRefresh = 0;              // paksa refresh
      }
    }
  }

  // long-press hanya aktif saat normal (bukan alarm/mute press)
  if (stable == LOW && !longFired && !consumed) {
    if ((millis() - downTime) >= LONGPRESS_MS) {
      longFired = true;
      enterConfigPortal();
    }
  }
}

// ---------------- LCD ----------------
void lcdLine(uint8_t row, const String &s) {
  String p = s;
  while (p.length() < 20) p += ' ';
  if (p.length() > 20) p = p.substring(0, 20);
  lcd.setCursor(0, row);
  lcd.print(p);
}

void drawPageData() {
  const char ind[3] = {
    (WiFi.status() == WL_CONNECTED) ? 'W' : ' ',
    Blynk.connected()              ? 'B' : ' ',
    alarmActive                    ? '!' : ' '
  };
  for (int i = 0; i < NUM_NODES; i++) {
    char buf[24];
    if (nodeOnline(i) && !isnan(nodes[i].temperature)) {
      snprintf(buf, sizeof(buf), "N%d %5.1fC %5.1f%%",
               i + 1, nodes[i].temperature, nodes[i].humidity);
    } else {
      snprintf(buf, sizeof(buf), "N%d  --.-C  --.-%%", i + 1);
    }
    String line = buf;
    while (line.length() < 19) line += ' ';
    if (i < 3) line += ind[i];            // W / B / ! di kolom kanan baris 0-2
    lcdLine(i, line);
  }
}

void drawPageConn() {
  uint32_t up = (millis() - bootMillis) / 1000;
  char ut[16];
  snprintf(ut, sizeof(ut), "%02lu:%02lu:%02lu",
           up / 3600, (up % 3600) / 60, up % 60);

  lcdLine(0, "WiFi:" + (WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("(disconnect)")));
  lcdLine(1, "IP:" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-")));
  lcdLine(2, "RSSI:" + String(WiFi.RSSI()) + " Blynk:" + (Blynk.connected() ? "OK" : "OFF"));
  lcdLine(3, "Uptime:" + String(ut));
}

void drawPageThreshold() {
  char l1[24], l2[24];
  snprintf(l1, sizeof(l1), "Suhu: %.1f-%.1f C", th.tMin, th.tMax);
  snprintf(l2, sizeof(l2), "Hum : %.1f-%.1f %%", th.hMin, th.hMax);
  lcdLine(0, "Threshold global");
  lcdLine(1, l1);
  lcdLine(2, l2);
  lcdLine(3, String("Alarm: ") + (alarmActive ? (muted ? "ON (mute)" : "ON") : "normal"));
}

void refreshLcd() {
  if (millis() - lastLcdRefresh < LCD_REFRESH_MS) return;
  lastLcdRefresh = millis();
  switch (lcdPage) {
    case 0: drawPageData();      break;
    case 1: drawPageConn();      break;
    case 2: drawPageThreshold(); break;
  }
}

// ---------------- WiFiManager ----------------
void showApGuide() {                        // dipanggil saat masuk AP mode
  lcd.clear();
  lcdLine(0, "  MODE SETUP WIFI");
  lcdLine(1, String("SSID:") + AP_NAME);
  lcdLine(2, String("Pass:") + AP_PASS);
  lcdLine(3, "IP: 192.168.4.1");
}
void apCallback(WiFiManager *w)  { showApGuide(); }
void saveParamCallback()         { paramsToSave = true; }

void applyParamsFromPortal() {
  th.tMin = atof(p_tmin->getValue());
  th.tMax = atof(p_tmax->getValue());
  th.hMin = atof(p_hmin->getValue());
  th.hMax = atof(p_hmax->getValue());
  if (th.tMin < th.tMax && th.hMin < th.hMax) {   // validasi ringan
    saveThresholds();
  } else {
    Serial.println("Threshold tidak valid (min>=max), diabaikan.");
    loadThresholds();
  }
}

void buildParams() {
  dtostrf(th.tMin, 0, 1, tminBuf);
  dtostrf(th.tMax, 0, 1, tmaxBuf);
  dtostrf(th.hMin, 0, 1, hminBuf);
  dtostrf(th.hMax, 0, 1, hmaxBuf);
  p_tmin = new WiFiManagerParameter("tmin", "Suhu Min (C)", tminBuf, 8);
  p_tmax = new WiFiManagerParameter("tmax", "Suhu Max (C)", tmaxBuf, 8);
  p_hmin = new WiFiManagerParameter("hmin", "Hum Min (%)",  hminBuf, 8);
  p_hmax = new WiFiManagerParameter("hmax", "Hum Max (%)",  hmaxBuf, 8);
  wm.addParameter(p_tmin);
  wm.addParameter(p_tmax);
  wm.addParameter(p_hmin);
  wm.addParameter(p_hmax);
}

void initEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init GAGAL, restart...");
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);
  Serial.printf("ESP-NOW siap di channel %d.\n", WiFi.channel());
}

// On-demand portal (long-press). Ini blocking sampai save/timeout.
// Monitoring pause selama portal aktif (sesuai keputusan "set sesekali via AP").
void enterConfigPortal() {
  Serial.println("Masuk config portal (AP)...");
  digitalWrite(PIN_BUZZER, LOW);
  wm.setConfigPortalTimeout(180);
  // Catatan: startConfigPortal mempertahankan kredensial lama (tidak wipe).
  // Untuk hard reset WiFi, uncomment baris berikut:
  // wm.resetSettings();
  paramsToSave = false;
  wm.startConfigPortal(AP_NAME, AP_PASS);
  if (paramsToSave) applyParamsFromPortal();
  lcd.clear();
  lastLcdRefresh = 0;
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  bootMillis = millis();

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  lcdLine(0, "Gateway booting...");

  loadThresholds();
  buildParams();

  wm.setAPCallback(apCallback);
  wm.setSaveParamsCallback(saveParamCallback);
  wm.setConfigPortalTimeout(180);

  // autoConnect: connect pakai creds tersimpan, atau buka portal jika kosong.
  lcdLine(1, "Menghubungkan WiFi");
  bool ok = wm.autoConnect(AP_NAME, AP_PASS);
  if (paramsToSave) applyParamsFromPortal();

  if (ok) {
    Serial.printf("WiFi OK. IP=%s CH=%d\n",
                  WiFi.localIP().toString().c_str(), WiFi.channel());
  } else {
    Serial.println("WiFi gagal/timeout, lanjut offline (ESP-NOW tetap jalan).");
  }

  // FIX intermittent: matikan WiFi modem sleep SEBELUM init ESP-NOW.
  // Default STA mode mengaktifkan WIFI_PS_MIN_MODEM; radio tidur berkala
  // di antara beacon dan paket ESP-NOW yang masuk HILANG tanpa error
  // di kedua sisi. Ini penyebab utama node "kadang" tidak terbaca.
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);

  // ESP-NOW di-init SETELAH WiFi connect -> channel gateway = channel router.
  WiFi.mode(WIFI_STA);
  initEspNow();
  Serial.printf("Gateway channel: %d (WIFI_CHANNEL node harus sama)\n",
                WiFi.channel());

  Blynk.config(BLYNK_AUTH_TOKEN);
  if (WiFi.status() == WL_CONNECTED) Blynk.connect(3000);

  lcd.clear();
  lastLcdRefresh = 0;
}

void uploadBlynk() {
  if (!Blynk.connected()) return;
  const int vTemp[NUM_NODES] = {0, 2, 4, 6};   // V0,V2,V4,V6
  const int vHum[NUM_NODES]  = {1, 3, 5, 7};   // V1,V3,V5,V7
  for (int i = 0; i < NUM_NODES; i++) {
    if (nodeOnline(i) && !isnan(nodes[i].temperature)) {
      Blynk.virtualWrite(vTemp[i], nodes[i].temperature);
      Blynk.virtualWrite(vHum[i],  nodes[i].humidity);
    }
  }
  Blynk.virtualWrite(8, alarmActive ? 1 : 0);  // V8 = status alarm
  Blynk.virtualWrite(9, onlineCount());        // V9 = jumlah node online
}

void loop() {
  // Blynk hanya di-service saat WiFi up (hindari blocking saat WiFi putus)
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
  } else if (millis() - lastWifiTry > 5000) {
    lastWifiTry = millis();
    WiFi.reconnect();                     // non-blocking
  }

  handleButton();
  evaluateAlarm();
  updateBuzzer();
  refreshLcd();

  if (millis() - lastBlynkUpload >= BLYNK_UPLOAD_MS) {
    lastBlynkUpload = millis();
    uploadBlynk();
  }
}
