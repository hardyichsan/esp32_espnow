# ESP-NOW Multi-Node Temperature & Humidity Monitor

> **Firmware terbaru ada di `src/` (PlatformIO), bukan di sketch `.ino`.** File `.ino` dan penjelasan di bawah adalah versi awal.
> Build: `pio run`; upload node: `pio run -e node1 -t upload` (node1..node4); gateway: `pio run -e gateway -t upload`.
> Blynk: salin `include/blynk_secrets.example.h` menjadi `include/blynk_secrets.h` dan isi (tidak ikut git).
> WiFi gateway: lewat portal, atau serial 115200 `wifi SSID|PASSWORD`, `wifi list`, `wifi forget SSID`, `wifi clear` (menyimpan 5 jaringan terakhir).
> Pairing: tahan tombol gateway saat menyalakan (atau serial `pair`), lalu nyalakan node; MAC gateway dan nomor node diatur otomatis. Lepas pasangan: tahan BOOT node 5 s, atau serial `unpair` / `id <1..4>`.
> Tombol gateway: tahan 3 s = portal; saat ada alarm, lepas setelah 3..8 s = ACK paksa, tahan 8 s = portal. Kalibrasi node lewat serial: `cal t <C>`, `cal h <%>`, `duty on|off`, `show`.


Dokumen handoff lengkap untuk sesi/chat baru atau orchestrator. Tujuannya: siapa pun
(atau AI) yang membaca ini punya konteks penuh tanpa perlu mengulang diskusi desain
dari awal.

Status: **firmware lengkap, sudah di-flash, ada 1 isu lapangan yang perbaikannya sudah
masuk kode tapi BELUM diverifikasi** (lihat Bagian 8).

---

## 1. Ringkasan Proyek

Sistem monitoring suhu & kelembaban multi-titik. Empat node sensor tersebar membaca
AHT10, mengirim data via ESP-NOW ke satu gateway. Gateway menampilkan semua node di
LCD 20x4, membunyikan buzzer lokal bila ada node melewati batas, dan meneruskan data
ke Blynk IoT via WiFi.

Konfigurasi WiFi dan threshold dilakukan runtime lewat web portal (WiFiManager),
tanpa re-flash. Interaksi fisik hanya satu push button.

Platform development: **Arduino IDE**.

Arsitektur komunikasi dua lapis:
- Node to gateway: **ESP-NOW** (tanpa router, latency rendah)
- Gateway to cloud: **WiFi to Blynk IoT**

---

## 2. Hardware

### Komponen

| Peran | Qty | Spesifikasi |
|---|---|---|
| Node | 4 | ESP32-C3 Super Mini |
| Sensor node | 4 | AHT10 (suhu + kelembaban, I2C, addr 0x38) |
| Gateway | 1 | ESP32 DevKit (WROOM-32) |
| Display | 1 | LCD I2C 20x4 monochrome (PCF8574 backpack, 0x27 atau 0x3F) |
| Input | 1 | Push button (single, multi-fungsi) |
| Alarm | 1 | Buzzer aktif 2-pin, active HIGH |
| Level shifter | 1 | I2C bidirectional (BSS138) untuk LCD 5V |
| Daya | 5 | USB 5V, always-on (tanpa deep sleep) |

### Pinout Node (ESP32-C3 Super Mini)

| Fungsi | GPIO | Ke komponen |
|---|---|---|
| I2C SDA | GPIO5 | AHT10 SDA |
| I2C SCL | GPIO6 | AHT10 SCL |
| Power sensor | 3V3 | AHT10 VCC |
| Ground | GND | AHT10 GND |
| LED status | GPIO8 | onboard, active LOW, blink saat TX |

`Wire.begin(5, 6)` wajib dipanggil eksplisit. Dihindari: GPIO2/8/9 (strapping,
GPIO8 boleh sebagai LED setelah boot), GPIO18/19 (USB native).

### Pinout Gateway (ESP32 DevKit)

| Fungsi | GPIO | Ke komponen |
|---|---|---|
| I2C SDA | GPIO21 | LCD SDA (via level shifter) |
| I2C SCL | GPIO22 | LCD SCL (via level shifter) |
| Push button | GPIO27 | tombol to GND, INPUT_PULLUP |
| Buzzer | GPIO26 | buzzer (+) langsung, (-) to GND |
| Power LCD | 5V | LCD VCC |
| Ground | GND | common semua komponen |

Dihindari: GPIO6-11 (terhubung flash, fatal), GPIO34-39 (input-only, tanpa internal
pull-up), GPIO0/2/12/15 (strapping).

### Catatan hardware penting

- **LCD 5V + level shifter wajib.** Backpack PCF8574 punya pull-up internal yang
  menarik SDA/SCL ke VCC-nya. Kalau LCD di-power 5V tanpa level shifter, jalur I2C
  tertarik ke 5V dan masuk ke GPIO ESP32 yang **tidak 5V-tolerant**. Sering
  "kelihatan jalan" jangka pendek, merusak pin jangka panjang. Alternatif tanpa
  shifter: power LCD di 3.3V (backlight bisa redup) atau desolder pull-up backpack.
- **Buzzer 2-pin direct ke GPIO.** Keputusan eksplisit; tanpa transistor. Buzzer
  aktif magnetik menarik 20-30 mA sementara GPIO ESP32 aman di ~20 mA (max 40 mA).
  Jalan, tapi di luar margin ideal. Opsional: dioda flyback 1N4148 paralel terbalik
  di buzzer untuk melindungi GPIO dari inductive kickback.
- **Semua GND harus common** antara gateway, LCD, button, dan buzzer.
- **ESP32 tidak 5V-tolerant.** AHT10 di-power 3.3V, bukan 5V.
- **Router harus fixed channel.** Auto-channel akan merusak arsitektur ini (lihat
  Bagian 6).

---

## 3. Firmware

### Struktur file

```
esp-now-monitor/
├── mac_finder.ino    # Sketch 1: cari STA MAC tiap board
├── node.ino          # Sketch 2: firmware node (flash 4x)
├── gateway.ino       # Sketch 3: firmware gateway (flash 1x)
└── README.md
```

Ketiga sketch berdiri sendiri (bukan satu project multi-file). Di Arduino IDE,
tiap .ino perlu berada di folder dengan nama sama.

### Library

| Sketch | Library (Library Manager) |
|---|---|
| mac_finder.ino | (tidak ada, built-in) |
| node.ino | Adafruit AHTX0 (+ Adafruit BusIO, Adafruit Unified Sensor) |
| gateway.ino | WiFiManager (tzapu), LiquidCrystal I2C, Blynk |

### Urutan flashing (WAJIB berurutan)

1. Flash `mac_finder.ino` ke **semua 5 board**. Buka Serial Monitor 115200, catat
   STA MAC tiap board (output sudah disediakan dalam format C-array siap paste).
   Beri label fisik tiap board: Node1..Node4, GW.
2. Di `node.ino`: isi `GATEWAY_MAC`, set `WIFI_CHANNEL` = channel router.
   Flash 4x dengan `NODE_ID` 1, 2, 3, 4 berbeda tiap unit.
3. Di `gateway.ino`: isi 4x `NODE_MAC`, isi kredensial Blynk, cek `LCD_ADDR`.
   Flash ke gateway.

### Arsitektur firmware

- **Model data: push + cache.** Node push tanpa diminta tiap ~10 detik (+ jitter
  0-2 detik anti-sinkron). Gateway menyimpan tabel cache per node dan membaca cache
  saat waktunya upload. **Bukan** model poll/request-response — keputusan sadar,
  lebih tahan banting dan deteksi offline jadi gratis.
- **Non-blocking loop.** Scheduler berbasis `millis()`, tanpa `delay()` di path
  normal. Aturan wajib saat refactor: jangan masukkan `delay()` ke `loop()` gateway,
  karena memutus `Blynk.run()` dan handling tombol.
- **Deteksi node offline:** `millis() - last_seen_ms > 45000` (3x interval push).
  Tanpa ini, node yang mati diam-diam akan menampilkan **nilai terakhir selamanya**
  — data basi menyamar sebagai data live.
- **Persistence (NVS/Preferences):** threshold disimpan di namespace `cfg`.
  Kredensial WiFi disimpan otomatis oleh ESP32/WiFiManager.
- **Payload ESP-NOW** (12 byte, packed, HARUS identik di node & gateway):

```c
typedef struct __attribute__((packed)) {
  uint8_t  node_id;      // 1..4
  float    temperature;  // deg C, NAN jika sensor fault
  float    humidity;     // %RH, NAN jika sensor fault
  uint16_t seq;          // counter, deteksi paket hilang
  uint8_t  status;       // bit0 = sensor OK
} sensor_packet_t;
```

### Logika alarm

- **Global threshold, OR logic.** Buzzer bunyi jika **ada** node ONLINE dengan suhu
  **atau** humidity di luar rentang. Threshold berlaku sama untuk semua node.
- **Node offline TIDAK memicu buzzer** — hanya tampil `--.-` di LCD. Keputusan
  eksplisit agar tidak berisik saat node reboot atau RF lemah.
- **Hysteresis** 2 deg C / 3 %RH. Alarm set saat melewati batas, clear hanya saat
  semua node online kembali aman di dalam band hysteresis. Tanpa ini buzzer
  chattering di sekitar nilai batas.
- **Mute latching.** Tekan tombol saat alarm = buzzer diam, indikator `!` tetap di
  LCD. Re-arm otomatis saat kondisi kembali normal, jadi excursion berikutnya
  tetap bunyi.
- Buzzer pattern: beep-beep 150 ms ON / 150 ms OFF, non-blocking via `millis() % 300`.

### Logika push button (presedensi penting)

| Kondisi | Aksi | Hasil |
|---|---|---|
| Alarm aktif | Tekan (durasi apapun) | MUTE. Long-press **di-disable** saat ini |
| Normal | Tekan singkat (<1s) | Cycle halaman LCD (0 to 1 to 2) |
| Normal | Tahan >=3s | Buka config portal (AP mode) |

Kunci desainnya: gesture long-press hanya hidup saat sistem normal. Selama buzzer
bunyi tombol **hanya** berfungsi mute — menghilangkan risiko user reset WiFi tak
sengaja saat panik mematikan alarm. Flag `consumed` di `handleButton()` yang
menjaga ini; jangan dihapus saat refactor.

### Layout LCD (3 halaman)

Halaman 0 (default) — data 4 node, indikator status di kolom 19:
```
N1  25.3C  60.1%   W      W = WiFi connected
N2  24.8C  58.0%   B      B = Blynk connected
N3  --.-C  --.-%   !      ! = alarm aktif
N4  26.1C  62.5%
```

Halaman 1 — konektivitas: SSID, IP, RSSI + status Blynk, uptime.

Halaman 2 — threshold aktif dan sumber alarm.

### Config portal (AP mode)

Dipicu saat boot tanpa kredensial tersimpan, atau long-press tombol. LCD otomatis
menampilkan panduan via `setAPCallback`:
```
  MODE SETUP WIFI
SSID:Gateway-Setup
Pass:12345678
IP: 192.168.4.1
```

Form portal memuat SSID + password **plus** 4 field threshold (suhu min/max, humidity
min/max) via `WiFiManagerParameter`. Nilai default field diisi otomatis dari NVS saat
ini via `dtostrf`, jadi user melihat batas yang sedang berlaku.

Custom param TIDAK auto-save oleh WiFiManager — harus di-persist manual ke NVS lewat
`saveParamsCallback` to `applyParamsFromPortal()`. Jangan hapus mekanisme ini.

Catatan: `startConfigPortal()` **mempertahankan** kredensial lama (tidak wipe). Untuk
hard reset WiFi, uncomment `wm.resetSettings()` di `enterConfigPortal()`.

---

## 4. Arduino IDE Setup (gotchas yang sudah ditemukan)

1. **Board URL ESP32:**
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`

2. **ESP32-C3: USB CDC On Boot WAJIB Enabled.** Ini gotcha besar yang sudah memakan
   waktu. C3 Super Mini tidak punya chip UART-bridge terpisah (CP2102/CH340) — port
   USB-nya native USB Serial/JTAG. Kalau `Tools > USB CDC On Boot` = Disabled,
   `Serial.print()` diarahkan ke UART0 hardware (GPIO21), bukan ke USB. Gejalanya:
   **upload sukses, board jalan, Serial Monitor kosong total**.
   Setelah mengubah ke Enabled, **wajib upload ulang** — reset saja tidak cukup,
   ini ditanam saat compile/boot, bukan runtime.

3. **Board settings:**

   | Board | Setting |
   |---|---|
   | ESP32-C3 Super Mini | Board: ESP32C3 Dev Module, USB CDC On Boot: **Enabled** |
   | ESP32 DevKit | Board: ESP32 Dev Module |

4. **Signature recv-callback ESP-NOW berbeda antara core 2.x dan 3.x.** Core 3.x
   pakai `esp_now_recv_info_t *info`, core 2.x pakai `const uint8_t *mac`. Sudah
   ditangani dengan guard `ESP_ARDUINO_VERSION` di `gateway.ino` — jangan dihapus,
   ini penyebab umum kode ESP-NOW gagal compile setelah update core.

5. **Serial Monitor 115200.** Saat C3 reset, port USB re-enumerate (putus-sambung);
   kalau output hilang, tutup-buka Serial Monitor dan cek apakah nomor COM berubah.

---

## 5. Blynk IoT

Pakai **Blynk IoT** (yang baru, dengan Template ID), bukan Blynk legacy.

`BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME`, `BLYNK_AUTH_TOKEN` harus di-define
**sebelum** `#include <BlynkSimpleEsp32.h>`.

### Datastream mapping

| Virtual Pin | Data | Tipe |
|---|---|---|
| V0 / V1 | Node 1 suhu / humidity | double |
| V2 / V3 | Node 2 suhu / humidity | double |
| V4 / V5 | Node 3 suhu / humidity | double |
| V6 / V7 | Node 4 suhu / humidity | double |
| V8 | Status alarm global (0/1) | integer |
| V9 | Jumlah node online | integer |

Node offline tidak di-upload (nilai lama tidak di-refresh); jumlah node online di V9
yang menandakan ada node hilang.

### Catatan implementasi Blynk

- Pakai `Blynk.config()` + `Blynk.connect()`, **bukan** `Blynk.begin()`.
  `Blynk.begin()` blocking dan ikut mengelola WiFi, bentrok dengan WiFiManager.
- `Blynk.run()` hanya dipanggil saat `WiFi.status() == WL_CONNECTED`. Tanpa guard
  ini, `Blynk.run()` bisa blocking beberapa detik saat WiFi putus dan membekukan
  ESP-NOW + LCD.
- Kalau LCD menampilkan `WiFi:OK` tapi `Blynk:OFF` terus, kemungkinan besar
  `BLYNK_TEMPLATE_ID` tidak cocok dengan console.

---

## 6. Keputusan Desain (dan alasannya)

Bagian ini penting agar perubahan berikutnya tidak melanggar asumsi yang sudah dibuat.

- **ESP-NOW dan WiFi berbagi satu radio, satu channel.** Ini batasan hardware, bukan
  preferensi. Begitu gateway connect ke router, channel-nya terkunci mengikuti router.
  Keempat node **wajib** transmit di channel yang sama. Strategi yang dipilih:
  **router di-fix ke satu channel + hardcode `WIFI_CHANNEL` di node**. Gateway
  meng-init ESP-NOW **setelah** WiFi connect sehingga channel-nya otomatis benar.
  Konsekuensi yang diterima: perangkat terikat ke satu router. Kalau router pakai
  auto-channel, node akan mati senyap saat router pindah channel.
- **MAC hardcode dua arah.** Gateway tahu 4 MAC node, node tahu MAC gateway. Dipilih
  karena jumlah node tetap dan deterministik. Alternatif (auto-discovery/pairing)
  ditolak karena menambah kompleksitas bootstrap.
- **Input WiFi via web portal, bukan karakter-per-karakter.** Desain awal sempat
  memakai rotary encoder untuk entry SSID/password; dibuang karena UX menyiksa di
  LCD 20x4. Rotary encoder dihapus total, diganti satu push button.
- **Threshold global, bukan per-node.** Diset sesekali via AP portal. Trade-off yang
  diterima: tiap ubah threshold device harus masuk AP mode (monitoring berhenti
  sementara). Alternatif yang dibahas tapi tidak dipilih: Blynk slider (live, tanpa
  downtime) — layak dipertimbangkan kalau ternyata threshold sering di-tuning.
- **Alarm dua lapis.** Buzzer lokal = garda depan (instan, tanpa jaringan).
  Notifikasi cloud = lapisan kedua. Jangan andalkan cloud sebagai satu-satunya alarm
  untuk kondisi safety-critical.
- **WiFi putus tidak boleh membekukan device.** Saat WiFi drop: ESP-NOW tetap
  collect, LCD tetap update, hanya Blynk yang OFF. Reconnect ditangani non-blocking
  (`WiFi.reconnect()` + cek periodik), **bukan** lewat portal blocking. Portal AP
  hanya dipicu boot-tanpa-creds atau long-press.

---

## 7. Troubleshooting

| Gejala | Penyebab paling mungkin | Tindakan |
|---|---|---|
| Serial Monitor kosong di C3 (upload sukses) | USB CDC On Boot = Disabled | Set Enabled, **upload ulang** (bukan sekadar reset) |
| Node "kadang" tidak terbaca gateway | WiFi modem sleep di gateway | Sudah di-fix: `WiFi.setSleep(false)` + `esp_wifi_set_ps(WIFI_PS_NONE)` |
| Node tidak pernah terbaca sama sekali | Channel mismatch atau MAC salah | Bandingkan `WiFi.channel()` gateway vs node — harus identik |
| Node mati setelah reboot tertentu | Auto-reconnect ke AP lama memindahkan channel | Sudah di-fix: `WiFi.disconnect(false,true)` + `setAutoReconnect(false)` |
| Semua node tiba-tiba mati lalu sembuh sendiri | Router auto-channel pindah | Fix channel router di admin panel |
| `WiFi:OK` tapi `Blynk:OFF` | Template ID tidak cocok | Verifikasi `BLYNK_TEMPLATE_ID` dari console |
| LCD blank/garis kotak | Alamat I2C salah | Coba 0x3F, atau jalankan I2C scanner |
| Buzzer tidak bunyi | Buzzer active-LOW | Balik logika di `updateBuzzer()` |

### Diagnostik ESP-NOW

`node.ino` sudah memasang send callback yang mencetak hasil tiap TX:

| Output Serial node | Artinya | Tindakan |
|---|---|---|
| `TX GAGAL` berulang | Paket tidak sampai layer MAC gateway | Cek channel kedua sisi, verifikasi `GATEWAY_MAC` |
| `TX OK` tapi LCD `--.-` | Paket sampai, gateway gagal memproses | Cek power save, cek struct payload identik |
| `TX OK` sebagian, `GAGAL` sebagian | Masalah RF atau power save | Cek jarak, pastikan fix power save sudah terpasang |

`ESP_NOW_SEND_SUCCESS` hanya berarti ACK di layer MAC diterima — **bukan** jaminan
aplikasi gateway memprosesnya. Tapi cukup untuk memisahkan masalah TX dari RX.

---

## 8. Open Items / Next Steps

- [ ] **PRIORITAS: verifikasi fix ESP-NOW intermiten.** Perbaikan power save dan
      anti auto-reconnect sudah masuk kode tapi **belum diuji lapangan**. Amati
      Serial satu node ~5 menit, catat rasio `TX OK` vs `TX GAGAL` dan angka channel
      di kedua sisi.
- [ ] Pastikan router sudah di-set fixed channel (bukan Auto).
- [ ] Isi kredensial Blynk dan verifikasi datastream V0-V9 terbentuk di console.
- [ ] Ganti `AP_PASS` dari default `12345678`.
- [ ] Verifikasi tipe buzzer (active HIGH vs LOW) saat uji pertama.
- [ ] (Fallback) Jika intermiten masih ada setelah fix: ganti strategi hardcode
      channel dengan **auto-discover** di node — node scan SSID router saat boot,
      ambil channel-nya, baru set ESP-NOW. Lebih robust, menambah kompleksitas
      startup.
- [ ] (Opsional) Threshold via Blynk slider agar tuning tanpa downtime AP mode.
- [ ] (Opsional) Dioda flyback 1N4148 di buzzer.
- [ ] (Opsional) Statistik packet loss per node (data `seq` sudah tersedia, belum
      dipakai) sebagai halaman LCD ke-4.
- [ ] (Opsional) Enclosure 3D print + mounting untuk node dan gateway.

---

## 9. Konteks Bisnis

Bagian dari pengembangan produk IoT komersial untuk e-commerce (custom IoT, 3D
printing, laser cutting). Arsitektur multi-node ini berpotensi jadi produk dasar
untuk monitoring gudang, cold storage, atau ruang server dengan beberapa titik ukur.

Untuk kalkulasi HPP nanti: BOM per sistem = 4x (ESP32-C3 Super Mini + AHT10) +
1x (ESP32 DevKit + LCD 20x4 + level shifter + buzzer + button) + 5x power supply/USB
+ enclosure + material pendukung, ditambah jasa (desain, cetak 3D, pemrograman,
perakitan). NRE (desain + firmware) sebaiknya dipisah sebagai biaya setup sekali,
lalu unit berikutnya dihargai di HPP per-unit + margin.

---

## 10. Catatan untuk Orchestrator

- Semua kredensial di kode adalah **placeholder**. Jangan pernah menulis nilai asli
  (SSID, password WiFi, Blynk token, MAC asli) ke dalam dokumen atau kode yang
  di-share.
- Prinsip arsitektur yang tidak boleh dilanggar saat refactor: (1) tidak ada
  `delay()` di `loop()` gateway, (2) channel ESP-NOW node harus sama dengan channel
  router, (3) `Blynk.run()` hanya saat WiFi connected, (4) struct `sensor_packet_t`
  harus identik byte-for-byte di node dan gateway, (5) flag `consumed` di
  `handleButton()` menjaga presedensi mute vs long-press.
- Gaya kerja yang diharapkan: tampilkan rencana/outline dulu sebelum build penuh,
  sikap kritis terhadap asumsi, sajikan HPP/BOM dalam tabel.
