# ESP-NOW Multi-Node Temperature & Humidity Monitor

Empat node sensor (ESP32-C3 Super Mini + AHT20/AHT21) mengirim suhu dan kelembaban lewat ESP-NOW ke satu
gateway (ESP32 DevKit). Gateway menampilkan data di LCD 20x4, membunyikan buzzer bila ada batas yang
dilanggar atau node bermasalah, dan meneruskan data ke Blynk IoT lewat WiFi.

```
node 1..4  --ESP-NOW (tiap 10-12 s)-->  gateway  --WiFi (tiap 60 s)-->  Blynk IoT
                                          |-- LCD 20x4, buzzer, tombol
```

## Cara kerja

1. **Node** membaca sensor tiap 10-12 detik saat radionya mati (agar tidak memanaskan sensor), menghidupkan
   radio, mengirim satu paket (nomor node, suhu, RH, nomor urut, status sensor), lalu mematikan radio lagi.
2. **Gateway** menerima paket, memperbarui LCD, dan membandingkannya dengan batas suhu dan RH.
3. **Alarm:** pelanggaran batas di-latch per node dan baru hilang setelah node itu kembali aman. Node yang
   diam atau sensornya rusak memicu alarm fault dengan pola buzzer berbeda. Tombol dapat me-mute bunyi.
4. **Cloud:** tiap 60 detik gateway mengirim data ke Blynk. Bila WiFi atau internet putus, pembacaan, LCD,
   dan buzzer tetap berjalan; gateway menyambung ulang sendiri.
5. **Channel:** ESP-NOW harus satu channel dengan router. Bila channel router berubah, node yang tidak lagi
   mendapat ACK mencari gateway di channel 1..13 dan menyimpan channel barunya.

## Fitur

- **Auto-pairing:** satu firmware untuk semua node; MAC gateway dan nomor node tidak di-hardcode.
- **Channel hunting:** node mencari ulang gateway bila channel router berubah.
- **5 WiFi tersimpan:** bila jaringan aktif gagal, gateway memilih jaringan tersimpan dengan sinyal terkuat.
- **Portal setup (non-blocking):** WiFi serta batas suhu dan RH diatur dari browser; monitoring tetap jalan.
- **Alarm latch per node** dengan hysteresis (2 C / 3 %RH, 3 sampel), terpisah dari alarm fault/offline
  (node diam lebih dari 45 s atau sensor error).
- **Kompensasi self-heating:** radio node dimatikan di antara pengiriman, plus offset kalibrasi per node.
- **Validasi sensor:** CRC, status busy/kalibrasi, rentang, dan recovery bus I2C.

## Hardware

| Bagian | Komponen |
|---|---|
| Node (x4) | ESP32-C3 Super Mini, AHT20/AHT21 (I2C 0x38), catu USB 5 V |
| Gateway (x1) | ESP32 DevKit (WROOM-32), LCD I2C 20x4 (0x27), push button, buzzer aktif |
| Level shifter | I2C bidirectional (mis. BSS138) bila LCD diberi 5 V |

| Node | GPIO |  | Gateway | GPIO |
|---|---|---|---|---|
| AHT SDA | 5 |  | LCD SDA | 21 |
| AHT SCL | 6 |  | LCD SCL | 22 |
| LED (onboard) | 8 |  | Tombol ke GND | 27 |
| Tombol BOOT (onboard) | 9 |  | Buzzer (active HIGH) | 26 |

## Build dan upload (PlatformIO)

Platform dikunci di `espressif32@6.9.0` (Arduino core 2.0.17).

```
cp include/blynk_secrets.example.h include/blynk_secrets.h    # lalu isi; file ini tidak ikut git
pio run -e gateway -t upload --upload-port COMx
pio run -e node -t upload --upload-port COMx                  # sama untuk semua node
```

Environment `node1`..`node4` hanya pintasan untuk komputer pengembang (nomor yang diminta dan COM port
di `platformio.ini`). Sebagian board ESP32 DevKit tidak punya auto-reset: tahan tombol BOOT selama upload.

## Pemasangan pertama

1. **Pairing:** nyalakan gateway sambil menahan tombol sampai LCD menampilkan `PAIRING` (atau kirim
   `pair` lewat serial). Nyalakan node satu per satu; gateway memberi nomor 1..4. Jendela 60 s,
   diperpanjang setiap ada node yang berhasil.
2. **WiFi dan batas alarm:** buka portal (tahan tombol 3 s), sambungkan ke AP `Gateway-Setup`
   (password `12345678`), buka `192.168.4.1`, lalu *Configure WiFi*. Di halaman itu juga ada Suhu Min/Max
   dan Hum Min/Max (bawaan 15..40 C dan 30..80 %). Portal menutup sendiri setelah 180 s.
3. **Blynk:** buat datastream sesuai tabel di bawah.

Ganti `AP_PASS` di `src/gateway/main.cpp` sebelum dipakai di lapangan.

## Tombol gateway

| Kondisi | Aksi | Hasil |
|---|---|---|
| Buzzer berbunyi | tekan | mute (bunyi lagi setelah 10 menit untuk batas, 30 menit untuk fault) |
| Normal | tekan pendek | ganti halaman LCD |
| Tanpa alarm | tahan 3 s | buka/tutup portal |
| Ada alarm | lepas setelah 3..8 s (1 beep) | ACK paksa: hapus latch node offline/fault |
| Ada alarm | tahan 8 s (2 beep) | buka/tutup portal |
| Saat menyalakan | tahan | mode pairing |

Indikator kanan LCD: `W` WiFi, `P` portal, `B` Blynk, `!` alarm batas, `F` fault/offline.

## Perintah serial (115200)

| Gateway | Fungsi |
|---|---|
| `wifi SSID|PASSWORD` | simpan dan sambungkan |
| `wifi list`, `wifi forget SSID`, `wifi clear` | kelola jaringan tersimpan |
| `pair`, `pair list`, `pair clear` | mode pairing, lihat slot, kosongkan slot |

| Node | Fungsi |
|---|---|
| `show` | tampilkan konfigurasi |
| `cal t <C>`, `cal h <%>` | offset kalibrasi |
| `duty on`, `duty off` | radio mati di antara pengiriman (bawaan `on`) |
| `id <0..4>` | minta nomor tertentu lalu pairing ulang (0 = otomatis) |
| `unpair` | lepas pasangan (atau tahan BOOT 5 s setelah node menyala) |

Bila board gateway diganti, semua node harus di-`unpair` lalu dipasangkan ulang.

## Kalibrasi

Letakkan termometer acuan di dekat node, tunggu minimal 30 menit, lalu bandingkan.

- `cal t` dikurangkan dari bacaan: nilai baru = nilai lama + (bacaan node - acuan).
- RH otomatis dikoreksi mengikuti koreksi suhu (rasio tekanan uap jenuh), lalu ditambah `cal h`:
  nilai baru = nilai lama + (acuan - bacaan node), dihitung setelah `cal t` terpasang.

Nilai kalibrasi tersimpan di masing-masing node (NVS) dan bertahan setelah upload firmware.

## Datastream Blynk

| Pin | Isi |
|---|---|
| V0 / V1 | suhu / RH node 1 |
| V2 / V3 | suhu / RH node 2 |
| V4 / V5 | suhu / RH node 3 |
| V6 / V7 | suhu / RH node 4 |
| V8 | alarm batas (0/1) |
| V9 | jumlah node online |

V10 (bitmask fault) nonaktif; aktifkan `BLYNK_HAS_V10` setelah datastream dibuat.

## Keterbatasan

- ESP-NOW tidak dienkripsi, dan selama mode pairing node apa pun di sekitar bisa mendaftar.
- TX power node dibatasi 8.5 dBm (sebagian Super Mini tidak stabil di daya penuh).
- Alarm lokal (LCD dan buzzer) adalah lapisan utama; Blynk hanya lapisan kedua dan bukan untuk
  kondisi safety-critical.

## Struktur

| Folder | Isi |
|---|---|
| `src/node`, `src/gateway` | firmware |
| `include` | format paket (`protocol.h`) dan contoh secrets |
| `tools` | logger serial dan analisa log |
| `legacy` | sketch Arduino IDE versi awal (referensi saja) |
