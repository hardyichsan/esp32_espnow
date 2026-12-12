// Format paket ESP-NOW bersama node <-> gateway. SATU-SATUNYA definisi: jangan duplikasi.
#pragma once
#include <stdint.h>

// Bit di field `status`. bit0 dipertahankan identik dengan firmware lama
// (gateway lama hanya memeriksa bit0), bit lain tambahan diagnostik.
#define ST_SENSOR_OK      0x01  // bacaan valid (lolos semua validasi)
#define ST_BUSY_TIMEOUT   0x02  // AHT tetap busy setelah timeout
#define ST_CRC_FAIL       0x04  // CRC8 byte ke-7 tidak cocok (AHT20/21)
#define ST_NOT_CALIB      0x08  // bit kalibrasi di status AHT = 0
#define ST_RANGE_FAIL     0x10  // nilai mentah 0/FFFFF atau di luar rentang fisik
#define ST_I2C_FAIL       0x20  // tidak ada ACK / short read
#define ST_RECOVERED      0x40  // bus I2C baru saja di-recovery sebelum bacaan ini

typedef struct __attribute__((packed)) {
  uint8_t  node_id;
  float    temperature;
  float    humidity;
  uint16_t seq;
  uint8_t  status;
} sensor_packet_t;

static_assert(sizeof(sensor_packet_t) == 12, "sensor_packet_t harus 12 byte (wire format)");

// Channel ESP-NOW default. Gateway mengikuti channel router saat WiFi up dan menyimpan
// channel terakhir di NVS; node menyimpan channel hasil channel-hunting di NVS.
#ifndef ESPNOW_CHANNEL
#define ESPNOW_CHANNEL 6
#endif

// Probe untuk channel hunting node. Gateway meng-ACK di layer MAC (itu yang dipakai node),
// isinya diabaikan. Panjang 4 byte != sizeof(sensor_packet_t), tidak bentrok.
typedef struct __attribute__((packed)) {
  uint8_t magic[3];   // 'P','R','B'
  uint8_t node_id;
} probe_packet_t;
static_assert(sizeof(probe_packet_t) == 4, "probe_packet_t harus 4 byte");

// Balasan gateway atas probe: channel radio gateway yang sebenarnya. Perlu karena channel
// 2.4 GHz bertetangga saling tumpang tindih, sehingga ACK saja tidak cukup untuk menentukannya.
typedef struct __attribute__((packed)) {
  uint8_t magic[3];   // 'C','H','N'
  uint8_t channel;
} chan_packet_t;
static_assert(sizeof(chan_packet_t) == 4, "chan_packet_t harus 4 byte");

// Auto-pairing. Node yang belum berpasangan mem-broadcast PRQ di tiap channel; gateway HANYA
// membalas PAK saat mode pairing aktif. Node menyimpan MAC pengirim PAK, nomor node, dan channel.
typedef struct __attribute__((packed)) {
  uint8_t magic[3];   // 'P','R','Q'
  uint8_t want_id;    // nomor node yang diminta, 0 = terserah gateway
} pair_req_t;
typedef struct __attribute__((packed)) {
  uint8_t magic[3];   // 'P','A','K'
  uint8_t node_id;    // nomor yang diberikan gateway, 0 = penuh/ditolak
  uint8_t channel;
} pair_ack_t;
static_assert(sizeof(pair_req_t) == 4 && sizeof(pair_ack_t) == 5, "ukuran paket pairing");
