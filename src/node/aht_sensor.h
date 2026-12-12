// Driver AHT10/AHT20/AHT21 minimal (tanpa Adafruit AHTX0) agar tiap bacaan
// bisa divalidasi: busy bit, calibrated bit, CRC8, nilai mentah 0/saturasi,
// dan I2C bus recovery. Adafruit AHTX0 tidak mengekspos status/CRC per bacaan.
#pragma once
#include <Arduino.h>
#include "protocol.h"

struct AhtReading {
  float    temperature = NAN;
  float    humidity    = NAN;
  uint8_t  statusByte  = 0;      // byte status mentah dari sensor
  uint8_t  flags       = 0;      // kombinasi ST_* (ST_SENSOR_OK jika valid)
  uint32_t rawH        = 0;
  uint32_t rawT        = 0;
  bool     crcChecked  = false;
  int      bytesRead   = 0;
};

class AhtSensor {
 public:
  // Return true jika sensor merespons dan terkalibrasi. Selalu mencoba bus recovery dulu
  // bila SDA/SCL tersangkut low.
  bool begin(int sdaPin, int sclPin);
  // Satu kali pengukuran + validasi. r.flags & ST_SENSOR_OK == valid.
  void read(AhtReading &r);
  // Recovery bus: 9 clock pulse + STOP, lalu Wire.begin ulang. Return true jika SDA bebas.
  bool recoverBus();
  // Re-inisialisasi sensor (soft reset + calibrate) tanpa recovery bus.
  bool initSensor();

  const char *variantName() const { return _variant; }
  bool crcEnforced() const { return _crcEnforced; }
  uint8_t initCmd() const { return _initCmd; }

 private:
  bool    probe();
  bool    readStatus(uint8_t &s);
  void    detectVariant();
  int     _sda = -1, _scl = -1;
  bool    _crcEnforced = false;
  uint8_t _initCmd = 0;
  const char *_variant = "unknown";
};
