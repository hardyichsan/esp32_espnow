#include "aht_sensor.h"
#include <Wire.h>

static const uint8_t AHT_ADDR       = 0x38;
static const uint8_t AHT_CMD_RESET  = 0xBA;
static const uint8_t AHT_CMD_MEASURE[3] = {0xAC, 0x33, 0x00};
static const uint8_t AHT_STATUS_BUSY  = 0x80;
static const uint8_t AHT_STATUS_CAL   = 0x08;
static const uint32_t AHT_MEAS_WAIT_MS = 80;    // datasheet: >= 75 ms
static const uint32_t AHT_BUSY_TIMEOUT_MS = 200;

static uint8_t crc8(const uint8_t *d, int n) {  // poly 0x31, init 0xFF (datasheet AHT20)
  uint8_t crc = 0xFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}

bool AhtSensor::probe() {
  Wire.beginTransmission(AHT_ADDR);
  return Wire.endTransmission() == 0;
}

bool AhtSensor::readStatus(uint8_t &s) {
  if (Wire.requestFrom((int)AHT_ADDR, 1) != 1) return false;
  s = Wire.read();
  return true;
}

bool AhtSensor::recoverBus() {
  Serial.printf("[I2C] recovery: SDA=%d SCL=%d sebelum\n", digitalRead(_sda), digitalRead(_scl));
  Wire.end();
  // Emulasi open-drain: INPUT_PULLUP = lepas, OUTPUT+LOW = tarik low.
  pinMode(_sda, INPUT_PULLUP);
  pinMode(_scl, INPUT_PULLUP);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(_sda) == LOW; i++) {
    pinMode(_scl, OUTPUT); digitalWrite(_scl, LOW);  delayMicroseconds(10);
    pinMode(_scl, INPUT_PULLUP);                      delayMicroseconds(10);
  }
  // STOP condition: SDA naik saat SCL high.
  pinMode(_sda, OUTPUT); digitalWrite(_sda, LOW);   delayMicroseconds(10);
  pinMode(_scl, INPUT_PULLUP);                      delayMicroseconds(10);
  pinMode(_sda, INPUT_PULLUP);                      delayMicroseconds(10);
  bool free = digitalRead(_sda) == HIGH && digitalRead(_scl) == HIGH;
  Wire.begin(_sda, _scl);
  Wire.setClock(100000);   // 100 kHz: konservatif untuk kabel jumper
  Wire.setTimeOut(50);
  Serial.printf("[I2C] recovery: SDA=%d SCL=%d sesudah -> %s\n",
                digitalRead(_sda), digitalRead(_scl), free ? "bus bebas" : "MASIH TERSANGKUT (cek pull-up/wiring)");
  return free;
}

bool AhtSensor::initSensor() {
  Wire.beginTransmission(AHT_ADDR);
  Wire.write(AHT_CMD_RESET);
  if (Wire.endTransmission() != 0) {
    Serial.println("[AHT] tidak ada ACK di 0x38 (soft reset)");
    return false;
  }
  delay(25);   // datasheet: reset <= 20 ms

  uint8_t s = 0;
  if (!readStatus(s)) { Serial.println("[AHT] gagal baca status"); return false; }
  Serial.printf("[AHT] status setelah reset = 0x%02X (cal=%d busy=%d)\n", s, !!(s & AHT_STATUS_CAL), !!(s & AHT_STATUS_BUSY));

  _initCmd = 0;
  if (!(s & AHT_STATUS_CAL)) {
    // AHT10 memakai 0xE1, AHT20/21 memakai 0xBE. Coba keduanya.
    const uint8_t cmds[2] = {0xE1, 0xBE};
    for (int i = 0; i < 2 && !(s & AHT_STATUS_CAL); i++) {
      Wire.beginTransmission(AHT_ADDR);
      Wire.write(cmds[i]); Wire.write(0x08); Wire.write(0x00);
      Wire.endTransmission();
      delay(15);
      if (readStatus(s) && (s & AHT_STATUS_CAL)) _initCmd = cmds[i];
      Serial.printf("[AHT] init cmd 0x%02X -> status 0x%02X\n", cmds[i], s);
    }
  }
  if (!(s & AHT_STATUS_CAL)) {
    Serial.println("[AHT] GAGAL: bit kalibrasi tidak pernah set (sensor rusak / bukan AHT?)");
    return false;
  }
  return true;
}

void AhtSensor::read(AhtReading &r) {
  r = AhtReading();

  Wire.beginTransmission(AHT_ADDR);
  Wire.write(AHT_CMD_MEASURE, 3);
  if (Wire.endTransmission() != 0) { r.flags |= ST_I2C_FAIL; return; }

  delay(AHT_MEAS_WAIT_MS);
  uint32_t t0 = millis();
  uint8_t s = AHT_STATUS_BUSY;
  while (millis() - t0 < AHT_BUSY_TIMEOUT_MS) {
    if (!readStatus(s)) { r.flags |= ST_I2C_FAIL; return; }
    if (!(s & AHT_STATUS_BUSY)) break;
    delay(5);
  }
  if (s & AHT_STATUS_BUSY) { r.statusByte = s; r.flags |= ST_BUSY_TIMEOUT; return; }

  uint8_t buf[7] = {0};
  int n = Wire.requestFrom((int)AHT_ADDR, 7);
  for (int i = 0; i < n && i < 7; i++) buf[i] = Wire.read();
  r.bytesRead = n;
  if (n < 6) { r.flags |= ST_I2C_FAIL; return; }

  r.statusByte = buf[0];
  if (!(buf[0] & AHT_STATUS_CAL)) r.flags |= ST_NOT_CALIB;

  if (_crcEnforced) {
    r.crcChecked = true;
    if (n < 7 || crc8(buf, 6) != buf[6]) r.flags |= ST_CRC_FAIL;
  }

  r.rawH = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | (buf[3] >> 4);
  r.rawT = ((uint32_t)(buf[3] & 0x0F) << 16) | ((uint32_t)buf[4] << 8) | buf[5];

  // Data semua 0x00 atau semua 0xFF = bus mengambang / sensor tidak mendorong data.
  bool allZero = true, allFF = true;
  for (int i = 1; i <= 5; i++) { if (buf[i] != 0x00) allZero = false; if (buf[i] != 0xFF) allFF = false; }
  if (allZero || allFF || r.rawH == 0 || r.rawH == 0xFFFFF || r.rawT == 0 || r.rawT == 0xFFFFF)
    r.flags |= ST_RANGE_FAIL;

  float h = (float)r.rawH * 100.0f / 1048576.0f;
  float t = (float)r.rawT * 200.0f / 1048576.0f - 50.0f;
  if (t < -40.0f || t > 85.0f || h < 0.0f || h > 100.0f) r.flags |= ST_RANGE_FAIL;

  r.temperature = t;
  r.humidity    = h;
  if (r.flags == 0) r.flags = ST_SENSOR_OK;
  else { r.temperature = NAN; r.humidity = NAN; }
}

void AhtSensor::detectVariant() {
  // AHT20/21 mengirim byte ke-7 = CRC8. AHT10 tidak (byte ke-7 tidak bermakna).
  // Ambil 3 bacaan; CRC cocok di semua => AHT2x. Tidak ada yang cocok => AHT10.
  int match = 0, total = 0;
  for (int i = 0; i < 3; i++) {
    Wire.beginTransmission(AHT_ADDR);
    Wire.write(AHT_CMD_MEASURE, 3);
    if (Wire.endTransmission() != 0) continue;
    delay(AHT_MEAS_WAIT_MS + 10);
    uint8_t buf[7] = {0};
    int n = Wire.requestFrom((int)AHT_ADDR, 7);
    for (int k = 0; k < n && k < 7; k++) buf[k] = Wire.read();
    if (n < 7 || (buf[0] & AHT_STATUS_BUSY)) continue;
    total++;
    if (crc8(buf, 6) == buf[6]) match++;
  }
  if (total >= 2 && match == total)      { _variant = "AHT20/AHT21 (CRC ada)";    _crcEnforced = true; }
  else if (match == 0 && total >= 2)     { _variant = "AHT10 (tanpa CRC byte)";   _crcEnforced = false; }
  else                                   { _variant = "tidak pasti (CRC tidak konsisten)"; _crcEnforced = false; }
  Serial.printf("[AHT] varian: %s  (CRC cocok %d/%d)  crc_enforced=%d  init_cmd=0x%02X\n",
                _variant, match, total, _crcEnforced, _initCmd);
}

bool AhtSensor::begin(int sdaPin, int sclPin) {
  _sda = sdaPin; _scl = sclPin;
  pinMode(_sda, INPUT_PULLUP); pinMode(_scl, INPUT_PULLUP);
  delay(2);
  bool stuck = (digitalRead(_sda) == LOW || digitalRead(_scl) == LOW);
  if (stuck) {
    Serial.printf("[I2C] PERINGATAN bus low saat boot (SDA=%d SCL=%d)\n", digitalRead(_sda), digitalRead(_scl));
    recoverBus();
  } else {
    Wire.begin(_sda, _scl);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
  }
  delay(40);   // datasheet: >= 20 ms setelah power-up
  if (!probe()) {
    Serial.println("[AHT] tidak ada ACK di 0x38. Cek VCC/GND/SDA=GPIO5/SCL=GPIO6/pull-up.");
    return false;
  }
  if (!initSensor()) return false;
  detectVariant();
  return true;
}
