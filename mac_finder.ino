/*
 * ============================================================
 *  SKETCH 1 dari 3  -  MAC ADDRESS FINDER
 * ------------------------------------------------------------
 *  Fungsi : cetak STA MAC address board ke Serial Monitor,
 *           dalam 2 format (string & C-array siap paste).
 *
 *  Flash sketch ini ke SEMUA board sekali (4 node + 1 gateway).
 *  Buka Serial Monitor @115200, catat MAC tiap board, dan
 *  beri label fisik (Node1..Node4, GW) agar tidak tertukar.
 *
 *  PENTING: ESP-NOW memakai STA MAC selama WiFi mode STA.
 *  Jadi yang dipakai di node.ino / gateway.ino adalah STA MAC,
 *  BUKAN AP MAC.
 *
 *  Board sama untuk ESP32-C3 Super Mini maupun ESP32 DevKit.
 * ============================================================
 */
#include <WiFi.h>
#include <esp_wifi.h>

void printStaMac() {
  uint8_t mac[6];
  esp_wifi_get_mac(WIFI_IF_STA, mac);

  char asString[18];
  snprintf(asString, sizeof(asString), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  char asArray[64];
  snprintf(asArray, sizeof(asArray),
           "{0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  Serial.println("--------------------------------------------");
  Serial.print("STA MAC (string) : ");
  Serial.println(asString);
  Serial.print("STA MAC (C-array): ");
  Serial.println(asArray);
  Serial.println("--------------------------------------------");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  WiFi.mode(WIFI_STA);
  delay(200);
  Serial.println();
  Serial.println("========== MAC ADDRESS FINDER ==========");
  Serial.println("Catat STA MAC di bawah, lalu beri label board.");
  Serial.println();
}

void loop() {
  printStaMac();
  delay(3000);
}
