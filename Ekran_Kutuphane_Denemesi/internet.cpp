#include "internet.h"

InternetManager::InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url) {
  this->ssid = wifi_ssid;
  this->password = wifi_pass;
  this->firebaseUrl = db_url;
  this->sonBaglantiDenemesi = 0;
}

void InternetManager::init() {
  WiFi.mode(WIFI_STA);
  Serial.println("Internet Modulu Baslatildi. Wi-Fi araniyor...");
  wifiBaglan();
}

bool InternetManager::wifiBaglan() {
  if (WiFi.status() == WL_CONNECTED) return true;
  
  WiFi.begin(ssid, password);
  return false;
}

// Wi-Fi kopukluklarını sistemi kilitlemeden denetler
void InternetManager::loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - sonBaglantiDenemesi > 5000) {
      sonBaglantiDenemesi = millis();
      wifiBaglan();
    }
  }
}

// REST API ile Firebase'e veri yazma
bool InternetManager::veriGonder(String yol, String anahtar, int deger) {
  // İnternet yoksa fonksiyonu iptal et (Sistem kitlenmesin)
  if (WiFi.status() != WL_CONNECTED) return false;

  HTTPClient http;
  
  // Firebase kuralı: URL'nin sonuna mutlaka .json eklenmeli
  String tamUrl = firebaseUrl + yol + ".json";
  
  http.begin(tamUrl);
  http.addHeader("Content-Type", "application/json");

  // JSON formatında veriyi paketle -> Örn: {"animasyon_id": 2}
  String jsonVeri = "{\"" + anahtar + "\": " + String(deger) + "}";

  // PATCH metodu veritabanındaki diğer verileri silmeden sadece belirttiğimiz anahtarı günceller
  int httpResponseCode = http.PATCH(jsonVeri);
  
  http.end(); // Hafızayı temizle

  // 200 (OK) döndüyse veri başarıyla buluta ulaştı demektir
  if (httpResponseCode == 200) {
    return true;
  } else {
    Serial.print("Firebase Hatasi, Kod: ");
    Serial.println(httpResponseCode);
    return false;
  }
}