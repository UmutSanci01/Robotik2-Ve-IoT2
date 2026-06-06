#include "internet.h"

InternetManager::InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url) {
  this->ssid = wifi_ssid;
  this->password = wifi_pass;
  this->firebaseUrl = db_url;
  this->sonBaglantiDenemesi = 0;
}

void InternetManager::init() {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_2dBm);
  Serial.println("Internet Modulu Baslatildi. Wi-Fi araniyor...");
  wifiBaglan();
}

bool InternetManager::wifiBaglan() {
  if (WiFi.status() == WL_CONNECTED) return true;
  
  WiFi.begin(ssid, password);
  return false;
}

void InternetManager::loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - sonBaglantiDenemesi > 5000) {
      sonBaglantiDenemesi = millis();
      wifiBaglan();
    }
  }
}

bool InternetManager::veriGonder(String yol, String anahtar, int deger) {
  if (WiFi.status() != WL_CONNECTED) return false;

  HTTPClient http;
  String tamUrl = firebaseUrl + yol + ".json";
  http.begin(tamUrl);
  http.addHeader("Content-Type", "application/json");

  String jsonVeri = "{\"" + anahtar + "\": " + String(deger) + "}";
  int httpResponseCode = http.PATCH(jsonVeri);
  http.end(); 

  return (httpResponseCode == 200);
}

// YENİ: Belirtilen URL'deki değeri çeker. Örn: yol = "robot/komut/yeni_komut"
int InternetManager::veriOku(String tamYol) {
  if (WiFi.status() != WL_CONNECTED) return -999;

  HTTPClient http;
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  int deger = -999;
  
  if (httpCode == 200) {
    deger = http.getString().toInt();
  }
  
  http.end();
  return deger;
}

float InternetManager::veriOkuFloat(String tamYol) {
  if (WiFi.status() != WL_CONNECTED) return -999.0;

  HTTPClient http;
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  float deger = -999.0;
  
  if (httpCode == 200) {
    deger = http.getString().toFloat();
  }
  
  http.end();
  return deger;
}