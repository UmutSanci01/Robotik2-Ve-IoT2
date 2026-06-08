#include "internet.h"

InternetManager::InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url) {
  this->ssid = wifi_ssid;
  this->password = wifi_pass;
  this->firebaseUrl = db_url;
  this->sonBaglantiDenemesi = 0;
}

void InternetManager::init() {
  WiFi.mode(WIFI_STA);
  // Brownout koruması harika, dokunmuyoruz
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
  // 1. KORUMA: Sunucu takılırsa sonsuza kadar bekleme, 3 saniyede iptal et
  http.setTimeout(3000); 
  
  String tamUrl = firebaseUrl + yol + ".json";
  http.begin(tamUrl);
  http.addHeader("Content-Type", "application/json");

  String jsonVeri = "{\"" + anahtar + "\": " + String(deger) + "}";
  int httpResponseCode = http.PATCH(jsonVeri);
  http.end(); 

  // 2. KORUMA: İşlem biter bitmez Çekirdek 0 Watchdog'una nefes aldır
  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return (httpResponseCode == 200);
}

int InternetManager::veriOku(String tamYol) {
  if (WiFi.status() != WL_CONNECTED) return -999;

  HTTPClient http;
  http.setTimeout(3000); // KORUMA 1
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  int deger = -999;
  
  if (httpCode == 200) {
    deger = http.getString().toInt();
  }
  
  http.end();
  
  vTaskDelay(15 / portTICK_PERIOD_MS); // KORUMA 2
  return deger;
}

float InternetManager::veriOkuFloat(String tamYol) {
  if (WiFi.status() != WL_CONNECTED) return -999.0;

  HTTPClient http;
  http.setTimeout(3000); // KORUMA 1
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  float deger = -999.0;
  
  if (httpCode == 200) {
    deger = http.getString().toFloat();
  }
  
  http.end();
  
  vTaskDelay(15 / portTICK_PERIOD_MS); // KORUMA 2
  return deger;
}