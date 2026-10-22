#include "internet.h"

// Global sürü değişkenlerinin fiziksel tanımları
volatile bool yeniPaketVar = false;
volatile SwarmPacket sonGelenPaket;

InternetManager::InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url, bool isBroker, int kanal) {
  this->ssid = wifi_ssid;
  this->password = wifi_pass;
  this->firebaseUrl = db_url;
  this->isBrokerDevice = isBroker;
  this->wifiKanali = kanal;
  this->sonBaglantiDenemesi = 0;
}

void InternetManager::init() {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_2dBm); 

  if (isBrokerDevice) {
    Serial.println("BROKER MODU: Wi-Fi ve Firebase aranıyor...");
    wifiBaglan();
  } else {
    Serial.println("CLIENT MODU: Liderin frekansı (Kanal) aranıyor...");
    
    // --- YENİ EKLENEN AKILLI TARAMA SİSTEMİ ---
    // Liderin bağlı olduğu ağın kanalını havadan buluyoruz
    int n = WiFi.scanNetworks();
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i) == String(ssid)) {
        wifiKanali = WiFi.channel(i);
        break;
      }
    }
    // Bulunan ortak kanala kilitleniyoruz!
    esp_wifi_set_channel(wifiKanali, WIFI_SECOND_CHAN_NONE);
    Serial.printf("Frekans Kilitlendi! Ortak Kanal: %d\n", wifiKanali);
  }

  // ESP-NOW Başlat
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Başlatılamadı! Donanım Hatası.");
    return;
  }

  if (!isBrokerDevice) {
    esp_now_register_recv_cb(InternetManager::OnDataRecv);
    Serial.println("Asker pusuya yattı, Liderden gelecek randevu emrini bekliyor...");
  } else {
    Serial.println("Lider telsiz hattı açıldı.");
  }
}

// ASKERLERİN KULAĞI: Havadan bir paket geldiğinde bu fonksiyon otomatik tetiklenir (Core 0'da)
void InternetManager::OnDataRecv(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len) {
  if (len == sizeof(SwarmPacket)) {
    memcpy((void*)&sonGelenPaket, incomingData, sizeof(SwarmPacket));
    yeniPaketVar = true; // Motorların dönen çekirdeğine (Core 1) haber uçur
  }
}

void InternetManager::espNowYayinla(SwarmPacket paket) {
  if (!isBrokerDevice) return;

  uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  
  // Kanal değişimi ihtimaline karşı eski kaydı silip taze ekliyoruz
  if (esp_now_is_peer_exist(broadcastAddress)) {
    esp_now_del_peer(broadcastAddress); 
  }

  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = WiFi.channel(); // Liderin o anki güncel modem kanalı
  peerInfo.encrypt = false;

  esp_now_add_peer(&peerInfo);
  
  // Paketi havaya fırlat!
  esp_now_send(broadcastAddress, (uint8_t *) &paket, sizeof(SwarmPacket));
  Serial.println("LIDER: Sürüye hücum emri fırlatıldı!");
}

bool InternetManager::wifiBaglan() {
  if (!isBrokerDevice) return false;
  if (WiFi.status() == WL_CONNECTED) return true;
  
  WiFi.begin(ssid, password);
  return false;
}

void InternetManager::loop() {
  // Sadece Broker interneti canlı tutmaya çalışır
  if (isBrokerDevice && WiFi.status() != WL_CONNECTED) {
    if (millis() - sonBaglantiDenemesi > 5000) {
      sonBaglantiDenemesi = millis();
      wifiBaglan();
    }
  }
}

bool InternetManager::veriGonder(String yol, String anahtar, int deger) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return false;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + yol + ".json");
  http.addHeader("Content-Type", "application/json");

  String jsonVeri = "{\"" + anahtar + "\": " + String(deger) + "}";
  int httpResponseCode = http.PATCH(jsonVeri);
  http.end(); 

  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return (httpResponseCode == 200);
}

int InternetManager::veriOku(String tamYol) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return -999;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  int deger = -999;
  
  if (httpCode == 200) {
    deger = http.getString().toInt();
  }
  
  http.end();
  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return deger;
}

float InternetManager::veriOkuFloat(String tamYol) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return -999.0;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + tamYol + ".json");
  int httpCode = http.GET();
  float deger = -999.0;
  
  if (httpCode == 200) {
    deger = http.getString().toFloat();
  }
  
  http.end();
  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return deger;
}