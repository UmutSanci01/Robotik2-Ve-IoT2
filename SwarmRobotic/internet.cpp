#include "internet.h"

// Global sürü değişkenlerinin fiziksel tanımları
volatile bool newPacketAvailable = false;
volatile SwarmPacket latestPacket;

InternetManager::InternetManager(const char* wifiSsid, const char* wifiPass, String dbUrl, bool brokerDevice, int channel) {
    this->ssid = wifiSsid;
    this->password = wifiPass;
    this->firebaseUrl = dbUrl;
    this->isBrokerDevice = brokerDevice;
    this->wifiChannel = channel;
    this->lastConnectionAttempt = 0;
}

void InternetManager::init() {
    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_2dBm); 

    if (isBrokerDevice) {
        Serial.println("BROKER MODE: Searching for Wi-Fi...");
        connectWifi();
    } else {
        Serial.println("CLIENT MODE: Scanning for leader channel...");
        int networkCount = WiFi.scanNetworks();
        for (int i = 0; i < networkCount; i++) {
            if (WiFi.SSID(i) == String(ssid)) {
                wifiChannel = WiFi.channel(i);
                break;
            }
        }
        esp_wifi_set_channel(wifiChannel, WIFI_SECOND_CHAN_NONE);
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW hardware error!");
        return;
    }

    esp_now_register_recv_cb(InternetManager::onDataReceive);
    Serial.println("Radio link open, swarm communication ready.");
}

// ASKERLERİN KULAĞI: Havadan bir paket geldiğinde bu fonksiyon otomatik tetiklenir (Core 0'da)
void InternetManager::onDataReceive(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len) {
  if (len == sizeof(SwarmPacket)) {
    memcpy((void*)&latestPacket, incomingData, sizeof(SwarmPacket));
    newPacketAvailable = true; // Motorların dönen çekirdeğine (Core 1) haber uçur
  }
}

void InternetManager::broadcastPacket(SwarmPacket packet) {
  // DÜZELTME: Askerlerin konuşma yasağı kaldırıldı.
  uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  
  if (esp_now_is_peer_exist(broadcastAddress)) {
    esp_now_del_peer(broadcastAddress); 
  }

  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  // Lider modemin, askerler liderin frekansından bağırır
  peerInfo.channel = isBrokerDevice ? WiFi.channel() : wifiChannel; 
  peerInfo.encrypt = false;

  esp_now_add_peer(&peerInfo);
  esp_now_send(broadcastAddress, (uint8_t *) &packet, sizeof(SwarmPacket));
}

bool InternetManager::connectWifi() {
  if (!isBrokerDevice) return false;
  if (WiFi.status() == WL_CONNECTED) return true;
  
  WiFi.begin(ssid, password);
  return false;
}

void InternetManager::loop() {
  // Sadece Broker interneti canlı tutmaya çalışır
  if (isBrokerDevice && WiFi.status() != WL_CONNECTED) {
    if (millis() - lastConnectionAttempt > 5000) {
      lastConnectionAttempt = millis();
      connectWifi();
    }
  }
}

bool InternetManager::sendData(String route, String key, int value) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return false;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + route + ".json");
  http.addHeader("Content-Type", "application/json");

  String payload = "{\"" + key + "\": " + String(value) + "}";
  int responseCode = http.PATCH(payload);
  http.end(); 

  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return (responseCode == 200);
}

int InternetManager::readInt(String fullPath) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return -999;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + fullPath + ".json");
  int httpCode = http.GET();
  int value = -999;
  
  if (httpCode == 200) {
    value = http.getString().toInt();
  }
  
  http.end();
  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return value;
}

float InternetManager::readFloat(String fullPath) {
  if (!isBrokerDevice || WiFi.status() != WL_CONNECTED) return -999.0;

  HTTPClient http;
  http.setTimeout(3000); 
  http.begin(firebaseUrl + fullPath + ".json");
  int httpCode = http.GET();
  float value = -999.0;
  
  if (httpCode == 200) {
    value = http.getString().toFloat();
  }
  
  http.end();
  vTaskDelay(15 / portTICK_PERIOD_MS); 
  return value;
}