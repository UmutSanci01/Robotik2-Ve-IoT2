#include "mqtt.h"

MqttManager::MqttManager(const char* wifi_ssid, const char* wifi_pass, const char* broker_ip, int port, const char* c_adi) {
  this->ssid = wifi_ssid;
  this->password = wifi_pass;
  this->mqtt_server = broker_ip;
  this->mqtt_port = port;
  this->cihaz_adi = c_adi;
  this->sonBaglantiDenemesi = 0;
  this->dinlenecek_konu = NULL;
  
  this->client.setClient(this->espClient);
}

void MqttManager::init(MqttCallback callback, const char* abone_konusu) {
  WiFi.mode(WIFI_STA);
  client.setServer(mqtt_server, mqtt_port);
  
  // Eğer bu cihaz veri dinleyecekse ayarlarını yap
  if (callback != NULL) {
    client.setCallback(callback);
    this->dinlenecek_konu = abone_konusu;
  }
  
  Serial.print(cihaz_adi);
  Serial.println(" - MQTT Modulu Baslatildi.");
}

bool MqttManager::wifiBaglan() {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.begin(ssid, password);
  return false;
}

bool MqttManager::mqttBaglan() {
  if (client.connected()) return true;

  if (client.connect(cihaz_adi)) {
    Serial.println("MQTT Broker'a Baglanildi!");
    
    // Bağlantı kurulduğunda, eğer dinlememiz gereken bir konu varsa abone ol
    if (dinlenecek_konu != NULL) {
      client.subscribe(dinlenecek_konu);
      Serial.print("Abone olundu: ");
      Serial.println(dinlenecek_konu);
    }
    return true;
  }
  return false;
}

void MqttManager::loop() {
  unsigned long suAn = millis();
  
  if (!client.connected()) {
    // Spam engeli: Sadece 5 saniyede bir bağlanmayı dene
    if (suAn - sonBaglantiDenemesi > 5000) {
      sonBaglantiDenemesi = suAn;
      
      if (wifiBaglan()) {
        mqttBaglan();
      }
    }
  } else {
    client.loop(); // Bağlantı varsa gelen mesajları dinle
  }
}

bool MqttManager::veriGonder(const char* konu, int deger) {
  if (!client.connected()) return false;
  
  char mesaj[16];
  snprintf(mesaj, sizeof(mesaj), "%d", deger);
  return client.publish(konu, mesaj);
}