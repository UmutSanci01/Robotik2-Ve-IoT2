#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <WiFi.h>
#include <PubSubClient.h>

// Gelen mesajları yakalayacak fonksiyonun kalıbı
typedef void (*MqttCallback)(char* topic, byte* payload, unsigned int length);

class MqttManager {
  private:
    const char* ssid;
    const char* password;
    const char* mqtt_server;
    int mqtt_port;
    const char* cihaz_adi; // ESP32'leri birbirinden ayırmak için
    const char* dinlenecek_konu; // Eğer veri dinleyeceksek
    
    WiFiClient espClient;
    PubSubClient client;
    
    unsigned long sonBaglantiDenemesi;
    bool wifiBaglan();
    bool mqttBaglan();

  public:
    // Yapıcı Metot
    MqttManager(const char* wifi_ssid, const char* wifi_pass, const char* broker_ip, int port, const char* c_adi);
    
    // Kurulum
    void init(MqttCallback callback = NULL, const char* abone_konusu = NULL);
    
    // Arka Plan Kalp Atışı
    void loop();
    
    // Veri Gönderme (Publish)
    bool veriGonder(const char* konu, int deger);
};

#endif