#ifndef INTERNET_MANAGER_H
#define INTERNET_MANAGER_H

#include <WiFi.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "SwarmPacket.h"

class InternetManager {
  private:
    const char* ssid;
    const char* password;
    String firebaseUrl;
    bool isBrokerDevice; // True ise Lider, False ise Asker
    int wifiChannel;      // ESP-NOW eşleşmesi için modemin kanalı
    
    unsigned long lastConnectionAttempt;
    bool connectWifi();

  public:
    // Constructor genişletildi: Rol ve Kanal bilgisi alıyor
    InternetManager(const char* wifiSsid, const char* wifiPass, String dbUrl, bool brokerDevice, int channel);
    
    void init();
    void loop(); 
    
    bool sendData(String route, String key, int value);
    int readInt(String fullPath);
    float readFloat(String fullPath);

    // --- SÜRÜ (ESP-NOW) TELEMETRİSİ ---
    void broadcastPacket(SwarmPacket packet);
    static void onDataReceive(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len);

    // Backward-compatible aliases for the previous Turkish names.
    bool veriGonder(String yol, String anahtar, int deger) { return sendData(yol, anahtar, deger); }
    int veriOku(String tamYol) { return readInt(tamYol); }
    float veriOkuFloat(String tamYol) { return readFloat(tamYol); }
    void espNowYayinla(SwarmPacket paket) { broadcastPacket(paket); }
};

#endif