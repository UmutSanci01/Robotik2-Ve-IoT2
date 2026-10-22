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
    int wifiKanali;      // ESP-NOW eşleşmesi için modemin kanalı
    
    unsigned long sonBaglantiDenemesi;
    bool wifiBaglan();

  public:
    // Constructor genişletildi: Rol ve Kanal bilgisi alıyor
    InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url, bool isBroker, int kanal);
    
    void init();
    void loop(); 
    
    bool veriGonder(String yol, String anahtar, int deger);
    int veriOku(String tamYol);
    float veriOkuFloat(String tamYol);

    // --- SÜRÜ (ESP-NOW) TELEMETRİSİ ---
    void espNowYayinla(SwarmPacket paket);
    static void OnDataRecv(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len);
};

#endif