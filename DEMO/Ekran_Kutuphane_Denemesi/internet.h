#ifndef INTERNET_MANAGER_H
#define INTERNET_MANAGER_H

#include <WiFi.h>
#include <HTTPClient.h>

class InternetManager {
  private:
    const char* ssid;
    const char* password;
    String firebaseUrl;
    
    unsigned long sonBaglantiDenemesi;
    bool wifiBaglan();

  public:
    // Yapıcı metod: Wi-Fi bilgileri ve Firebase proje linki
    InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url);
    
    void init();
    void loop(); // Wi-Fi koparsa arkadan bağlamaya çalışır
    
    // Veriyi Firebase'e yollayan fonksiyon
    bool veriGonder(String yol, String anahtar, int deger);
};

#endif