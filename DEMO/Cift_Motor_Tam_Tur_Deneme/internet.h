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
    InternetManager(const char* wifi_ssid, const char* wifi_pass, String db_url);
    
    void init();
    void loop(); 
    
    bool veriGonder(String yol, String anahtar, int deger);
    
    // YENİ: Firebase üzerinden spesifik bir veriyi okumak için
    int veriOku(String tamYol);
    float veriOkuFloat(String tamYol);
};

#endif