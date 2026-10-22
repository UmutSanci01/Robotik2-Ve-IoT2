#ifndef ROBOTCORE_H
#define ROBOTCORE_H

#include <Arduino.h>

// YENİ DURUMLAR: DONUS_KONTROL ve ILERI_KONTROL eklendi
enum RobotDurumu { BEKLIYOR, DONUYOR, DONUS_KONTROL, ILERLIYOR, ILERI_KONTROL, KALIBRASYON_MODU, RANDEVU_BEKLIYOR, SURUYU_BEKLE};

class RobotCore {
private:
    RobotDurumu durum;
    float targetYaw;
    float lastErrorYaw;
    float hedefMesafeCM;
    long hedefAdim;
    uint32_t sonInternetKontrol;
    float yawDegrees;
    int gercekMinPWM;
    int kalibrasyonAsamasi;
    int testPWM;
    const float adimBasinaCM = 1.068;
    float posX = 0.0; 
    float posY = 0.0; 

    uint8_t myRobotID;

    // Sürü (Randevu) Değişkenleri
    uint32_t randevuZamani;
    float randevuAci;
    float randevuMesafe;
    bool isBrokerDevice;
    bool hazirRobotlar[4] = {false, false, false, false}; 

    // Kaba Kuvvet Zamanlayıcısı
    uint32_t beklemeZamanlayici;
    

    void stateBekliyor();
    void stateDonuyor(float errorYaw);   
    void stateDonusKontrol(float errorYaw); // YENİ
    void stateIlerliyor(float errorYaw); 
    void stateIleriKontrol();               // YENİ
    void stateKalibrasyon();
    void stateSuruyuBekle();


public:
    RobotCore();
    
    void begin(); 
    void bulutBaslat(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int kanal, int robotID); 
    void internetDongusu(); 
    void run(); 

    bool motorlarCalisiyor() { return (durum == DONUYOR || durum == DONUS_KONTROL || durum == ILERLIYOR || durum == ILERI_KONTROL || durum == KALIBRASYON_MODU); }

    void getAnlikDurum(float& x, float& y, float& aci) {
        x = posX;
        y = posY;
        aci = yawDegrees;
    }

    float getX() { return posX; }
    float getY() { return posY; }
    float getAci() { return yawDegrees; }

    void setPozisyon(float x, float y) {
        posX = x;
        posY = y;
    }
};

#endif