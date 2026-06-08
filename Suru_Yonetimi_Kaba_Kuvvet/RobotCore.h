#ifndef ROBOTCORE_H
#define ROBOTCORE_H

#include <Arduino.h>

enum RobotDurumu { BEKLIYOR, DONUYOR, ILERLIYOR, KALIBRASYON_MODU, RANDEVU_BEKLIYOR};

class RobotCore {
private:
    RobotDurumu durum;
    float targetYaw;
    float lastErrorYaw;
    uint32_t lastControl;
    float hedefMesafeCM;
    long hedefAdim;
    uint32_t sonInternetKontrol;
    float yawDegrees;
    int gercekMinPWM;
    int kalibrasyonAsamasi;
    int testPWM;
    const float adimBasinaCM = 1.068;
    float posX = 0.0; // Robotun X koordinatı (cm cinsinden)
    float posY = 0.0; // Robotun Y koordinatı (cm cinsinden)
    
    uint32_t randevuZamani;
    float randevuAci;
    float randevuMesafe;
    bool isBrokerDevice;
    
    void stateBekliyor();
    void stateDonuyor(float errorYaw);   // Tek parametre
    void stateIlerliyor(float errorYaw); // Tek parametre
    void stateKalibrasyon();

public:
    RobotCore();
    
    // Sadece motor, MPU ve odometriyi başlatır (Çekirdek 1)
    void begin(); 
    
    // İnternet ve Firebase bağlantısını başlatır (Çekirdek 0)
    void bulutBaslat(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int kanal);
    
    // Firebase veri okuma/yazma döngüsü (Çekirdek 0)
    void internetDongusu(); 
    
    // Motor ve MPU ana kontrol döngüsü (Çekirdek 1)
    void run(); 

    bool motorlarCalisiyor() { return (durum == DONUYOR || durum == ILERLIYOR || durum == KALIBRASYON_MODU); }

    void getAnlikDurum(float& x, float& y, float& aci) {
        x = posX;
        y = posY;
        aci = yawDegrees;
    }

    // İsterse tek tek de çekebilmesi için getter fonksiyonları
    float getX() { return posX; }
    float getY() { return posY; }
    float getAci() { return yawDegrees; }

    // Motor kodlarının (örneğin stateIlerliyor içinde) koordinatları güncelleyebilmesi için setter fonksiyonları
    void setPozisyon(float x, float y) {
        posX = x;
        posY = y;
    }
};

#endif