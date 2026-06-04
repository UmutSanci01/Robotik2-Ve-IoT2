#ifndef ROBOT_CORE_H
#define ROBOT_CORE_H

#include <Arduino.h>
#include <Wire.h>

// Robotun anlık durumlarını belirleyen durum makinesi
enum GorevDurumu { BEKLIYOR, DONUYOR, DONUS_KONTROL, ILERLIYOR, ILERI_KONTROL, KALIBRASYON_MODU };

class RobotCore {
private:
    GorevDurumu durum;
    
    // PID ve Hedef Değişkenleri
    float Kp_Y, Ki_Y, Kd_Y;
    float targetYaw, integralYaw, lastErrorYaw;
    float hedefMesafeCM;
    long hedefAdim;
    const float adimBasinaCM = 1.068;
    
    // Öğrenilen Değerler ve Durum Bayrakları
    float ogrenilenKaymaPayi;
    float ogrenilenAdimKayma;
    int ilkDonusYonu;
    bool anaDonusMu;
    
    // Zamanlayıcılar
    unsigned long sonInternetKontrol;
    unsigned long beklemeZamanlayici;
    
    int dinamikMinPWM;
    float yawDegrees;

    // Durum Makinesi Alt Fonksiyonları (Sadece içeriden çağrılır)
    void stateBekliyor();
    void stateDonuyor(float errorYaw);
    void stateDonusKontrol(float errorYaw);
    void stateIlerliyor(float errorYaw);
    void stateIleriKontrol();
    void stateKalibrasyon();

public:
    RobotCore();
    void begin(const char* ssid, const char* pass, const String& firebaseUrl);
    void run();
};

#endif