#ifndef ROBOT_CORE_H
#define ROBOT_CORE_H

#include <Arduino.h>
#include <Wire.h>

enum GorevDurumu { BEKLIYOR, DONUYOR, ILERLIYOR, KALIBRASYON_MODU };

class RobotCore {
private:
    GorevDurumu durum;
    
    // Gerçek PD (PID) Değişkenleri
    float Kp_Y, Kd_Y;
    float targetYaw, lastErrorYaw;
    
    float hedefMesafeCM;
    long hedefAdim;
    const float adimBasinaCM = 1.068; 
    
    // --- 50 Hz KONTROL DÖNGÜSÜ ---
    uint32_t lastControl;
    
    // --- KALİBRASYON ---
    int gercekMinPWM; 
    int kalibrasyonAsamasi; 
    int testPWM;
    
    unsigned long sonInternetKontrol;
    float yawDegrees;

    void stateBekliyor();
    void stateDonuyor(float errorYaw, float derivativeYaw);
    void stateIlerliyor(float errorYaw, float derivativeYaw);
    void stateKalibrasyon();

public:
    RobotCore();
    void begin(const char* ssid, const char* pass, const String& firebaseUrl);
    void run();

    // Yuz kodu icin: motorlar calisiyor mu? (Face tarafindan loop()'ta okunur)
    bool motorlarCalisiyor() const { return durum != BEKLIYOR && durum != KALIBRASYON_MODU; }
};

#endif