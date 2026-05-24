// Motor.h
// NESNE YÖNELİMLİ Motor sınıfı - enkoder, sürücü pinleri ve hareket mantığı
// ESP32 + ESP32Encoder kütüphanesi ile PCNT tabanlı enkoder kullanımı
#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include <ESP32Encoder.h>

class Motor {
public:
    // in1/in2: sürücü yön pinleri; pwmPin: PWM çıkışı (ledc);
    // encoderAPin/encoderBPin: ESP32Encoder için iki pin
    Motor(uint8_t in1Pin, uint8_t in2Pin, uint8_t pwmPin, uint8_t encoderAPin, uint8_t encoderBPin);
    void begin();

    // Hedef adım sayısını göreli olarak ayarlar (pozitif: ileri, negatif: geri)
    void setTargetSteps(int32_t steps);

    // Döngü içinde sıkça çağrılmalı: motor durumunu günceller ve fren/ilerleme kararını alır
    void update();

    // Anlık enkoder sayısı
    int32_t getPosition();

    // Motoru hemen aktif frenle durdur
    void stop();

    // Motorun çalışıp çalışmadığını döndürür
    bool isBusy() const;

    // Minimum PWM (güç eşiği) - TT motor stall'ını önlemek için 140'ten küçük olmamalı
    void setMinPWM(uint8_t pwm);

private:
    ESP32Encoder encoder;
    const uint8_t m_in1Pin;
    const uint8_t m_in2Pin;
    const uint8_t m_pwmPin;
    const uint8_t m_encoderPin;
    const uint8_t m_encoderPin2;

    // Hedef pozisyon (mutlak enkoder sayısı)
    volatile int32_t m_targetPos;
    volatile bool m_hasTarget;

    uint8_t m_minPWM;

    // Güvenlik: maksimum bir hareket süresi (ms) - takılmalarda kaçış sağlar
    static const unsigned long MAX_RUN_MS = 5000UL;
    unsigned long m_moveStartMs;

    // ledc ayarları
    static const int PWM_FREQ = 20000;
    static const int PWM_RES = 8; // 0-255

    // İç fonksiyon: sürücüye yön + PWM uygula
    void driveDirection(bool forward, uint8_t pwm);
};

#endif