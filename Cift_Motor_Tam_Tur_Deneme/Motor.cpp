#include "Motor.h"
#include <driver/ledc.h>

// Temiz, tek bir Motor implementasyonu - header ile uyumlu
Motor::Motor(uint8_t in1Pin, uint8_t in2Pin, uint8_t pwmPin, uint8_t encoderAPin, uint8_t encoderBPin)
    : m_in1Pin(in1Pin), m_in2Pin(in2Pin), m_pwmPin(pwmPin), m_encoderPin(encoderAPin), m_encoderPin2(encoderBPin),
    m_targetPos(0), m_hasTarget(false), m_minPWM(140), m_moveStartMs(0) {
}

void Motor::begin() {
    pinMode(m_in1Pin, OUTPUT);
    pinMode(m_in2Pin, OUTPUT);
    pinMode(m_pwmPin, OUTPUT);

    // ledc (ESP32 Core 3.0+) PWM başlatma - yeni API
    ledcAttach(m_pwmPin, PWM_FREQ, PWM_RES);

    // Enkoder: tek kenar (attachSingleEdge) kullanıyoruz (20 delik -> 1 tur = 20 adım)
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    encoder.attachSingleEdge(m_encoderPin, m_encoderPin2);
    encoder.clearCount();

    // Başlangıçta frenli (güvenli)
    stop();
}

void Motor::setTargetSteps(int32_t steps) {
    int32_t cur = encoder.getCount();
    m_targetPos = cur + steps;
    m_hasTarget = true;
    m_moveStartMs = millis();
}

int32_t Motor::getPosition() {
    return (int32_t)encoder.getCount();
}

bool Motor::isBusy() const {
    return m_hasTarget;
}

void Motor::setMinPWM(uint8_t pwm) {
    if (pwm < 140) pwm = 140;
    m_minPWM = pwm;
}

void Motor::stop() {
    // L293D mini: aktif fren için IN1/IN2 aynı seviyeye (LOW) çekilir
    // Ve PWM 0 yapılır. Bu, sürücünün çıkışlarını kısa devreleyerek fren etkisi verir.
    ledcWrite(m_pwmPin, 0);
    digitalWrite(m_in1Pin, LOW);
    digitalWrite(m_in2Pin, LOW);
}

void Motor::driveDirection(bool forward, uint8_t pwm) {
    if (pwm == 0) { stop(); return; }
    // PWM aralığı 0-255 (PWM_RES=8)
    if (forward) {
        digitalWrite(m_in1Pin, HIGH);
        digitalWrite(m_in2Pin, LOW);
    } else {
        digitalWrite(m_in1Pin, LOW);
        digitalWrite(m_in2Pin, HIGH);
    }
    ledcWrite(m_pwmPin, pwm);
}

void Motor::update() {
    if (!m_hasTarget) return;

    int32_t pos = encoder.getCount();
    int32_t err = m_targetPos - pos;

    // Tolerans +/-1 adım -> hedefe ulaştıktan sonra aktif fren
    if (abs(err) <= 1) {
        stop();
        m_hasTarget = false;
        return;
    }

    // P-Kontrol (Oransal Kontrol): Hata miktarına göre hızı belirle
    float Kp = 25.0; // Güç katsayısı (Her 1 birim hata için eklenecek PWM değeri)
    int speed = error * Kp; 

    bool forward = (err > 0);
    // Bang-Bang: hedef varsa tam güç (ama min PWM ile sınırlı)
    driveDirection(forward, m_minPWM);
}