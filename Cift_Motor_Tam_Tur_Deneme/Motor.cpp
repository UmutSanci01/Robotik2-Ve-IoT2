#include "Motor.h"

Motor::Motor(uint8_t pin1, uint8_t pin2, volatile long* counter, volatile int* dirFlag) {
    _pin1 = pin1; 
    _pin2 = pin2;
    _counter = counter;
    _dirFlag = dirFlag; 
    _target = 0;
    _moving = false;
}

void Motor::begin() {
    // Yeni ESP32 3.0+ API: ledcAttach(pin, frekans, çözünürlük)
    // Kanal atamasını ESP32 artık arka planda kendi yapıyor.
    ledcAttach(_pin1, 5000, 8);
    ledcAttach(_pin2, 5000, 8);
    
    stop();
}

void Motor::drive(int speed) {
    if (speed == 0) {
        stop();
        return;
    }

    if (speed > 0 && speed < MIN_PWM) speed = MIN_PWM;
    if (speed < 0 && speed > -MIN_PWM) speed = -MIN_PWM;

    if (speed > 0) {
        *_dirFlag = 1; 
        // Yeni API'de kanala değil, doğrudan pine yazıyoruz
        ledcWrite(_pin1, speed);
        ledcWrite(_pin2, 0);
    } else {
        *_dirFlag = -1; 
        ledcWrite(_pin1, 0);
        ledcWrite(_pin2, -speed);
    }
}

void Motor::stop() {
    *_dirFlag = 0; 
    ledcWrite(_pin1, LOW);
    ledcWrite(_pin2, LOW);
    _moving = false;
}

void Motor::setTarget(long targetSteps) {
    _target = *_counter + targetSteps;
    _moving = true;
}

void Motor::update() {
    if (!_moving) return;

    long error = _target - *_counter;

    // Hedefe tam olarak ulaşıldıysa motoru durdur
    if (error == 0) {
        stop();
        return;
    }

    // P-Kontrol (Oransal Kontrol): Hata miktarına göre hızı belirle
    float Kp = 20.0; // Güç katsayısı (Her 1 birim hata için eklenecek PWM değeri)
    int speed = error * Kp; 

    // Hesaplanan hızı donanımsal sınırlara (Maksimum 255) kırp
    if (speed > 255) speed = 255;
    if (speed < -255) speed = -255;

    // Not: Hız çok düşse bile drive() fonksiyonunuzun içindeki 
    // MIN_PWM (130) koruması devreye girecek ve motor kilitlenmeyecektir.
    drive(speed);
}

bool Motor::isMoving() {
    return _moving;
}