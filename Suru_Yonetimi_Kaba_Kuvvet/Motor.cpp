#include "Motor.h"

Motor::Motor(uint8_t pin1, uint8_t pin2, volatile long* counter, volatile int* dirFlag) {
    _pin1 = pin1; 
    _pin2 = pin2;
    _counter = counter;
    _dirFlag = dirFlag; 
    _target = 0;
    _moving = false;
    _minPWM = 100; 
}

void Motor::begin() {
    ledcAttach(_pin1, 5000, 8);
    ledcAttach(_pin2, 5000, 8);
    stop();
}

void Motor::setMinPWM(int minPWM) {
    _minPWM = minPWM;
}

void Motor::drive(int speed) {
    if (speed == 0) {
        stop();
        return;
    }

    // PID çok küçük bir değer üretse bile, kalibre edilen gücün altına inmesine izin verme
    // if (speed > 0 && speed < _minPWM) speed = _minPWM;
    // if (speed < 0 && speed > -_minPWM) speed = -_minPWM;

    if (speed > 0) {
        *_dirFlag = 1; 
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
    // AKTİF ELEKTROMANYETİK FREN! (Motorlar çivi gibi çakılacak)
    ledcWrite(_pin1, 0); 
    ledcWrite(_pin2, 0); 
    _moving = false;
}

void Motor::setTarget(long targetSteps) {
    _target = *_counter + targetSteps;
    _moving = true;
}

void Motor::update(int speedOffset) {
    if (!_moving) return;

    long error = _target - *_counter;

    if (error == 0) {
        stop();
        return;
    }

    float Kp = 15.0; 
    int targetSpeed = error * Kp; 
    int finalSpeed = targetSpeed + speedOffset;

    if (finalSpeed > 255) finalSpeed = 255;
    if (finalSpeed < -255) finalSpeed = -255;

    drive(finalSpeed);
}

void Motor::runContinuous(int speed) {
    // Yumuşatma gecikmeleri silindi, anında tepki verecek
    if (speed > 255) speed = 255;
    if (speed < -255) speed = -255;
    drive(speed);
}

bool Motor::isMoving() {
    return _moving;
}