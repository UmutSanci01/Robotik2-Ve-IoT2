#ifndef MOTOR_H
#define MOTOR_H
#include <Arduino.h>

class Motor {
public:
    // Kurucu fonksiyondan kanal parametreleri çıkarıldı
    Motor(uint8_t pin1, uint8_t pin2, volatile long* counter, volatile int* dirFlag);
    
    void begin();
    void setTarget(long targetSteps);
    void update();
    void stop();
    bool isMoving();

private:
    uint8_t _pin1, _pin2;
    volatile long* _counter;
    volatile int* _dirFlag;
    
    long _target;
    bool _moving;
    
    const int MIN_PWM = 130;  
    const int TOLERANCE = 0;  

    void drive(int speed);
};

#endif