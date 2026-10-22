#ifndef MOTOR_H
#define MOTOR_H
#include <Arduino.h>

class Motor {
public:
    Motor(uint8_t pin1, uint8_t pin2, volatile long* counter, volatile int* dirFlag);
    
    void begin();
    void setTarget(long targetSteps);
    void update(int speedOffset = 0); 
    
    // Artık sadece tek bir hız parametresi alıyor
    void runContinuous(int speed);

    void stop();
    bool isMoving();
    void setMinPWM(int minPWM);

private:
    uint8_t _pin1, _pin2;
    volatile long* _counter;
    volatile int* _dirFlag;
    
    long _target;
    bool _moving;
    int _minPWM;  
    
    const int TOLERANCE = 0;  

    void drive(int speed);
};

#endif