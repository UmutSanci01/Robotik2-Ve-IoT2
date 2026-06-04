#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "Motor.h"
#include <Arduino.h>

class MotionController {
  private:
    Motor& leftMotor;
    Motor& rightMotor;
    int baseMinPWM;
    float verimCarpan;
    
    // --- YENİ: RAMPA DEĞİŞKENLERİ ---
    float currentLeftPWM;
    float currentRightPWM;
    float maxIvme; // Her milisaniyede PWM artış/azalış miktarı
    unsigned long lastTime;

  public:
    MotionController(Motor& lMotor, Motor& rMotor, int minPWM);
    void begin();
    void setVerimCarpan(float carpan);
    void setDinamikMinPWM(int pwm);
    void dur();
    void duzGit(int baseSpeed, int correction);
    void noktadaDon(int turnSpeed, bool sagaDon);
    void duzGitHam(int rawSpeed);
};

#endif