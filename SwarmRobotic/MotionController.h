#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "Motor.h"
#include <Arduino.h>

class MotionController {
  private:
    Motor& leftMotor;
    Motor& rightMotor;
    int baseMinPwm;
    float efficiencyFactor;

    float currentLeftPwm;
    float currentRightPwm;
    float maxAcceleration;
    unsigned long lastTime;

  public:
    MotionController(Motor& leftMotorRef, Motor& rightMotorRef, int minPwm);
    void begin();
    void setEfficiencyFactor(float factor);
    void setDynamicMinPwm(int pwm);
    void stop();
    void moveStraight(int baseSpeed, int correction);
    void turnInPlace(int turnSpeed, bool turnRight);
    void moveStraightRaw(int rawSpeed);

    // Backward-compatible aliases for the previous Turkish names.
    void setVerimCarpan(float factor) { setEfficiencyFactor(factor); }
    void setDinamikMinPWM(int pwm) { setDynamicMinPwm(pwm); }
    void dur() { stop(); }
    void duzGit(int baseSpeed, int correction) { moveStraight(baseSpeed, correction); }
    void noktadaDon(int turnSpeed, bool turnRight) { turnInPlace(turnSpeed, turnRight); }
    void duzGitHam(int rawSpeed) { moveStraightRaw(rawSpeed); }
};

#endif