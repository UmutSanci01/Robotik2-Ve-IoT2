#include "MotionController.h"

MotionController::MotionController(Motor& leftMotorRef, Motor& rightMotorRef, int minPwm)
    : leftMotor(leftMotorRef), rightMotor(rightMotorRef), baseMinPwm(minPwm), efficiencyFactor(1.0) {
    currentLeftPwm = 0;
    currentRightPwm = 0;
    maxAcceleration = 0.6;
    lastTime = 0;
}

void MotionController::begin() {
    leftMotor.begin();
    rightMotor.begin();
    leftMotor.setMinPWM(baseMinPwm);
    rightMotor.setMinPWM(baseMinPwm);
    lastTime = millis();
}

void MotionController::setEfficiencyFactor(float factor) { efficiencyFactor = factor; }

void MotionController::setDynamicMinPwm(int pwm) {
    leftMotor.setMinPWM(pwm);
    rightMotor.setMinPWM(pwm);
}

void MotionController::stop() {
    currentLeftPwm = 0;
    currentRightPwm = 0;
    leftMotor.stop();
    rightMotor.stop();
    lastTime = millis();
}

void MotionController::moveStraight(int baseSpeed, int correction) {
    int targetLeft = baseSpeed + correction;
    int targetRight = (int)((baseSpeed - correction) * efficiencyFactor);

    unsigned long now = millis();
    float dt = now - lastTime;
    lastTime = now;
    if (dt > 50) dt = 1;

    float step = maxAcceleration * dt;

    if (currentLeftPwm < targetLeft) currentLeftPwm = min(currentLeftPwm + step, (float)targetLeft);
    else if (currentLeftPwm > targetLeft) currentLeftPwm = max(currentLeftPwm - step, (float)targetLeft);

    if (currentRightPwm < targetRight) currentRightPwm = min(currentRightPwm + step, (float)targetRight);
    else if (currentRightPwm > targetRight) currentRightPwm = max(currentRightPwm - step, (float)targetRight);

    leftMotor.runContinuous((int)currentLeftPwm);
    rightMotor.runContinuous((int)currentRightPwm);
}

void MotionController::turnInPlace(int turnSpeed, bool turnRight) {
    int targetLeft = turnRight ? turnSpeed : -turnSpeed;
    int targetRight = turnRight ? -(int)(turnSpeed * efficiencyFactor) : (int)(turnSpeed * efficiencyFactor);

    unsigned long now = millis();
    float dt = now - lastTime;
    lastTime = now;
    if (dt > 50) dt = 1;

    float step = maxAcceleration * dt;

    if (currentLeftPwm < targetLeft) currentLeftPwm = min(currentLeftPwm + step, (float)targetLeft);
    else if (currentLeftPwm > targetLeft) currentLeftPwm = max(currentLeftPwm - step, (float)targetLeft);

    if (currentRightPwm < targetRight) currentRightPwm = min(currentRightPwm + step, (float)targetRight);
    else if (currentRightPwm > targetRight) currentRightPwm = max(currentRightPwm - step, (float)targetRight);

    leftMotor.runContinuous((int)currentLeftPwm);
    rightMotor.runContinuous((int)currentRightPwm);
}

void MotionController::moveStraightRaw(int rawSpeed) {
    leftMotor.runContinuous(rawSpeed);
    rightMotor.runContinuous(rawSpeed);
}