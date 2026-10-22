#include "MotionController.h"

MotionController::MotionController(Motor& lMotor, Motor& rMotor, int minPWM) 
    : leftMotor(lMotor), rightMotor(rMotor), baseMinPWM(minPWM), verimCarpan(1.0) {
    currentLeftPWM = 0;
    currentRightPWM = 0;
    maxIvme = 0.6; 
    lastTime = 0;
}

void MotionController::begin() {
    leftMotor.begin();
    rightMotor.begin();
    leftMotor.setMinPWM(baseMinPWM);
    rightMotor.setMinPWM(baseMinPWM);
    lastTime = millis();
}

void MotionController::setVerimCarpan(float carpan) { verimCarpan = carpan; }

void MotionController::setDinamikMinPWM(int pwm) {
    baseMinPWM = pwm;
    leftMotor.setMinPWM(pwm);
    rightMotor.setMinPWM(pwm);
}

void MotionController::dur() {
    currentLeftPWM = 0;
    currentRightPWM = 0;
    leftMotor.stop();
    rightMotor.stop();
    lastTime = millis(); 
}

void MotionController::duzGit(int baseSpeed, int correction) {
    // Düz giderken verim çarpanı KULLANILIR
    int targetLeft = baseSpeed + correction;
    int targetRight = (int)((baseSpeed - correction) * verimCarpan);

    // Düz giderken rampa (yumuşak kalkış) KULLANILIR
    unsigned long now = millis();
    float dt = now - lastTime;
    lastTime = now;
    if (dt > 50) dt = 1; 

    float step = maxIvme * dt;

    if (currentLeftPWM < targetLeft) currentLeftPWM = min(currentLeftPWM + step, (float)targetLeft);
    else if (currentLeftPWM > targetLeft) currentLeftPWM = max(currentLeftPWM - step, (float)targetLeft);

    if (currentRightPWM < targetRight) currentRightPWM = min(currentRightPWM + step, (float)targetRight);
    else if (currentRightPWM > targetRight) currentRightPWM = max(currentRightPWM - step, (float)targetRight);

    leftMotor.runContinuous((int)currentLeftPWM);
    rightMotor.runContinuous((int)currentRightPWM);
}

void MotionController::noktadaDon(int turnSpeed, bool sagaDon) {
    // DİKKAT: Dönüşlerde verim çarpanı ASLA KULLANILMAZ! (İkisine de eşit güç)
    int targetLeft = sagaDon ? turnSpeed : -turnSpeed;
    int targetRight = sagaDon ? -turnSpeed : turnSpeed;

    // DİKKAT: Dönüşlerde rampa (Slew Rate) YOK! Motor anında tepki verir.
    currentLeftPWM = targetLeft;
    currentRightPWM = targetRight;

    leftMotor.runContinuous(targetLeft);
    rightMotor.runContinuous(targetRight);
}

void MotionController::duzGitHam(int rawSpeed) {
    leftMotor.runContinuous(rawSpeed);
    rightMotor.runContinuous(rawSpeed);
}