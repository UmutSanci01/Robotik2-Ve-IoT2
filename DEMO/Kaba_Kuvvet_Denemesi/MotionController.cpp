#include "MotionController.h"

MotionController::MotionController(Motor& lMotor, Motor& rMotor, int minPWM) 
    : leftMotor(lMotor), rightMotor(rMotor), baseMinPWM(minPWM), verimCarpan(1.0) {
    currentLeftPWM = 0;
    currentRightPWM = 0;
    maxIvme = 0.6; // 170 PWM'e çıkması yaklaşık 280 milisaniye sürecek. (Yumuşacık!)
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
    leftMotor.setMinPWM(pwm);
    rightMotor.setMinPWM(pwm);
}

void MotionController::dur() {
    // Robot durduğunda anlık güçleri sıfırlıyoruz ki bir sonraki kalkışta yine rampayı kullansın
    currentLeftPWM = 0;
    currentRightPWM = 0;
    leftMotor.stop();
    rightMotor.stop();
    lastTime = millis(); 
}

void MotionController::duzGit(int baseSpeed, int correction) {
    int targetLeft = baseSpeed + correction;
    int targetRight = (int)((baseSpeed - correction) * verimCarpan);

    // --- RAMPA (SLEW RATE) ALGORİTMASI ---
    unsigned long now = millis();
    float dt = now - lastTime;
    lastTime = now;
    if (dt > 50) dt = 1; // Uzun beklemelerden sonra sıçramayı önle

    float step = maxIvme * dt;

    if (currentLeftPWM < targetLeft) currentLeftPWM = min(currentLeftPWM + step, (float)targetLeft);
    else if (currentLeftPWM > targetLeft) currentLeftPWM = max(currentLeftPWM - step, (float)targetLeft);

    if (currentRightPWM < targetRight) currentRightPWM = min(currentRightPWM + step, (float)targetRight);
    else if (currentRightPWM > targetRight) currentRightPWM = max(currentRightPWM - step, (float)targetRight);

    leftMotor.runContinuous((int)currentLeftPWM);
    rightMotor.runContinuous((int)currentRightPWM);
}

void MotionController::noktadaDon(int turnSpeed, bool sagaDon) {
    int targetLeft = sagaDon ? turnSpeed : -turnSpeed;
    int targetRight = sagaDon ? -(int)(turnSpeed * verimCarpan) : (int)(turnSpeed * verimCarpan);

    // --- DÖNÜŞ İÇİN DE AYNI RAMPA GEÇERLİ ---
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

void MotionController::duzGitHam(int rawSpeed) {
    leftMotor.runContinuous(rawSpeed);
    rightMotor.runContinuous(rawSpeed);
}