#include "Odometry.h"

extern volatile long leftCount;
extern volatile long rightCount;
const float STEPS_PER_CM = 1.068; // 68mm çap ve 20 delik için (RISING modunda tam turda 20 sayar)

Odometry::Odometry(int leftPinNumber, int rightPinNumber) {
    leftPin = leftPinNumber;
    rightPin = rightPinNumber;
}

void Odometry::begin(void (*leftIsr)(), void (*rightIsr)()) {
    pinMode(leftPin, INPUT_PULLUP);
    pinMode(rightPin, INPUT_PULLUP);
    // ÇİFT SAYMA PROBLEMİ ÇÖZÜMÜ: CHANGE yerine RISING yapıldı!
    attachInterrupt(digitalPinToInterrupt(leftPin), leftIsr, RISING);
    attachInterrupt(digitalPinToInterrupt(rightPin), rightIsr, RISING);
}

void Odometry::reset() {
    leftCount = 0;
    rightCount = 0;
}

long Odometry::getLeftSteps() { return abs(leftCount); }
long Odometry::getRightSteps() { return abs(rightCount); }
long Odometry::getAverageStep() { return (abs(leftCount) + abs(rightCount)) / 2; }
float Odometry::getAverageDistanceCm() { return getAverageStep() * STEPS_PER_CM; }