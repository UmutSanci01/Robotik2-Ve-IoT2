#include "Odometry.h"

extern volatile long leftCount;
extern volatile long rightCount;
const float ADIM_BASINA_CM = 1.068; // 68mm çap ve 20 delik için (RISING modunda tam turda 20 sayar)

Odometry::Odometry(int lPin, int rPin) {
    leftPin = lPin;
    rightPin = rPin;
}

void Odometry::begin(void (*leftISR)(), void (*rightISR)()) {
    pinMode(leftPin, INPUT_PULLUP);
    pinMode(rightPin, INPUT_PULLUP);
    // ÇİFT SAYMA PROBLEMİ ÇÖZÜMÜ: CHANGE yerine RISING yapıldı!
    attachInterrupt(digitalPinToInterrupt(leftPin), leftISR, RISING);
    attachInterrupt(digitalPinToInterrupt(rightPin), rightISR, RISING);
}

void Odometry::sifirla() {
    leftCount = 0;
    rightCount = 0;
}

long Odometry::getSolAdim() { return abs(leftCount); }
long Odometry::getSagAdim() { return abs(rightCount); }
long Odometry::getOrtalamaAdim() { return (abs(leftCount) + abs(rightCount)) / 2; }
float Odometry::getOrtalamaMesafeCM() { return getOrtalamaAdim() * ADIM_BASINA_CM; }