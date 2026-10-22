#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <Arduino.h>

class Odometry {
  private:
    int leftPin;
    int rightPin;
  public:
    Odometry(int leftPinNumber, int rightPinNumber);
    void begin(void (*leftIsr)(), void (*rightIsr)());
    void reset();
    long getLeftSteps();
    long getRightSteps();
    long getAverageStep();
    float getAverageDistanceCm();

    // Backward-compatible aliases for the previous Turkish names.
    void sifirla() { reset(); }
    long getSolAdim() { return getLeftSteps(); }
    long getSagAdim() { return getRightSteps(); }
    long getOrtalamaAdim() { return getAverageStep(); }
    float getOrtalamaMesafeCM() { return getAverageDistanceCm(); }
};

#endif