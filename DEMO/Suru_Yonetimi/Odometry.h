#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <Arduino.h>

class Odometry {
  private:
    int leftPin;
    int rightPin;
  public:
    Odometry(int lPin, int rPin);
    void begin(void (*leftISR)(), void (*rightISR)());
    void sifirla();
    long getSolAdim();
    long getSagAdim();
    long getOrtalamaAdim();
    float getOrtalamaMesafeCM();
};

#endif