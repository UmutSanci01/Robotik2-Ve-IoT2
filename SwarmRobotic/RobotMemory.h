#ifndef ROBOT_MEMORY_H
#define ROBOT_MEMORY_H

#include <Preferences.h>

class RobotMemory {
  private:
    Preferences prefs;
  public:
    void begin();
    float getYawDrift();
    void setYawDrift(float value);
    float getDistanceDrift();
    void setDistanceDrift(float value);
    float getEfficiencyFactor();
    void setEfficiencyFactor(float value);
    
    int getMotorStartPwm();
    void setMotorStartPwm(int value);

    // Backward-compatible aliases for older Turkish names.
    float getYonKayma() { return getYawDrift(); }
    void setYonKayma(float value) { setYawDrift(value); }
    float getMesafeKayma() { return getDistanceDrift(); }
    void setMesafeKayma(float value) { setDistanceDrift(value); }
    float getVerimCarpan() { return getEfficiencyFactor(); }
    void setVerimCarpan(float value) { setEfficiencyFactor(value); }
    int getMotorBaslamaPWM() { return getMotorStartPwm(); }
    void setMotorBaslamaPWM(int value) { setMotorStartPwm(value); }
};

#endif