#ifndef ROBOT_MEMORY_H
#define ROBOT_MEMORY_H

#include <Preferences.h>

class RobotMemory {
  private:
    Preferences prefs;
  public:
    void begin();
    float getYonKayma();
    void setYonKayma(float deger);
    float getMesafeKayma();
    void setMesafeKayma(float deger);
    float getVerimCarpan();
    void setVerimCarpan(float deger);
};

#endif