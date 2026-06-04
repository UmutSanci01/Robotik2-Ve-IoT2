#include "RobotMemory.h"

void RobotMemory::begin() {
    prefs.begin("robot_hafiza", false);
}
float RobotMemory::getYonKayma() { return prefs.getFloat("kayma_yon", 10.0); }
void RobotMemory::setYonKayma(float deger) { prefs.putFloat("kayma_yon", deger); }

float RobotMemory::getMesafeKayma() { return prefs.getFloat("kayma_mesafe", 5.0); }
void RobotMemory::setMesafeKayma(float deger) { prefs.putFloat("kayma_mesafe", deger); }

float RobotMemory::getVerimCarpan() { return prefs.getFloat("verim_carpan", 1.0); }
void RobotMemory::setVerimCarpan(float deger) { prefs.putFloat("verim_carpan", deger); }

// YENİ EKLENENLER
int RobotMemory::getMotorBaslamaPWM() { return prefs.getInt("baslama_pwm", 100); } // Fabrika varsayılanı 100
void RobotMemory::setMotorBaslamaPWM(int deger) { prefs.putInt("baslama_pwm", deger); }