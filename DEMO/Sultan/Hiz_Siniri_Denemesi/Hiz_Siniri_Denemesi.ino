#include "RobotCore.h"
#include "Face.h"

// --- WIFI VE FIREBASE BILGILERI ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/";

RobotCore robot;

void setup() {
    Serial.begin(115200);

    // Once robot: Wire (I2C 17/5), MPU, motorlar, WiFi/Firebase
    robot.begin(WIFI_SSID, WIFI_PASS, FIREBASE_URL);

    // Sonra yuz: ayni I2C bus uzerinden OLED + buzzer + touch + LDR
    faceBegin();
}

void loop() {
    robot.run();                              // Motor kontrolu, MPU, Firebase
    faceUpdate(robot.motorlarCalisiyor());    // Motor calisirken heyecanli surat, uyumaz
}
