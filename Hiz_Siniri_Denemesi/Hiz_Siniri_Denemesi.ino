#include "RobotCore.h"

// --- WİFİ VE FİREBASE BİLGİLERİ ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/"; 

RobotCore robot;

void setup() {ğ
    Serial.begin(115200);

    robot.begin(WIFI_SSID, WIFI_PASS, FIREBASE_URL);
}

void loop() {
    robot.run();
}