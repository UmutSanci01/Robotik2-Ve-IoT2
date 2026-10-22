#include "RobotCore.h"
#include "Face.h"

// =================================================================
#define IS_BROKER false
#define ROBOT_ID 3    // LİDER İÇİ 1, ASKERLER İÇİN 2 veya 3 YAP!
#define WIFI_KANAL 1  
// =================================================================

const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/";

RobotCore robot;
TaskHandle_t TaskInternet;

void internetGorevi(void * parameter) {
    vTaskDelay(3000 / portTICK_PERIOD_MS); 
    
    // YENİ: ID bilgisini de çekirdeğe yolluyoruz
    robot.bulutBaslat(WIFI_SSID, WIFI_PASS, FIREBASE_URL, IS_BROKER, WIFI_KANAL, ROBOT_ID);
    
    for(;;) {
        robot.internetDongusu(); 
        vTaskDelay(30 / portTICK_PERIOD_MS);
    }
}

void setup() {
    Serial.begin(115200);
    robot.begin(); 
    faceBegin();

    xTaskCreatePinnedToCore(internetGorevi, "Internet_Islemi", 10000, NULL, 1, &TaskInternet, 0);
}

void loop() {
    robot.run(); 
    
    static unsigned long lastFaceDraw = 0;
    bool hareketVar = robot.motorlarCalisiyor();
    int ekranGecikmesi = hareketVar ? 100 : 15; 

    if (millis() - lastFaceDraw > ekranGecikmesi) {
        faceUpdate(hareketVar); 
        lastFaceDraw = millis();
    }
    vTaskDelay(1 / portTICK_PERIOD_MS); 
}