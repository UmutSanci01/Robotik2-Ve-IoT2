#include "RobotCore.h"
#include "Face.h"

// =================================================================
// --- ROL SEÇİM ŞALTERİ (TEK DOKUNUŞLA LİDER/ASKER DEĞİŞİMİ) ---
// Lider robot için true, Asker robotlar için false yapıp yükle!
#define IS_BROKER false
#define WIFI_KANAL 1 // Tüm sürünün buluşacağı frekans kanalı (Modeminin kanalı)
// =================================================================

const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/";

RobotCore robot;
TaskHandle_t TaskInternet;

void internetGorevi(void * parameter) {
    vTaskDelay(3000 / portTICK_PERIOD_MS); 
    
    // YENİ: Rol ve Kanal bilgisini çekirdeğe yolluyoruz
    robot.bulutBaslat(WIFI_SSID, WIFI_PASS, FIREBASE_URL, IS_BROKER, WIFI_KANAL);
    
    for(;;) {
        robot.internetDongusu(); 
        vTaskDelay(30 / portTICK_PERIOD_MS);
    }
}

void setup() {
    Serial.begin(115200);
    robot.begin(); 
    faceBegin();

    xTaskCreatePinnedToCore(
        internetGorevi, "Internet_Islemi", 10000, NULL, 1, &TaskInternet, 0
    );
}

void loop() {
    robot.run();
    faceUpdate(robot.motorlarCalisiyor()); 
    vTaskDelay(1 / portTICK_PERIOD_MS);
}