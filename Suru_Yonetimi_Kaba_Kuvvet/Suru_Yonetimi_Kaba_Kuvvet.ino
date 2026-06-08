#include "RobotCore.h"
#include "Face.h"

// =================================================================
// --- ROL SEÇİM ŞALTERİ (TEK DOKUNUŞLA LİDER/ASKER DEĞİŞİMİ) ---
// Lider robot için true, Asker robotlar için false yapıp yükle!
#define IS_BROKER true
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
    robot.run(); // 1. ÖNCELİK: Mekanik refleksler ve Sensör Okuması
    
    static unsigned long lastFaceDraw = 0;
    bool hareketVar = robot.motorlarCalisiyor();

    // Eğer motorlar çalışıyorsa (kritik an), ekranı sadece 100ms'de bir yenile!
    // Böylece işlemcinin %90'ı I2C üzerinden sadece MPU'ya ve açıya odaklanır.
    // Motorlar duruyorken ekran yine yağ gibi akmaya devam eder.
    int ekranGecikmesi = hareketVar ? 100 : 15; 

    if (millis() - lastFaceDraw > ekranGecikmesi) {
        faceUpdate(hareketVar); 
        lastFaceDraw = millis();
    }
    
    vTaskDelay(1 / portTICK_PERIOD_MS); 
}