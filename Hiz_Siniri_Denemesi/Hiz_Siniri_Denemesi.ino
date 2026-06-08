#include "RobotCore.h"
#include "Face.h"

// --- WIFI VE FIREBASE BILGILERI ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/";

RobotCore robot;
TaskHandle_t TaskInternet;

void internetGorevi(void * parameter) {
    
    // KORUMA HAMLESİ: OLED, MPU ve sistemin ilk kalkış akımları (Inrush) 
    // bitene kadar Wi-Fi radyosunun uyanmasını 3 saniye erteliyoruz!
    vTaskDelay(3000 / portTICK_PERIOD_MS); 

    // 3 saniye sonra ortalık sakinleşince Wi-Fi'yi devreye al
    robot.bulutBaslat(WIFI_SSID, WIFI_PASS, FIREBASE_URL); 

    for(;;) {
        robot.internetDongusu(); 
        vTaskDelay(30 / portTICK_PERIOD_MS); // Arka plan Watchdog temizliği
    }
}

void setup() {
    Serial.begin(115200);

    // 1. Önce Mekanik Sistemleri ve Ekranı Ayağa Kaldır
    robot.begin(); 
    faceBegin();

    // 2. İnternet İşini Çekirdek 0'a Devret (10000 Stack Ayırdık)
    xTaskCreatePinnedToCore(
        internetGorevi,     
        "Internet_Islemi",  
        10000,              
        NULL,               
        1,                  
        &TaskInternet,      
        0                   // ÇEKİRDEK 0!
    );
}

// ÇEKİRDEK 1 (Ana Arduino Döngüsü - Sadece Hareket ve Görsel)
void loop() {
    robot.run();                         // 50Hz Mekanik Döngü
    faceUpdate(robot.motorlarCalisiyor()); // Yağ gibi akan pürüzsüz animasyonlar
    
    vTaskDelay(1 / portTICK_PERIOD_MS);  // Çekirdek 1 Watchdog rahatlatma
}