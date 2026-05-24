#include "internet.h"

const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
// Firebase veritabanı URL'nin sonundaki / (slash) işaretine dikkat et!
String FIREBASE_URL = "https://iot-database-bc400-default-rtdb.firebaseio.com/"; 

InternetManager bulutSistemi(WIFI_SSID, WIFI_PASS, FIREBASE_URL);

unsigned long en_son = 0;
int animasyonId = 0;
int enkoder_sayac = 0;

int dokunmatik_pin = 4;
int dokunmatik_sayac = 0;

void IRAM_ATTR butonTetigi() {
  dokunmatik_sayac++;
}

void setup() {
  Serial.begin(115200);
  bulutSistemi.init();

  pinMode(dokunmatik_pin, INPUT);
  attachInterrupt(digitalPinToInterrupt(dokunmatik_pin), butonTetigi, RISING);
}

void loop() {
  unsigned long suAn = millis();
  
  bulutSistemi.loop();

  if (suAn - en_son > 5000) {
    bool basarili = bulutSistemi.veriGonder("robot/durum", "animasyon_id", animasyonId);
    bool basarili_enkoder = bulutSistemi.veriGonder("robot/durum", "enkoder_sayac", enkoder_sayac);
    bool basarili_dokunmatik = bulutSistemi.veriGonder("robot/durum", "dokunmatik_sayac", dokunmatik_sayac);

    if (basarili) {
      Serial.print("Buluta Gonderildi! Animasyon ID : ");
      Serial.println(animasyonId);
    }
    if (basarili_enkoder) {
      Serial.print("Buluta Gonderildi! enkoder sayac : ");
      Serial.println(enkoder_sayac);
    }
    if (basarili_dokunmatik) {
      Serial.print("Buluta Gonderildi! dokunmatik : ");
      Serial.println(dokunmatik_sayac);
    }
    
    enkoder_sayac++;
    animasyonId++;
    if(animasyonId > 3) animasyonId = 0; 
    if(enkoder_sayac > 19) enkoder_sayac = 0;
    if(dokunmatik_sayac > 20) dokunmatik_sayac = 0;

    en_son = suAn;
  }

  // Ekran kodlari ...

  // Motor kodlari ...
}