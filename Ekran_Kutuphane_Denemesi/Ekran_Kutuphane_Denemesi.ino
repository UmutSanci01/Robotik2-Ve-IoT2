#include "ekran.h"
#include "internet.h"

const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://iot-database-bc400-default-rtdb.firebaseio.com/"; 

EkranManager robotYuz(4); 
InternetManager bulutSistemi(WIFI_SSID, WIFI_PASS, FIREBASE_URL);

unsigned long su_an, en_son = 0;

void setup() {
  Serial.begin(115200);

  bulutSistemi.init();
  robotYuz.init();
}

void loop() {
  su_an = millis();

  robotYuz.loop();
  bulutSistemi.loop();

  if (su_an - en_son > 5000)
  {
    int anlikDurum = robotYuz.getAnimasyonId();

    bool basarili = bulutSistemi.veriGonder("robot/durum", "animasyon_id", anlikDurum);

    if (basarili) {
      Serial.print("Buluta Gonderildi! Animasyon ID : ");
      Serial.println(anlikDurum);
    }

    en_son = su_an;
  }
}