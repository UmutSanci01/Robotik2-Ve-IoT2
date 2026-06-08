#include "Motor.h"

// --- SAHTE ENKODER DEĞİŞKENLERİ ---
// Motor.cpp sınıfı constructorda mecburen pointer beklediği için, 
// enkoder kullanmasak bile bu değişkenleri tanımlamak zorundayız.
volatile long leftCount = 0; volatile int leftDir = 0;
volatile long rightCount = 0; volatile int rightDir = 0;

// --- MOTOR NESNELERİ ---
// Pinleri kendi bağlantılarına göre (19,18 ve 25,26) ayarlıyoruz.
// Eğer testte biri ters dönerse, buradaki pinlerin yerini değiştir (Örn: 18, 19 yap).
Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);

void setup() {
    Serial.begin(115200);
    
    // Motor pinlerini (ledc) başlat
    leftMotorObj.begin();
    rightMotorObj.begin();

    // Min PWM kısıtlamasının teste mani olmaması için sınırları dibe çekiyoruz
    leftMotorObj.setMinPWM(10);
    rightMotorObj.setMinPWM(10);

    Serial.println("--- MOTOR TESTİ BAŞLIYOR ---");
    delay(2000);
}

void loop() {
    // 1. AŞAMA: İKİSİ DE TAM GÜÇ İLERİ
    Serial.println("GÖREV: İleri!");
    leftMotorObj.runContinuous(200);
    rightMotorObj.runContinuous(200);
    delay(2000);

    // 2. AŞAMA: ANİ FREN
    Serial.println("GÖREV: Dur!");
    leftMotorObj.stop();
    rightMotorObj.stop();
    delay(1000);

    // 3. AŞAMA: İKİSİ DE TAM GÜÇ GERİ
    Serial.println("GÖREV: Geri!");
    leftMotorObj.runContinuous(-200);
    rightMotorObj.runContinuous(-200);
    delay(2000);

    // 4. AŞAMA: ANİ FREN
    Serial.println("GÖREV: Dur!");
    leftMotorObj.stop();
    rightMotorObj.stop();
    delay(1000);
}