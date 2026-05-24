#include <Arduino.h>
#include "Motor.h"

// --- PIN TANIMLARI - kendi donanımınıza göre düzenleyin ---
// Sol motor
#define L_IN1 16
#define L_IN2 17
#define L_PWM 18
#define L_ENC_A 23
#define L_ENC_B 4 // dummy / second channel (adjust to your wiring)

// Sağ motor
#define R_IN1 19
#define R_IN2 21
#define R_PWM 22
#define R_ENC_A 32
#define R_ENC_B 4 // dummy / second channel (adjust to your wiring)

const int LEFT_ENC_PIN = 23;
const int RIGHT_ENC_PIN = 32;
const unsigned long DEBOUNCE_DELAY = 2000; 

unsigned long lastCmdMs = 0;
const unsigned long CMD_INTERVAL = 2000UL; // 2 saniyede bir

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("Başlatılıyor...");

    left.begin();
    right.begin();

    // Minimum PWM değeri mekanik stall'ı önlemek için 140 ve üzeri olmalı
    left.setMinPWM(140);
    right.setMinPWM(140);

    leftMotor.begin();
    rightMotor.begin();

    Serial.println("Sistem basliyor... 2 saniye bekleme.");
    delay(2000); 

    // İlk hedefimizi ekliyoruz
    Serial.println("Sol ve Sag tekerlek 1 tur donduruluyor!");
    
    // Sınıf mimarisi üzerine ekleyerek çalıştığı için komut olarak hep 40 gönderiyoruz
    leftMotor.setTarget(20); 
    rightMotor.setTarget(20);
}

void loop() {
    // update() sık çağrılmalı
    left.update();
    right.update();

    // 1 SANİYE TAKİBİ İÇİN ZAMANLAYICI
    static unsigned long lastStopTime = millis();

    // Motorların ikisi de durmuşsa (isMoving false ise)
    if (!leftMotor.isMoving() && !rightMotor.isMoving()) {
        
        // Durduktan sonra tam 1 saniye (1000 ms) geçmesini bekle
        if (millis() - lastStopTime >= 1000) {
            
            // Motorlara bulundukları yerden 40 adım daha atmalarını söylüyoruz
            leftMotor.setTarget(20);
            rightMotor.setTarget(20);
            
            lastStopTime = millis(); // Kronometreyi sıfırla
            
            Serial.printf("\n--- 1 Saniye Doldu! Yeni Toplam Hedef: %ld ---\n", target);
        }
        lastCmdMs = millis();
    }
}