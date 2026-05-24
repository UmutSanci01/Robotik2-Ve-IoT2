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

// Her iki motor için nesneler (encoder için iki pin veriliyor)
Motor left(L_IN1, L_IN2, L_PWM, L_ENC_A, L_ENC_B);
Motor right(R_IN1, R_IN2, R_PWM, R_ENC_A, R_ENC_B);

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

    lastCmdMs = millis();
}

void loop() {
    // update() sık çağrılmalı
    left.update();
    right.update();

    // Zamanlayıcı: eğer iki motor meşgul değilse, her 2s'de bir eşzamanlı 20 adım komutu ver
    if (millis() - lastCmdMs >= CMD_INTERVAL) {
        if (!left.isBusy() && !right.isBusy()) {
            // 20 adım = 1 tur (20 delikli optik enkoder, tek kenar)
            left.setTargetSteps(20);
            right.setTargetSteps(20);
            Serial.println("Başlat: her iki motora 20 adım (1 tur)");
        } else {
            Serial.println("Motorlar meşgul, sonraki döngüde yeniden denenecek");
        }
        lastCmdMs = millis();
    }
}