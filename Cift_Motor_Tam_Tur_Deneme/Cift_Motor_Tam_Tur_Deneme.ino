#include "Motor.h"

volatile long leftCount = 0;
volatile int leftDir = 0;

volatile long rightCount = 0;
volatile int rightDir = 0;

const int LEFT_ENC_PIN = 23;
const int RIGHT_ENC_PIN = 34;
const unsigned long DEBOUNCE_DELAY = 2000; 

Motor leftMotor(21, 22, &leftCount, &leftDir);
Motor rightMotor(19, 18, &rightCount, &rightDir);

// Ana programın takip ettiği mutlak hedef (görsel takip için)
long target = 0; 

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    unsigned long now = micros();
    if (now - lastMicros > DEBOUNCE_DELAY) {
        leftCount += leftDir;
        lastMicros = now;
    }
}

void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    unsigned long now = micros();
    if (now - lastMicros > DEBOUNCE_DELAY) {
        rightCount += rightDir;
        lastMicros = now;
    }
}

void setup() {
    Serial.begin(115200);

    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightISR, CHANGE);

    leftMotor.begin();
    rightMotor.begin();

    Serial.println("Sistem basliyor... 2 saniye bekleme.");
    delay(2000); 

    // İlk hedefimizi ekliyoruz
    Serial.println("Sol ve Sag tekerlek 1 tur donduruluyor!");
    
    // Sınıf mimarisi üzerine ekleyerek çalıştığı için komut olarak hep 40 gönderiyoruz
    target += 40;
    leftMotor.setTarget(40); 
    rightMotor.setTarget(40);
}

void loop() {
    leftMotor.update();
    rightMotor.update();

    // 1 SANİYE TAKİBİ İÇİN ZAMANLAYICI
    static unsigned long lastStopTime = millis();

    // Motorların ikisi de durmuşsa (isMoving false ise)
    if (!leftMotor.isMoving() && !rightMotor.isMoving()) {
        
        // Durduktan sonra tam 1 saniye (1000 ms) geçmesini bekle
        if (millis() - lastStopTime >= 1000) {
            
            // Motorlara bulundukları yerden 40 adım daha atmalarını söylüyoruz
            target += 40;
            leftMotor.setTarget(40);
            rightMotor.setTarget(40);
            
            lastStopTime = millis(); // Kronometreyi sıfırla
            
            Serial.printf("\n--- 1 Saniye Doldu! Yeni Toplam Hedef: %ld ---\n", target);
        }
    } else {
        // Motorlar hareket halindeyken kronometreyi sürekli güncelleriz.
        // Böylece 1 saniyelik bekleme süresi, sadece motorlar tamamen durduğunda saymaya başlar.
        lastStopTime = millis();
    }

    // YAZDIRMA DÖNGÜSÜ
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 500) {
        Serial.printf("Sol Enkoder: %ld | Sag Enkoder: %ld | Toplam Hedef: %ld\n", leftCount, rightCount, target);
        lastPrint = millis();
    }
}