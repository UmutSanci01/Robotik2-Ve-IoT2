#include <ESP32Servo.h>

Servo kafaServo, kafaServo2;  // Servomuzu tanımlıyoruz
int servoPin = 13; // Turuncu kabloyu bağladığımız pin
int servoPin2 = 25;

int ultrasonPinEcho = 33;
int ultrasonPinTrig = 32;

long bekleme1, bekleme2;
long guvenli_mesafe;

void setup() {
  Serial.begin(115200);
  
  // ESP32'nin PWM timer'larını tahsis ediyoruz (Gürültüsüz dönüş için şart)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  // SG90 servolar standart 50Hz frekansla çalışır
  kafaServo.setPeriodHertz(50); 
  kafaServo2.setPeriodHertz(50);

  // Pini tanımla ve SG90'ın min/max mikrosaniye (pulse) değerlerini gir
  // Standart kütüphaneler genelde 1000-2000 kullanır ama SG90 tam 180 derece için 500-2400 ister
  kafaServo.attach(servoPin, 500, 2400);
  kafaServo2.attach(servoPin2, 500, 2400);
  kafaServo.write(0);
  kafaServo2.write(0);
  delay(3);
  Serial.println("Servo Testi Basliyor!");

  pinMode(ultrasonPinEcho, INPUT);
  pinMode(ultrasonPinTrig, OUTPUT);
}

int aci = 0, aci2 = 0;
unsigned long en_son = 0, en_son2 = 0;
unsigned long gecen = 0;


int triglendi_mi = 0;
unsigned long trig_en_son = 0;
unsigned long gecen_mikro = 0;
unsigned long duration = 0;
int distance = 0;


unsigned long en_son_ping = 0;

void loop() {
  gecen = millis();

  // SENSÖR OKUMA: Her 100 milisaniyede bir ping at!
  if (gecen - en_son_ping >= 100) {
    
    // 10 Mikrosaniyelik tetikleme (Bunun için sistemi bölmeye gerek yok, çok kısadır)
    digitalWrite(ultrasonPinTrig, LOW);
    delayMicroseconds(2);
    digitalWrite(ultrasonPinTrig, HIGH);
    delayMicroseconds(10);
    digitalWrite(ultrasonPinTrig, LOW);

    // KAHRAMAN KOD: pulseIn'e 30.000 mikrosaniye (30ms) Timeout ekledik!
    // Eğer ses 30ms içinde (yaklaşık 5 metre mesafe) dönmezse, kitlemeyi bırakıp 0 döndürür.
    duration = pulseIn(ultrasonPinEcho, HIGH, 30000); 

    if (duration == 0) {
        Serial.println("Mesafe: Menzil Disi veya Baglanti Hatasi!");
    } else {
        distance = duration * 0.034 / 2;
        Serial.print("Mesafe: ");
        Serial.print(distance);
        Serial.println(" cm");
    }    
    
    en_son_ping = gecen; // Ping sayacını güncelle

    guvenli_mesafe = constrain(distance, 5, 50);
    bekleme1 = map(guvenli_mesafe, 5, 50, 1000, 50);
    bekleme2 = map(guvenli_mesafe, 5, 50, 50, 1000);
  }

  // 1. Servo (500 ms)
  if (gecen - en_son >= bekleme1) {
    kafaServo.write(aci);
    if (aci % 180 == 0 && aci != 0) aci = 0; // Ufak bir sıfırlama düzeltmesi
    else aci += 10;
    en_son = gecen;
  }

  // 2. Servo (300 ms)
  if (gecen - en_son2 >= bekleme2) {
    kafaServo2.write(aci2);
    if (aci2 % 180 == 0 && aci2 != 0) aci2 = 0;
    else aci2 += 10;
    en_son2 = gecen;
  }
}