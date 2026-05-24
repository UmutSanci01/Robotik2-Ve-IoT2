#include <ESP32Servo.h>

Servo kafaServo, kafaServo2;  // Servomuzu tanımlıyoruz
int servoPin = 13; // Turuncu kabloyu bağladığımız pin
int servoPin2 = 25;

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
}

int aci = 0, aci2 = 0;
unsigned long en_son = 0, en_son2 = 0;
unsigned long gecen = 0;

void loop() {
  gecen = millis();
  if (gecen - en_son >= 500)
  {
    kafaServo.write(aci);
    if (aci % 180 == 0) aci = 0;
    aci += 10;
    en_son = gecen;
  }

  if (gecen - en_son2 >= 300)
  {
    kafaServo2.write(aci2);
    if (aci2 % 180 == 0) aci2 = 0;
    aci2 += 10;
    en_son2 = gecen;
  }

  // Sola doğru tarama (0'dan 180 dereceye)
  /*
  for (int aci = 0; aci <= 180; aci += 1) { 
    kafaServo.write(aci);
    delay(15); // Dişlilerin fiziksel olarak o açıya gelmesi için gereken ufak süre
  }
  
  delay(1000); // Uçta 1 saniye bekle
  
  // Sağa doğru tarama (180'den 0 dereceye)
  for (int aci = 180; aci >= 0; aci -= 1) { 
    kafaServo.write(aci);
    delay(15);
  }
  
  delay(1000); // Diğer uçta 1 saniye bekle
  */
}