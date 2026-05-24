#include <ESP32Servo.h>

Servo kafaServo;  
Servo kafaServo2; 
int servoPin = 13; 
int servoPin2 = 25;

void setup() {
  Serial.begin(115200);
  
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  kafaServo.setPeriodHertz(50); 
  kafaServo2.setPeriodHertz(50);
  
  kafaServo.attach(servoPin, 500, 2400);
  kafaServo2.attach(servoPin2, 500, 2400);
  
  // Motorları başlangıçta sıfıra çekelim
  kafaServo.write(0);
  kafaServo2.write(0);
  Serial.println("Basliyor... (Motorlar sifirlandi)");
  
  // Sadece testin başladığını anlaman için baştaki kurulum süresi (delay izninle)
  delay(1000); 
  Serial.println("Test Basladi!");
}

void loop() {
  Serial.println("Birinci motor donuyor...");
  
  // 1. FOR DÖNGÜSÜ: Sadece 1. Motor
  for (int i = 0; i <= 180; i++) { 
    kafaServo.write(i);
    
    // delay() veya millis() olmadığı için motorun fiziksel olarak 
    // dönmeye vakti olsun diye işlemciye boş yere sayı saydırıyoruz.
    // 'volatile' kelimesi önemlidir, yoksa derleyici bu boş döngüyü gereksiz sanıp siler.
    delay(300);
  }

  Serial.println("Birinci motor bitti, Ikinci motor donuyor...");
  
  // 2. FOR DÖNGÜSÜ: 1. döngü tamamen bitmeden bu satıra asla geçemez.
  for (int j = 0; j <= 180; j++) { 
    kafaServo2.write(j);
    
    // Yine motorun dönmesine vakit tanımak için zaman öldürücü boş döngü
    delay(500);
  }

  Serial.println("Iki motor da 180'e ulasti. Test bitti.");
  
  kafaServo.write(0);
  kafaServo2.write(0);
  delay(1000);
}