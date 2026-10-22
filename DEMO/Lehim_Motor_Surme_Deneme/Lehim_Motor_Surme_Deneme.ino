// Motor 1 (Sol) Pin Tanımlamaları
const int IN1 = 26;
const int IN2 = 27;

// Motor 2 (Sağ) Pin Tanımlamaları
const int IN3 = 33;
const int IN4 = 32;

void setup() {
  // Serial Monitor'ü başlat (Hata ayıklama ve takibi için)
  Serial.begin(115200);
  
  // Pinleri ÇIKIŞ (OUTPUT) olarak ayarla
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Başlangıçta tüm motorları durdur (LOW, LOW)
  motorlariDurdur();
  Serial.println("Sistem Başlatıldı. Motor testine geçiliyor...");
  delay(2000);
}

void loop() {
  // 1. ADIM: İLERİ (IN1:1, IN2:0 | IN3:1, IN4:0)
  Serial.println("Tablo Testi 1: İLERİ (HIGH, LOW)");
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(3000); // 3 saniye bekle

  // 2. ADIM: DUR (IN1:0, IN2:0 | IN3:0, IN4:0)
  Serial.println("Tablo Testi 2: DUR (LOW, LOW)");
  motorlariDurdur();
  delay(2000); // 2 saniye bekle

  // 3. ADIM: GERİ (IN1:0, IN2:1 | IN3:0, IN4:1)
  Serial.println("Tablo Testi 3: GERİ (LOW, HIGH)");
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  delay(3000); // 3 saniye bekle

  // 4. ADIM: FREN/DUR (IN1:1, IN2:1 | IN3:1, IN4:1)
  Serial.println("Tablo Testi 4: FREN (HIGH, HIGH)");
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
  delay(2000); // 2 saniye bekle
}

// Tekrar eden kodları önlemek için durdurma fonksiyonu
void motorlariDurdur() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}