const int ledSensorPin = 32;

// Zamanlayıcılar
unsigned long sonSensorZamani = 0;
int sensorDurumu = 0; 
const int sarjSuresi = 20;   
const int desarjSuresi = 10; 

// Filtre Değişkenleri
int ardisikYuksekSayaci = 0; // Yüksek değerin kaç kez üst üste geldiğini sayar
const int esikDegeri = 310;   // Senin belirlediğin filtre sınırı
const int gerekenTekrar = 3;  // Bir değerin "gerçek" sayılması için gereken tekrar sayısı

int sonStabilisik = 0; // Filtreden geçmiş, tertemiz veri

void setup() {
  Serial.begin(115200);
  pinMode(ledSensorPin, INPUT);
  sonSensorZamani = millis();
}

void loop() {
  unsigned long suAn = millis();

  // 1. AŞAMA: ŞARJ VE OKUMA
  if (sensorDurumu == 0) {
    if (suAn - sonSensorZamani >= sarjSuresi) {
      
      int hamOkuma = analogRead(ledSensorPin);

      // --- AKILLI FİLTRE BAŞLIYOR ---
      if (hamOkuma > esikDegeri) {
        ardisikYuksekSayaci++; // Eşik üstü değer geldi, sayacı artır
      } else {
        ardisikYuksekSayaci = 0; // Eşik altı (sıfır/parazit) geldi, sayacı sıfırla
      }

      // Eğer ard arda 3 kez (gerekenTekrar) yüksek gelirse, bu gerçektir
      if (ardisikYuksekSayaci >= gerekenTekrar) {
        sonStabilisik = hamOkuma;
      } else {
        // Araya bir kez bile 310 altı girerse veya henüz 3 tekrar olmadıysa 0 bas
        sonStabilisik = 0;
      }
      // --- AKILLI FİLTRE BİTTİ ---

      // Test için temiz veriyi basalım
      Serial.print("Ham: "); Serial.print(hamOkuma);
      Serial.print(" | Filtreli: "); Serial.println(sonStabilisik);

      pinMode(ledSensorPin, OUTPUT);
      digitalWrite(ledSensorPin, LOW);
      sensorDurumu = 1;
      sonSensorZamani = suAn;
    }
  }
  
  // 2. AŞAMA: DEŞARJ
  else if (sensorDurumu == 1) {
    if (suAn - sonSensorZamani >= desarjSuresi) {
      pinMode(ledSensorPin, INPUT);
      sensorDurumu = 0;
      sonSensorZamani = suAn;
    }
  }
}