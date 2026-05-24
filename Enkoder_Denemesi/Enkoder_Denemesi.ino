// --- MOTOR PİNLERİ ---
const int IN1 = 21;
const int IN2 = 22;

// --- ENKODER PİNİ ---
const int enkoderOut = 4; // OUT pinini buraya bağladık

// Kesme içerisinde değişeceği için RAM'de özel tutulan (volatile) değişken
volatile long enkoderSayaci = 0;

unsigned long sonMotorZamani = 0;
bool motorDonuyorMu = false;

// Debounce için son okuma zamanını hafızada tutacağımız değişken
volatile unsigned long sonKesmeZamani = 0; 
const int debounceSuresi = 15;

// Donanımsal Kesme (ISR) Fonksiyonu
// Çentik her geçişinde donanım mikrosaniyeliğine buraya girip sayacı artırır
void IRAM_ATTR enkoderOkuma() {
unsigned long suAnkiZaman = millis();
  // Eğer son okumanın üzerinden 5 milisaniyeden FAZLA zaman geçtiyse bunu gerçek bir tık kabul et
  if (suAnkiZaman - sonKesmeZamani > debounceSuresi) {
    enkoderSayaci++;
    sonKesmeZamani = suAnkiZaman; // Zaman damgasını güncelle
  }
}

void setup() {
  Serial.begin(115200);
  
  pinMode(IN1, OUTPUT); 
  pinMode(IN2, OUTPUT);
  
  // Enkoder pinini gürültü çekmemesi için PULLUP ile başlatıyoruz
  pinMode(enkoderOut, INPUT_PULLUP);
  
  // Enkoder pini RISING (0'dan 1'e çıkarken) tetiklensin
  attachInterrupt(digitalPinToInterrupt(enkoderOut), enkoderOkuma, RISING);
  
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  
  Serial.println("--- Motor ve Enkoder Testi Hazir ---");
}

void loop() {
  unssigned long suAn = millis();

  // 1. MOTOR KONTROL BLOK (Her 2 saniyede bir çalış/dur)
  if (suAn - sonMotorZamani >= 2000) {
    motorDonuyorMu = !motorDonuyorMu;
    
    
    if (motorDonuyorMu) {
      digitalWrite(IN1, HIGH);
      digitalWrite(IN2, LOW);
      Serial.println("Motor: CALISIYOR");
    } else {
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, LOW);
      Serial.println("Motor: DURDU");
      
      // Motor durduğunda o ana kadar sayılan toplam tık sayısını yazdır
      Serial.print("Toplam Tik Sayisi: ");
      Serial.println(enkoderSayaci);
    }
    sonMotorZamani = suAn;
  }
}