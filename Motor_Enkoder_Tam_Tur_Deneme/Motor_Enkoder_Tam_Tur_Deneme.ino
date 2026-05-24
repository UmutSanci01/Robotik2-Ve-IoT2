// --- MOTOR PİNLERİ ---
const int IN1 = 21;
const int IN2 = 22;

// --- ENKODER PİNİ ---
const int enkoderOut = 4; 

// ISR içinde değiştiği için RAM'de kilitli tutulan değişkenler
volatile long enkoderSayaci = 0;
volatile unsigned long sonKesmeZamani = 0; 
const unsigned long debounceSuresi = 1000; // 3 ms hassas filtre

// KÖR ENKODER İÇİN YÖN ÇARPANI (1 = İleri, -1 = Geri)
// Bu değişken sonsuz döngüye (runaway) girmemizi engeller
volatile int donusYonu = 1; 

// --- PID DEĞİŞKENLERİ ---
long hedefSayac = 0; 

// Motorun tepkisine göre kalibre edilen PID çarpanları
float Kp = 6.0;   // Oransal (Uzaklığa göre gaz verme)
float Kd = 2.5;   // Türev (Frenleme - Kaymayı ve titremeyi önler)
float Ki = 0.0;   // İntegral (Konum kontrolünde genelde sıfır bırakılır)

float oncekiHata = 0;
float toplamHata = 0;

// PID Döngü Zamanlayıcısı
unsigned long sonPidZamani = 0;
const int pidAraligi = 10; // Her 10 ms'de bir hesapla

// --- DOKUNMATİK SENSÖR ---
const int TOUCH_PIN = 27;
const int TOUCH_THRESHOLD = 850; // ESP32 dokunulunca değer düşer
bool dokunulduMu = false;
unsigned long sonDokunmaZamani = 0; 
const unsigned long dokunmaKalkanSuresi = 1000; // 1000 ms (1 saniye) bekleme süresi

// Donanımsal Kesme (ISR) Fonksiyonu
void IRAM_ATTR enkoderOkuma() {
  unsigned long suAnkiZaman = micros(); 
  if (suAnkiZaman - sonKesmeZamani > debounceSuresi) {
    enkoderSayaci += donusYonu; // Motora verdiğimiz yöne göre sayacı artır veya azalt
    sonKesmeZamani = suAnkiZaman; 
  }
}

void setup() {
  Serial.begin(115200);
  
  pinMode(IN1, OUTPUT); 
  pinMode(IN2, OUTPUT);
  pinMode(enkoderOut, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(enkoderOut), enkoderOkuma, RISING);
  
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW);
  
  Serial.println("--- Otonom Formasyon Sistemi Hazir ---");
}

void loop() {
  unsigned long suAn = millis();
  
// 1. DOKUNMATİK SENSÖR KONTROLÜ
  int touchDegeri = touchRead(TOUCH_PIN);
  
  // EĞER dokunulduysa VE 1 saniyelik kalkan süresi dolduysa
  if (touchDegeri < TOUCH_THRESHOLD && (suAn - sonDokunmaZamani > dokunmaKalkanSuresi)) {
    
    // Güvenli okuma için kesmeleri çok kısa süreliğine durduruyoruz

    
    // 1 Tam Tur = 40 Adım
    // Sadece hedefin üzerine tam 40 ekle:
    hedefSayac += 40; 
    dokunulduMu = true;
    
    // Kalkan süresini o anki zamanla güncelle (sayacı sıfırla)
    sonDokunmaZamani = suAn; 
    
    Serial.print("Broker Emri Alindi! Yeni Hedef: ");
    Serial.println(hedefSayac);
  }
  // Parmağını çektiğinde yeniden tetiklenmeye hazır hale getir
  else if (touchDegeri > TOUCH_THRESHOLD + 10) {
    dokunulduMu = false;
  }

  // 2. PID HESAPLAMASI VE MOTOR SÜRÜŞÜ (Her 10ms'de bir)
  if (suAn - sonPidZamani >= pidAraligi) {
    
    // Mevcut konumu güvenli şekilde al
    noInterrupts();
    long anlikSayac = enkoderSayaci;
    interrupts();

    // Hata (Error) Hesaplama: Hedefe ne kadar uzağız?
    long hata = hedefSayac - anlikSayac;

    // PID Formülü
    float P = Kp * hata;
    toplamHata += hata;
    float I = Ki * toplamHata;
    float D = Kd * (hata - oncekiHata);
    
    float motorGucu = P + I + D;
    oncekiHata = hata;

    // Motor gücünü PWM (Hız) sınırlarına (0-255) çevirme
    int pwmDegeri = abs((int)motorGucu);
    if (pwmDegeri > 255) pwmDegeri = 255;
    
    // Hata tam SIFIR ise motoru durdur. (Tolerans YOK)
    if (hata == 0) {
      pwmDegeri = 0;
    } 
    // Hata 1 veya 2 adım bile olsa, dönmeye yetecek MINIMUM gücü ver ki işaret tam otursun
    else if (pwmDegeri > 0 && pwmDegeri < 50) {
      pwmDegeri = 35; // (Eğer işaretin etrafında çok sert sekip titrerse bu değeri 40 veya 35 yap)
    }

    // Yön Kararı ve Motora Güç Verme (Hız Kontrolü)
    if (hata > 0) {
      // Hedef ileride, gaza bas
      donusYonu = 1; // Enkoder ARTMALI
      analogWrite(IN1, pwmDegeri);
      analogWrite(IN2, 0);
    } 
    else if (hata < 0) {
      // Hedefi geçmişiz (Overshoot), hızla geri vites yap
      donusYonu = -1; // Enkoder AZALMALI (Geri dönüyoruz)
      analogWrite(IN1, 0);
      analogWrite(IN2, pwmDegeri);
    } 
    else {
      // Tam hedefteyiz, motoru durdur
      donusYonu = 1; // Dururken varsayılan
      analogWrite(IN1, 0);
      analogWrite(IN2, 0);
    }

    sonPidZamani = suAn;
  }
}