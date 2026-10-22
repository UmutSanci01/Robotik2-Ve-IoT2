const int touchPin = 4; // D4 pini (GPIO 4)
volatile bool butonBasildi = false;

// Kesme (Interrupt) Fonksiyonumuz
// Parmağını dokundurduğun o ilk mikrosaniyede burası çalışır
void IRAM_ATTR butonTetigi() {
  butonBasildi = true;
}

void setup() {
  Serial.begin(115200);
  
  // Sahte 3.3V cikisi olusturuldu
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);

  // Sensör pinini giriş olarak ayarlıyoruz
  pinMode(touchPin, INPUT);
  
  // Kesmeyi (Interrupt) pinimize bağlıyoruz. 
  // RISING: Sinyal 0'dan 1'e (LOW'dan HIGH'a) çıktığı an tetikle demektir.
  attachInterrupt(digitalPinToInterrupt(touchPin), butonTetigi, RISING);
  
  Serial.println("--- Sistem Baslatildi ---");
  Serial.println("Dokunmatik Sensor (TTP223B) Bekleniyor...");
}

void loop() {
  // Eger kesme fonksiyonu bayragi kaldirdiysa
  if (butonBasildi) {
    Serial.print("TETIKLENDI! Zaman damgasi: ");
    Serial.print(millis());
    Serial.println(" ms");
    
    // İslem bitti, bayragi bir sonraki dokunmaya kadar indir
    butonBasildi = false; 
  }
  
  // loop() dongusu burada islemciyi kilitlemeden bos bos (milyonlarca kez)
  // donmeye devam ediyor. Ta ki sen butona dokunana kadar!
}