#include <esp_now.h>
#include <WiFi.h>

// YENİ VERSİYON (V3.x) İÇİN GÜNCELLENMİŞ FONKSİYON
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  // Gelen veriyi tutmak için bir dizi oluştur (+1 karakter boşluğu ile)
  char message[len + 1];
  
  // Gelen baytları karakter dizisine kopyala
  memcpy(message, incomingData, len);
  
  // Metnin sonunu işaretle (Ekranda garip semboller çıkmasını önler)
  message[len] = '\0'; 
  
  // Veriyi terminale yazdır
  Serial.print("Gelen Veri: ");
  Serial.println(message);
}

void setup() {
  Serial.begin(115200);
  
  // Wi-Fi'yi Station modunda başlat
  WiFi.mode(WIFI_STA);

  // ESP-NOW başlat
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW baslatilamadi!");
    return;
  }
  
  // Veri geldiğinde 'OnDataRecv' isimli fonksiyonu çalıştır
  esp_now_register_recv_cb(OnDataRecv);
  
  Serial.println("Alici hazir, veri bekleniyor...");
}

void loop() {
  // Alıcı taraf arka planda sürekli dinleme yaptığı için loop içi boş kalır.
}