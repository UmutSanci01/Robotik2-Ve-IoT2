#include <esp_now.h>
#include <WiFi.h>

// FF:FF:FF:FF:FF:FF adresi "Ortamdaki tüm cihazlara (Broadcast) gönder" anlamına gelir.
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void setup() {
  Serial.begin(115200);
  
  // Wi-Fi'yi Station modunda başlat
  WiFi.mode(WIFI_STA);

  // ESP-NOW başlat
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW baslatilamadi!");
    return;
  }

  // Alıcı cihazı eşleştirme listesine ekle
  esp_now_peer_info_t peerInfo;
  
  // Yeni kütüphanelerde belleği temizlemek hatayı önler
  memset(&peerInfo, 0, sizeof(peerInfo)); 

  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  
  // İŞTE EKSİK OLAN VE HATAYA SEBEP OLAN YENİ SATIR:
  peerInfo.ifidx = WIFI_IF_STA; 
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Alici eklenemedi!");
    return;
  }
}

void loop() {
  // Gönderilecek metin
  const char* message = "Merhaba ESP32-2!";
  
  // Mesajı yolla
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)message, strlen(message) + 1);
   
  if (result == ESP_OK) {
    Serial.println("Mesaj basariyla gonderildi!");
  } else {
    Serial.println("Gonderim hatasi!");
  }
  
  delay(2000); // 2 saniye bekle
}