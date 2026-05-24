#ifndef EKRAN_MANAGER_H
#define EKRAN_MANAGER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

class EkranManager {
  private:
    // OLED Ekran Nesnesi
    Adafruit_SSD1306 display;
    int touchPin;

    // Dokunmatik Sensör Değişkenleri
    bool lastState;
    unsigned long pressStart;
    bool longPress;
    int tapCount;
    unsigned long lastTapTime;
    unsigned long lastTouchRead;

    // Animasyon Durum Değişkenleri
    bool neutralMode;
    bool scaredMode;
    bool angryMode;
    unsigned long neutralStart;
    unsigned long scaredStart;
    unsigned long angryStart;
    unsigned long lastBlink;
    bool blink;
    float breath;

    // Çizim Fonksiyonları (Sadece sınıfın içinden çağrılabilir)
    void drawBow(int cx, int cy, float breathOffset);
    void drawHappy(bool blinkState, int offset);
    void drawNeutral();
    void drawScared();
    void drawAngry(int shake);

  public:
    // Yapıcı Metot (Pin numarasını alır)
    EkranManager(int t_pin);
    
    // Kurulum ve Ana Döngü
    void init();
    void loop();

    // Firebase için anlık durumu veren fonksiyon
    int getAnimasyonId(); 
};

#endif