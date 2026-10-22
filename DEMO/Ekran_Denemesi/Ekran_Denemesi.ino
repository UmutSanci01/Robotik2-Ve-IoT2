#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

const int touchPin = 4;

// =====================================================
// TOUCH STATE
// =====================================================
bool lastState = false;

unsigned long pressStart = 0;
bool longPress = false;

int tapCount = 0;
unsigned long lastTapTime = 0;

bool neutralMode = false;
bool scaredMode = false;
bool angryMode = false;

unsigned long neutralStart = 0;
unsigned long scaredStart = 0;
unsigned long angryStart = 0;

// =====================================================
// ANİMASYON
// =====================================================
unsigned long lastBlink = 0;
bool blink = false;

float breath = 0;

// 👇 millis touch kontrolü için eklendi
unsigned long lastTouchRead = 0;

// =====================================================
// 🎀 HELLO KITTY TARZI FİYONK
// =====================================================
void drawBow(int cx, int cy, float breathOffset) {

  int bx = cx + 36;
  int by = cy - 24 + breathOffset;

  display.fillCircle(bx - 7, by, 4, WHITE);
  display.fillCircle(bx - 4, by - 3, 3, WHITE);
  display.fillCircle(bx - 4, by + 3, 3, WHITE);

  display.fillTriangle(bx - 10, by,
                       bx - 3, by - 6,
                       bx - 3, by + 6, WHITE);

  display.fillCircle(bx + 7, by, 4, WHITE);
  display.fillCircle(bx + 4, by - 3, 3, WHITE);
  display.fillCircle(bx + 4, by + 3, 3, WHITE);

  display.fillTriangle(bx + 10, by,
                       bx + 3, by - 6,
                       bx + 3, by + 6, WHITE);

  display.fillCircle(bx, by, 2, WHITE);
  display.fillCircle(bx, by, 1, BLACK);
}

// =====================================================
// 😍 HAPPY FACE
// =====================================================
void drawHappy(bool blinkState, int offset) {

  display.clearDisplay();

  float breathOffset = sin(breath) * 1.5;

  display.drawRoundRect(10, 5 + breathOffset, 108, 54, 14, WHITE);

  int cx = 64;
  int cy = 32;

  drawBow(cx, cy, breathOffset);

  if (blinkState) {
    display.drawLine(30, 26 + breathOffset, 50, 26 + breathOffset, WHITE);
    display.drawLine(78, 26 + breathOffset, 98, 26 + breathOffset, WHITE);
  } else {
    display.fillCircle(40 + offset, 24 + breathOffset, 8, WHITE);
    display.fillCircle(88 + offset, 24 + breathOffset, 8, WHITE);

    display.fillCircle(38 + offset, 22 + breathOffset, 2, BLACK);
    display.fillCircle(86 + offset, 22 + breathOffset, 2, BLACK);
  }

  display.drawLine(42, 44 + breathOffset, 50, 48 + breathOffset, WHITE);
  display.drawLine(50, 48 + breathOffset, 64, 50 + breathOffset, WHITE);
  display.drawLine(64, 50 + breathOffset, 78, 48 + breathOffset, WHITE);
  display.drawLine(78, 48 + breathOffset, 86, 44 + breathOffset, WHITE);

  display.display();
}

// =====================================================
// 😐 NEUTRAL
// =====================================================
void drawNeutral() {

  display.clearDisplay();

  display.drawRoundRect(10, 5, 108, 54, 10, WHITE);

  drawBow(64, 32, 0);

  display.fillCircle(38, 24, 7, WHITE);
  display.fillCircle(90, 24, 7, WHITE);

  display.drawLine(45, 44, 83, 44, WHITE);

  display.display();
}

// =====================================================
// 😨 SCARED
// =====================================================
void drawScared() {

  display.clearDisplay();

  display.drawRoundRect(10, 5, 108, 54, 10, WHITE);

  drawBow(64, 32, 0);

  display.fillCircle(38, 24, 5, WHITE);
  display.fillCircle(90, 24, 5, WHITE);

  display.drawCircle(64, 45, 6, WHITE);

  display.display();
}

// =====================================================
// 😠 ANGRY
// =====================================================
void drawAngry(int shake) {

  display.clearDisplay();

  display.drawRoundRect(10 + shake, 5, 108, 54, 10, WHITE);

  drawBow(64 + shake, 32, 0);

  display.drawLine(28 + shake, 18, 48 + shake, 10, WHITE);
  display.drawLine(80 + shake, 10, 100 + shake, 18, WHITE);

  display.fillCircle(38 + shake, 25, 7, WHITE);
  display.fillCircle(90 + shake, 25, 7, WHITE);

  display.drawLine(42 + shake, 50, 86 + shake, 50, WHITE);

  display.display();
}

// =====================================================
// SETUP
// =====================================================
void setup() {

  pinMode(touchPin, INPUT);

  // I2C iletişimini başlat ve hızı 4 katına (400 kHz) çıkar
  Wire.begin(); 
  Wire.setClock(400000); 

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
}

// =====================================================
// LOOP
// =====================================================
void loop() {

  breath += 0.05;

  // ✅ millis tabanlı stabil touch okuma
  bool state = lastState;

  if (millis() - lastTouchRead > 20) {
    state = digitalRead(touchPin) == HIGH;
    lastTouchRead = millis();
  }

  if (state && !lastState) {
    pressStart = millis();
    longPress = false;
  }

  if (state && (millis() - pressStart > 1200)) {
    longPress = true;
    angryMode = true;
    angryStart = millis();
  }

  if (!state && lastState) {

    if (!longPress) {
      tapCount++;
      lastTapTime = millis();
    }
  }

  lastState = state;

  if (angryMode) {
    if (millis() - angryStart > 1000)
      angryMode = false;

    drawAngry(random(-2, 3));
    return;
  }

  if (tapCount > 0 && (millis() - lastTapTime > 600)) {

    if (tapCount == 1) {
      neutralMode = true;
      neutralStart = millis();
    }

    if (tapCount == 2) {
      scaredMode = true;
      scaredStart = millis();
    }

    tapCount = 0;
  }

  if (neutralMode && (millis() - neutralStart > 1000))
    neutralMode = false;

  if (scaredMode && (millis() - scaredStart > 1000))
    scaredMode = false;

  if (neutralMode) {
    drawNeutral();
    return;
  }

  if (scaredMode) {
    drawScared();
    return;
  }

  if (millis() - lastBlink > random(2000, 5000)) {
    blink = true;
    lastBlink = millis();
  }

  if (blink && (millis() - lastBlink > 120)) {
    blink = false;
  }

  drawHappy(blink, 0);
}