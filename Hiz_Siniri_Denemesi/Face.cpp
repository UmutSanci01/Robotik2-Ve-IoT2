#include "Face.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ================= EKRAN =================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

static Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ================= BUZZER =================
static const int buzzerPin = 12;
static int lastPlayedExpression = -1;

// ================= GECIKMESIZ SES MOTORU =================
static int activeSoundEffect = -1;
static int soundStep = 0;
static unsigned long soundTimer = 0;
static bool bootSoundPlayed = false;

// ================= TOUCH & LDR =================
static const int touchPin = 4;
static const int ldrPin = 34;
static const int lightSleepThreshold = 200; // Uyku sınırı (İyice karanlık olmalı)
static const int lightWakeThreshold = 450;  // Uyanma sınırı (Net aydınlık olmalı)
static bool wasSleeping = false;
static bool wakingUp = false;
static unsigned long wakeUpStart = 0;

// ================= TOUCH STATE =================
static bool lastState = false;
static unsigned long pressStart = 0;
static bool longPress = false;
static int tapCount = 0;
static unsigned long lastTapTime = 0;

// ================= MODES =================
static bool neutralMode = false;
static bool angryMode = false;
static bool laughMode = false;
static bool coolMode = false;
static bool loveMode = false;
static bool shockedMode = false;
static bool sadMode = false;
static bool scaredMode = false;
static bool sleepMode = false;
static bool lazyMode = false;
static bool ceEeeMode = false;

// ================= TIMERS =================
static unsigned long neutralStart = 0, angryStart = 0, laughStart = 0, coolStart = 0;
static unsigned long loveStart = 0, shockedStart = 0, sadStart = 0, scaredStart = 0;

static unsigned long lastInteraction = 0;
static unsigned long lastBlink = 0;
static bool blink = false;
static float breath = 0;
static unsigned long lastTouchRead = 0;

// ================= LERP DEGISKENLERI =================
static float targetLeftEyeX = 40.0,   currentLeftEyeX = 40.0;
static float targetRightEyeX = 88.0,  currentRightEyeX = 88.0;
static float targetEyeR = 8.0,        currentEyeR = 8.0;
static float targetLeftPupilX = 0.0,  currentLeftPupilX = 0.0;
static float targetRightPupilX = 0.0, currentRightPupilX = 0.0;

static float targetEyebrowY = 16.0,   currentEyebrowY = 16.0;
static float targetEyebrowStyle = 0.0, currentEyebrowStyle = 0.0;

static float targetMouthWidth = 36.0,  currentMouthWidth = 36.0;
static float targetMouthHeight = 4.0,  currentMouthHeight = 4.0;
static float targetMouthY = 44.0,       currentMouthY = 44.0;

static float myLerp(float start, float end, float amt) {
  return (1.0 - amt) * start + amt * end;
}

static void updateFaceLerp() {
  currentLeftEyeX    = myLerp(currentLeftEyeX,    targetLeftEyeX,    0.15);
  currentRightEyeX   = myLerp(currentRightEyeX,   targetRightEyeX,   0.15);
  currentEyeR        = myLerp(currentEyeR,        targetEyeR,        0.12);
  currentLeftPupilX  = myLerp(currentLeftPupilX,  targetLeftPupilX,  0.15);
  currentRightPupilX = myLerp(currentRightPupilX, targetRightPupilX, 0.15);
  currentEyebrowY    = myLerp(currentEyebrowY,    targetEyebrowY,    0.15);
  currentEyebrowStyle = myLerp(currentEyebrowStyle, targetEyebrowStyle, 0.15);
  currentMouthWidth  = myLerp(currentMouthWidth,  targetMouthWidth,  0.15);
  currentMouthHeight = myLerp(currentMouthHeight, targetMouthHeight, 0.15);
  currentMouthY      = myLerp(currentMouthY,      targetMouthY,      0.15);
}

// ================= YENI: CIZGISIZ TERTEMIZ KRAVAT CIZIMI =================
static void drawTie(int cx, int cy, float offset) {
  int tx = cx;
  int ty = cy + 16 + (int)offset;

  // Kravat Dugumu
  display.fillRect(tx - 3, ty, 7, 4, WHITE);
  
  // Kravat Govdesi
  display.fillTriangle(tx - 2, ty + 4, tx + 2, ty + 4, tx + 4, ty + 12, WHITE);
  display.fillTriangle(tx - 2, ty + 4, tx - 4, ty + 12, tx + 4, ty + 12, WHITE);
  
  // Kravatin Sivri Ucu
  display.fillTriangle(tx - 4, ty + 12, tx + 4, ty + 12, tx, ty + 16, WHITE);
}

// Kas Cizimi
static void drawDynamicEyebrows(float b, int shakeX, int shakeY) {
  int ly = (int)currentEyebrowY + (int)b + shakeY; int lx = shakeX;
  if (currentEyebrowStyle < 0.4) {
    display.drawPixel((int)currentLeftEyeX - 3 + lx, ly, WHITE); display.drawPixel((int)currentLeftEyeX + lx, ly - 1, WHITE); display.drawPixel((int)currentLeftEyeX + 3 + lx, ly, WHITE);
    display.drawPixel((int)currentRightEyeX - 3 + lx, ly, WHITE); display.drawPixel((int)currentRightEyeX + lx, ly - 1, WHITE); display.drawPixel((int)currentRightEyeX + 3 + lx, ly, WHITE);
  } else if (currentEyebrowStyle >= 0.4 && currentEyebrowStyle < 1.5) {
    display.drawLine((int)currentLeftEyeX - 6 + lx, ly + 4, (int)currentLeftEyeX + 4 + lx, ly, WHITE);
    display.drawLine((int)currentRightEyeX - 4 + lx, ly, (int)currentRightEyeX + 6 + lx, ly + 4, WHITE);
  } else if (currentEyebrowStyle >= 1.5 && currentEyebrowStyle < 2.5) {
    display.drawLine((int)currentLeftEyeX - 5 + lx, ly, (int)currentLeftEyeX + 5 + lx, ly + 4, WHITE);
    display.drawLine((int)currentRightEyeX - 5 + lx, ly + 4, (int)currentRightEyeX + 5 + lx, ly, WHITE);
  } else {
    display.drawLine((int)currentLeftEyeX - 5 + lx, ly, (int)currentLeftEyeX + 5 + lx, ly, WHITE);
    display.drawLine((int)currentRightEyeX - 5 + lx, ly, (int)currentRightEyeX + 5 + lx, ly, WHITE);
  }
}

// Ses Kisilmasini Engelleyen Desarj
static void stopToneFix() {
  noTone(buzzerPin);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);
}

static void playToneFix(int freq) {
  stopToneFix();
  tone(buzzerPin, freq);
}

static void playChibiSound(int expressionType) {
  if (expressionType == lastPlayedExpression) return;
  lastPlayedExpression = expressionType;
  activeSoundEffect = expressionType;
  soundStep = 0;
  soundTimer = millis();
}

// Ses Akis Motoru
static void updateSound() {
  unsigned long currentMillis = millis();

  if (!bootSoundPlayed) {
    if (soundStep == 0) { playToneFix(1760); soundTimer = currentMillis; soundStep++; }
    else if (soundStep == 1 && currentMillis - soundTimer >= 100) { playToneFix(2093); soundTimer = currentMillis; soundStep++; }
    else if (soundStep == 2 && currentMillis - soundTimer >= 100) { playToneFix(2637); soundTimer = currentMillis; soundStep++; }
    else if (soundStep == 3 && currentMillis - soundTimer >= 150) { playToneFix(3136); soundTimer = currentMillis; soundStep++; }
    else if (soundStep == 4 && currentMillis - soundTimer >= 200) { stopToneFix(); bootSoundPlayed = true; activeSoundEffect = -1; soundStep = 0; }
    return;
  }

  if (activeSoundEffect == -1) return;

  switch(activeSoundEffect) {
    case 1:
      if (soundStep == 0) { playToneFix(2000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 40) { playToneFix(3000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 80) { stopToneFix(); activeSoundEffect = -1; } break;
    case 2:
      if (soundStep % 2 == 0 && soundStep < 6) { playToneFix(3000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep % 2 == 1 && soundStep < 6 && currentMillis - soundTimer >= 30) { stopToneFix(); soundTimer = currentMillis; soundStep++; }
      else if (soundStep >= 6) { stopToneFix(); activeSoundEffect = -1; } break;
    case 3:
      if (soundStep == 0) { playToneFix(2000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 40) { stopToneFix(); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 20) { playToneFix(2500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 40) { stopToneFix(); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 4 && currentMillis - soundTimer >= 20) { playToneFix(3000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 5 && currentMillis - soundTimer >= 80) { stopToneFix(); activeSoundEffect = -1; } break;
    case 4:
      if (soundStep == 0) { playToneFix(1800); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 40) { playToneFix(1400); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 40) { playToneFix(1000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 60) { stopToneFix(); activeSoundEffect = -1; } break;
    case 5:
      if (soundStep == 0) { playToneFix(3500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 150) { stopToneFix(); activeSoundEffect = -1; } break;
    case 6:
      if (soundStep == 0) { playToneFix(1000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 50) { playToneFix(800); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 60) { stopToneFix(); activeSoundEffect = -1; } break;
    case 7:
      if (soundStep == 0) { playToneFix(3000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 30) { stopToneFix(); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 20) { playToneFix(3500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 80) { stopToneFix(); activeSoundEffect = -1; } break;
    case 8:
      if (soundStep == 0) { playToneFix(2500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 30) { playToneFix(3200); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 30) { playToneFix(4000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 60) { stopToneFix(); activeSoundEffect = -1; } break;
    case 10:
      if (soundStep == 0) { playToneFix(600); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 15) { stopToneFix(); activeSoundEffect = -1; } break;
    case 11:
      if (soundStep == 0) { playToneFix(1000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 30) { playToneFix(1500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 30) { playToneFix(2000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 30) { playToneFix(2500); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 4 && currentMillis - soundTimer >= 50) { stopToneFix(); activeSoundEffect = -1; } break;
    case 12:
      if (soundStep == 0) { playToneFix(2000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 1 && currentMillis - soundTimer >= 80) { stopToneFix(); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 2 && currentMillis - soundTimer >= 40) { playToneFix(3000); soundTimer = currentMillis; soundStep++; }
      else if (soundStep == 3 && currentMillis - soundTimer >= 150) { stopToneFix(); activeSoundEffect = -1; } break;
    default:
      stopToneFix(); activeSoundEffect = -1; break;
  }
}

// Yuz Cizimi
static void renderFace(int expressionType, bool blinkState) {
  display.clearDisplay();
  float b = sin(breath) * 1.5;
  int shakeX = 0; int shakeY = 0;
  if (expressionType == 2) { shakeX = random(-1, 2); shakeY = random(-1, 2); }

  display.drawRoundRect(10 + shakeX, 4 + (int)b + shakeY, 108, 48, 14, WHITE);
  drawTie(64 + shakeX, 32 + shakeY, b);
  updateFaceLerp();
  drawDynamicEyebrows(b, shakeX, shakeY);

  if (bootSoundPlayed) playChibiSound(expressionType);

  if (blinkState && expressionType != 10 && expressionType != 11 && expressionType != 12 && (expressionType == 0 || expressionType == 1 || expressionType == 8)) {
    display.drawLine((int)currentLeftEyeX - 8 + shakeX, 24 + (int)b + shakeY, (int)currentLeftEyeX + 8 + shakeX, 24 + (int)b + shakeY, WHITE);
    display.drawLine((int)currentRightEyeX - 8 + shakeX, 24 + (int)b + shakeY, (int)currentRightEyeX + 8 + shakeX, 24 + (int)b + shakeY, WHITE);
  } else {
    switch(expressionType) {
      case 3:
        display.drawCircle((int)currentLeftEyeX + shakeX, 26 + (int)b + shakeY, (int)currentEyeR, WHITE);
        display.drawCircle((int)currentRightEyeX + shakeX, 26 + (int)b + shakeY, (int)currentEyeR, WHITE);
        display.fillRect((int)currentLeftEyeX - 9 + shakeX, 26 + (int)b + shakeY, 18, 10, BLACK);
        display.fillRect((int)currentRightEyeX - 9 + shakeX, 26 + (int)b + shakeY, 18, 10, BLACK);
        break;
      case 7:
        display.fillRoundRect((int)currentLeftEyeX - 10 + shakeX, 18 + (int)b + shakeY, 20, 12, 4, WHITE);
        display.fillRoundRect((int)currentRightEyeX - 10 + shakeX, 18 + (int)b + shakeY, 20, 12, 4, WHITE);
        display.drawLine((int)currentLeftEyeX + 10 + shakeX, 22 + (int)b + shakeY, (int)currentRightEyeX - 10 + shakeX, 22 + (int)b + shakeY, WHITE);
        break;
      case 8:
        display.fillTriangle((int)currentLeftEyeX - 8 + shakeX, 18 + (int)b + shakeY, (int)currentLeftEyeX + shakeX, 28 + (int)b + shakeY, (int)currentLeftEyeX + 8 + shakeX, 18 + (int)b + shakeY, WHITE);
        display.fillCircle((int)currentLeftEyeX - 4 + shakeX, 18 + (int)b + shakeY, 4, WHITE); display.fillCircle((int)currentLeftEyeX + 4 + shakeX, 18 + (int)b + shakeY, 4, WHITE);
        display.fillTriangle((int)currentRightEyeX - 8 + shakeX, 18 + (int)b + shakeY, (int)currentRightEyeX + shakeX, 28 + (int)b + shakeY, (int)currentRightEyeX + 8 + shakeX, 18 + (int)b + shakeY, WHITE);
        display.fillCircle((int)currentRightEyeX - 4 + shakeX, 18 + (int)b + shakeY, 4, WHITE); display.fillCircle((int)currentRightEyeX + 4 + shakeX, 18 + (int)b + shakeY, 4, WHITE);
        break;
      case 9:
        display.drawLine((int)currentLeftEyeX - 7 + shakeX, 22 + (int)b + shakeY, (int)currentLeftEyeX + 5 + shakeX, 26 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentLeftEyeX + 5 + shakeX, 26 + (int)b + shakeY, (int)currentLeftEyeX - 2 + shakeX, 28 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentRightEyeX + 7 + shakeX, 22 + (int)b + shakeY, (int)currentRightEyeX - 5 + shakeX, 26 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentRightEyeX - 5 + shakeX, 26 + (int)b + shakeY, (int)currentRightEyeX + 2 + shakeX, 28 + (int)b + shakeY, WHITE);
        break;
      case 10:
        display.drawLine((int)currentLeftEyeX - 6 + shakeX, 26 + (int)b + shakeY, (int)currentLeftEyeX + shakeX, 20 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentLeftEyeX + shakeX, 20 + (int)b + shakeY, (int)currentLeftEyeX + 6 + shakeX, 26 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentRightEyeX - 6 + shakeX, 26 + (int)b + shakeY, (int)currentRightEyeX + shakeX, 20 + (int)b + shakeY, WHITE);
        display.drawLine((int)currentRightEyeX + shakeX, 20 + (int)b + shakeY, (int)currentRightEyeX + 6 + shakeX, 26 + (int)b + shakeY, WHITE);
        break;
      case 11:
        display.fillRect((int)currentLeftEyeX - 8 + shakeX, 22 + (int)b + shakeY, 16, (int)currentEyeR, WHITE);
        display.fillRect((int)currentRightEyeX - 8 + shakeX, 22 + (int)b + shakeY, 16, (int)currentEyeR, WHITE);
        break;
      case 12:
        display.fillCircle((int)currentLeftEyeX + shakeX, 24 + (int)b + shakeY, 12, WHITE);
        display.fillCircle((int)currentRightEyeX + shakeX, 24 + (int)b + shakeY, 12, WHITE);
        display.fillCircle((int)currentLeftEyeX + shakeX, 24 + (int)b + shakeY, 3, BLACK);
        display.fillCircle((int)currentRightEyeX + shakeX, 24 + (int)b + shakeY, 3, BLACK);
        break;
      default:
        display.fillCircle((int)currentLeftEyeX + shakeX, 24 + (int)b + shakeY, (int)currentEyeR, WHITE);
        display.fillCircle((int)currentRightEyeX + shakeX, 24 + (int)b + shakeY, (int)currentEyeR, WHITE);
        display.fillCircle((int)currentLeftEyeX + (int)currentLeftPupilX + shakeX, 24 + (int)b + shakeY, 2, BLACK);
        display.fillCircle((int)currentRightEyeX + (int)currentRightPupilX + shakeX, 24 + (int)b + shakeY, 2, BLACK);
        break;
    }
  }

  int drawY = (int)currentMouthY + (int)b + shakeY; int midX = 64 + shakeX; int w = (int)currentMouthWidth; int h = (int)currentMouthHeight;
  switch(expressionType) {
    case 2: { int shakeMouthX = (millis() % 2 == 0) ? random(-2, 1) : random(0, 3); int scaredMidX = midX + shakeMouthX; for(int i = -w/2; i <= w/2; i++) { int waveY = drawY + (int)(sin((i * 0.4 + millis() * 0.08)) * 1.5); display.drawPixel(scaredMidX + i, waveY, WHITE); } } break;
    case 3: display.fillRoundRect(midX - w/2, drawY - h/2, w, h, 3, WHITE); display.drawLine(midX - w/2, drawY - h/2, midX + w/2, drawY - h/2, BLACK); break;
    case 4: display.drawLine(midX - w/2, drawY + h/2, midX, drawY - h/2, WHITE); display.drawLine(midX, drawY - h/2, midX + w/2, drawY + h/2, WHITE); display.fillCircle(24 + shakeX, drawY, 2, WHITE); break;
    case 5: display.drawRoundRect(midX - w/2, drawY - h/2, w, h, 4, WHITE); break;
    case 9: display.drawLine(midX - w/2, drawY, midX - w/4, drawY - 2, WHITE); display.drawLine(midX - w/4, drawY - 2, midX + w/4, drawY + 2, WHITE); display.drawLine(midX + w/4, drawY + 2, midX + w/2, drawY, WHITE); break;
    case 10: display.drawCircle(midX + 2, drawY + 2, 3, WHITE); break;
    case 11: display.drawCircle(midX, drawY, 4, WHITE); break;
    case 12: display.fillRoundRect(midX - 10, drawY - 4, 20, 14, 6, WHITE); break;
    case 1: display.drawCircle(midX, drawY, 3, WHITE); break;
    case 0: case 8: display.drawLine(midX - w/2, drawY - 2, midX - w/4, drawY, WHITE); display.drawLine(midX - w/4, drawY, midX, drawY + 1, WHITE); display.drawLine(midX, drawY + 1, midX + w/4, drawY, WHITE); display.drawLine(midX + w/4, drawY, midX + w/2, drawY - 2, WHITE); break;
    default: display.drawLine(midX - w/2, drawY, midX + w/2, drawY, WHITE); break;
  }
  if (expressionType == 10) { int zOffset = (millis() / 300) % 12; display.setTextSize(1); display.setTextColor(WHITE); display.setCursor(94, 18 - zOffset); display.print("Z"); display.setCursor(104, 12 - zOffset); display.print("z"); display.setCursor(112, 6 - zOffset); display.print("z"); }
  display.display();
}

// ================= PUBLIC API =================
void faceBegin() {
  pinMode(touchPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  analogReadResolution(12);

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();

  soundTimer = millis();
  lastInteraction = millis();
}

void faceUpdate(bool motorlarCalisiyor) {
  updateSound();
  breath += 0.05;
  int lightValue = analogRead(ldrPin);

  // Motor calisiyorsa: uyku/lazy/sersemleme modlarini ezme
  if (motorlarCalisiyor) {
    lastInteraction = millis();
    sleepMode = false;
    wasSleeping = false;
    wakingUp = false;
    ceEeeMode = false;
    lazyMode = false;
    scaredMode = false;
  } else {
    // 1. Ce-Eee Modu Kontrolü
    if (lightValue < lightSleepThreshold && digitalRead(touchPin) == HIGH) {
        ceEeeMode = true;
        sleepMode = false;
    } else {
        ceEeeMode = false;
    }

    // 2. Uyku ve Uyanma Kararı (Ölü Bölge Korumalı)
    if (ceEeeMode) { 
        // Ce-Eee modundayken uykuya geçiş iptal
    } 
    else if (lightValue < lightSleepThreshold) { 
        // Sadece çok karanlıksa uykuya dal
        sleepMode = true; 
        wasSleeping = true; 
        wakingUp = false; 
    } 
    else if (lightValue > lightWakeThreshold) { 
        // Sadece yeterince aydınlıksa uyan
        sleepMode = false; 
        if (wasSleeping) { 
            wakingUp = true; 
            wakeUpStart = millis(); 
            lastInteraction = millis(); 
            wasSleeping = false; 
            currentEyeR = 1.0; 
            currentMouthWidth = 2.0; 
            currentMouthHeight = 2.0; 
        } 
    }

    if (wakingUp && (millis() - wakeUpStart > 1500)) wakingUp = false;
  }

  bool state = lastState;
  if (millis() - lastTouchRead > 20) { state = digitalRead(touchPin); lastTouchRead = millis(); }
  if (state && !lastState) { pressStart = millis(); longPress = false; lastInteraction = millis(); }
  if (state && (millis() - pressStart > 1200) && !motorlarCalisiyor) { longPress = true; scaredMode = true; scaredStart = millis(); }
  if (!state && lastState) { if (millis() - pressStart < 1200) { tapCount++; lastTapTime = millis(); } }
  lastState = state;

  unsigned long inactiveTime = millis() - lastInteraction;
  if (!motorlarCalisiyor && inactiveTime > 10000) lazyMode = true; else if (!motorlarCalisiyor) lazyMode = false;

  int activeExpression = 0;

  if (motorlarCalisiyor) {
      // Heyecanli / mutlu ifade (gulus modu) - robot hareket ederken
      activeExpression = 3;
      targetLeftEyeX = 40.0; targetRightEyeX = 88.0;
      targetEyeR = 7.0;
      targetLeftPupilX = 0.0; targetRightPupilX = 0.0;
      targetEyebrowY = 14.0; targetEyebrowStyle = 0.0;
      targetMouthWidth = 32.0; targetMouthHeight = 8.0; targetMouthY = 44.0;
  } else if (ceEeeMode) {
      activeExpression = 12; targetLeftEyeX = 40.0; targetRightEyeX = 88.0; targetEyeR = 12.0; targetEyebrowY = 12.0; targetEyebrowStyle = 3.0; targetMouthWidth = 14.0; targetMouthHeight = 14.0; targetMouthY = 46.0;
  } else if (sleepMode) {
    activeExpression = 10; targetLeftEyeX = 40.0; targetRightEyeX = 88.0; targetEyeR = 8.0; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 18.0; targetEyebrowStyle = 0.0; targetMouthWidth = 6.0; targetMouthHeight = 6.0; targetMouthY = 44.0;
  } else if (wakingUp) {
    activeExpression = 11; targetLeftEyeX = 40.0; targetRightEyeX = 88.0; targetEyeR = 3.0; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 15.0; targetEyebrowStyle = 3.0; targetMouthWidth = 8.0; targetMouthHeight = 8.0; targetMouthY = 46.0;
  } else if (inactiveTime > 8500 && inactiveTime <= 10000) {
    // Sasi olma (sersemleme) efekti
    targetLeftEyeX = 42.0; targetRightEyeX = 86.0; targetEyeR = 8.0;
    targetLeftPupilX = 5.0; targetRightPupilX = -5.0;
    targetEyebrowY = 16.0; targetEyebrowStyle = 0.0;
    targetMouthWidth = 24.0; targetMouthHeight = 2.0; targetMouthY = 44.0;
  } else if (lazyMode) {
    activeExpression = 9; targetLeftEyeX = 40.0; targetRightEyeX = 88.0; targetEyeR = 8.0; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 17.0; targetEyebrowStyle = 0.0; targetMouthWidth = 20.0; targetMouthHeight = 4.0; targetMouthY = 45.0;
  } else if (scaredMode) {
    if (millis() - scaredStart > 1500) scaredMode = false;
    activeExpression = 2; targetEyeR = 4.5; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 11.0; targetEyebrowStyle = 2.0; targetMouthWidth = 26.0; targetMouthHeight = 4.0; targetMouthY = 44.0;
  } else {
    if (tapCount > 0 && (millis() - lastTapTime > 600)) {
      if (tapCount == 1) { neutralMode = true; neutralStart = millis(); }
      else if (tapCount == 2) { angryMode = true; angryStart = millis(); }
      else if (tapCount == 3) { laughMode = true; laughStart = millis(); }
      else if (tapCount == 4) { coolMode = true; coolStart = millis(); }
      else if (tapCount == 5) { loveMode = true; loveStart = millis(); }
      else if (tapCount == 6) { shockedMode = true; shockedStart = millis(); }
      else if (tapCount >= 7) { sadMode = true; sadStart = millis(); }
      tapCount = 0;
    }
    if (neutralMode && (millis() - neutralStart > 1500)) neutralMode = false;
    if (angryMode && (millis() - angryStart > 1500)) angryMode = false;
    if (laughMode && (millis() - laughStart > 1200)) laughMode = false;
    if (coolMode && (millis() - coolStart > 1500)) coolMode = false;
    if (loveMode && (millis() - loveStart > 1500)) loveMode = false;
    if (shockedMode && (millis() - shockedStart > 1200)) shockedMode = false;
    if (sadMode && (millis() - sadStart > 1500)) sadMode = false;

    if (neutralMode) { activeExpression = 1; targetEyeR = 7.5; targetLeftPupilX = sin(millis() * 0.005) * 4.0; targetRightPupilX = sin(millis() * 0.005) * 4.0; targetEyebrowY = 13.0; targetEyebrowStyle = 3.0; targetMouthWidth = 6.0; targetMouthHeight = 6.0; targetMouthY = 45.0; }
    else if (angryMode) { activeExpression = 6; targetEyeR = 7.0; targetLeftPupilX = 3.0; targetRightPupilX = -3.0; targetEyebrowY = 12.0; targetEyebrowStyle = 1.0; targetMouthWidth = 28.0; targetMouthHeight = 0.0; targetMouthY = 43.0; }
    else if (laughMode) { activeExpression = 3; targetEyeR = 7.0; targetEyebrowY = 14.0; targetEyebrowStyle = 0.0; targetMouthWidth = 32.0; targetMouthHeight = 8.0; targetMouthY = 44.0; }
    else if (coolMode) { activeExpression = 7; targetEyebrowY = 14.0; targetEyebrowStyle = 0.0; targetMouthWidth = 20.0; targetMouthHeight = 2.0; targetMouthY = 43.0; }
    else if (loveMode) { activeExpression = 8; targetEyebrowY = 13.0; targetEyebrowStyle = 0.0; targetMouthWidth = 36.0; targetMouthHeight = 4.0; targetMouthY = 44.0; }
    else if (shockedMode) { activeExpression = 5; targetEyeR = 8.0; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 12.0; targetEyebrowStyle = 3.0; targetMouthWidth = 14.0; targetMouthHeight = 14.0; targetMouthY = 45.0; }
    else if (sadMode) { activeExpression = 4; targetEyeR = 7.0; targetLeftPupilX = -1.0; targetRightPupilX = 1.0; targetEyebrowY = 12.0; targetEyebrowStyle = 2.0; targetMouthWidth = 16.0; targetMouthHeight = 4.0; targetMouthY = 45.0; }
    else { activeExpression = 0; targetLeftEyeX = 40.0; targetRightEyeX = 88.0; targetEyeR = 8.0; targetLeftPupilX = 0.0; targetRightPupilX = 0.0; targetEyebrowY = 16.0; targetEyebrowStyle = 0.0; targetMouthWidth = 36.0; targetMouthHeight = 4.0; targetMouthY = 44.0; }
  }

  if (millis() - lastBlink > random(2000, 5000)) { blink = true; lastBlink = millis(); }
  if (blink && (millis() - lastBlink > 120)) { blink = false; }

  renderFace(activeExpression, blink);
}
