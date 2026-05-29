#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Motor.h" 
#include "internet.h"
#include <Preferences.h>

// --- Wi-Fi ve Firebase Ayarları ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/"; 

InternetManager bulutSistemi(WIFI_SSID, WIFI_PASS, FIREBASE_URL);

// --- Hafıza (Öğrenme) Ayarları ---
Preferences bellek;
float ogrenilenKaymaPayi = 10.0; // Dönüş freni (Derece)
float ogrenilenAdimKayma = 5.0;  // Mesafe freni (Adım)
int ilkDonusYonu = 1;

// --- Motor ve Enkoder Ayarları ---
const int LEFT_ENC_PIN = 23;
const int RIGHT_ENC_PIN = 32;
const unsigned long DEBOUNCE_DELAY = 2000; 

volatile long leftCount = 0;
volatile int leftDir = 0;
volatile long rightCount = 0;
volatile int rightDir = 0;

Motor leftMotor(26, 25, &leftCount, &leftDir);
Motor rightMotor(18, 19, &rightCount, &rightDir);

// --- PID ve Güç Ayarları ---
const int SABIT_MIN_PWM = 170; 
int dinamikMinPWM = SABIT_MIN_PWM; 

float Kp_Y = 1.5; 
float Ki_Y = 0.0; 
float Kd_Y = 0.8; 

// --- MPU6050 Ayarları ---
MPU6050 mpu;
#define INTERRUPT_PIN 27  
bool dmpReady = false;
uint8_t mpuIntStatus, devStatus, fifoBuffer[64]; 
uint16_t packetSize;    
Quaternion q;
VectorFloat gravity;
float ypr[3]; 

volatile bool mpuInterrupt = false;
void IRAM_ATTR dmpDataReady() { mpuInterrupt = true; }
void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > DEBOUNCE_DELAY) { leftCount += leftDir; lastMicros = micros(); }
}
void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > DEBOUNCE_DELAY) { rightCount += rightDir; lastMicros = micros(); }
}

void setup() {
    Wire.begin(17, 5);
    Wire.setClock(400000); 
    Serial.begin(115200);

    // İnterneti Başlat
    bulutSistemi.init();

    // Hafızayı Başlat ve Tecrübeleri Oku
    bellek.begin("robot_hafiza", false); 
    ogrenilenKaymaPayi = bellek.getFloat("kayma_yon", 10.0); 
    ogrenilenAdimKayma = bellek.getFloat("kayma_mesafe", 5.0); 
    Serial.printf("\n--- BEYIN AKTIF ---\nHatirlanan Yon Kaymasi: %.2f Derece\nHatirlanan Mesafe Kaymasi: %.2f Adim\n-------------------\n", ogrenilenKaymaPayi, ogrenilenAdimKayma);

    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightISR, CHANGE);
    
    leftMotor.begin();
    rightMotor.begin();
    leftMotor.setMinPWM(SABIT_MIN_PWM);
    rightMotor.setMinPWM(SABIT_MIN_PWM);

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    devStatus = mpu.dmpInitialize();
    mpu.setXGyroOffset(220);
    mpu.setYGyroOffset(76);
    mpu.setZGyroOffset(-85);
    mpu.setZAccelOffset(1788);
    
    if (devStatus == 0) {
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        mpu.setDMPEnabled(true);
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.println(F("Sistem Hazir. Buluttan Komut Bekleniyor..."));
    }
}

float targetYaw = 0.0; 
float integralYaw = 0.0;
float lastErrorYaw = 0.0;
float hedefMesafeCM = 0.0; 
long hedefAdim = 0; 
const float adimBasinaCM = 1.068; 

enum GorevDurumu {
    BEKLIYOR,
    DONUYOR,
    DONUS_KONTROL, 
    ILERLIYOR,
    ILERI_KONTROL
};
GorevDurumu durum = BEKLIYOR; 

unsigned long sonInternetKontrol = 0;
unsigned long beklemeZamanlayici = 0;

void loop() {
    bulutSistemi.loop(); 
    if (!dmpReady) return;

    static float yawDegrees = 0.0;
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        yawDegrees = ypr[0] * 180 / M_PI; 
    }

    float errorYaw = targetYaw - yawDegrees;
    if (errorYaw > 180.0) errorYaw -= 360.0;
    else if (errorYaw < -180.0) errorYaw += 360.0;
    float derivativeYaw = errorYaw - lastErrorYaw;

    // --- ADAPTİF KONTROL VE TIKANMA GÖZLEMCİSİ ---
    float absError = abs(errorYaw);
    if (absError > 15.0) { Kp_Y = 2.5; Kd_Y = 0.5; } 
    else if (absError > 5.0) { Kp_Y = 1.2; Kd_Y = 1.5; } 
    else { Kp_Y = 0.8; Kd_Y = 2.5; }

    static unsigned long sonHareketZamani = millis();
    if (abs(derivativeYaw) > 0.5 || durum == BEKLIYOR) {
        sonHareketZamani = millis();
        if (dinamikMinPWM > SABIT_MIN_PWM) {
            dinamikMinPWM = SABIT_MIN_PWM;
            leftMotor.setMinPWM(dinamikMinPWM);
            rightMotor.setMinPWM(dinamikMinPWM);
        }
    } else if (durum == DONUYOR || durum == ILERLIYOR) {
        if (millis() - sonHareketZamani > 300) {
            dinamikMinPWM += 2; 
            if (dinamikMinPWM > 255) dinamikMinPWM = 255;
            leftMotor.setMinPWM(dinamikMinPWM);
            rightMotor.setMinPWM(dinamikMinPWM);
            sonHareketZamani = millis(); 
        }
    }

    integralYaw += errorYaw;
    int correction = (Kp_Y * errorYaw) + (Ki_Y * integralYaw) + (Kd_Y * derivativeYaw);
    lastErrorYaw = errorYaw;

    // --- 1. BEKLEME ---
    if (durum == BEKLIYOR) {
        leftMotor.stop();
        rightMotor.stop();

        if (millis() - sonInternetKontrol > 2000) {
            if (bulutSistemi.veriOku("robot/komut/yeni_komut") == 1) {
                targetYaw += bulutSistemi.veriOku("robot/komut/aci"); 
                if (targetYaw > 180.0) targetYaw -= 360.0;
                else if (targetYaw < -180.0) targetYaw += 360.0;
                
                hedefMesafeCM = bulutSistemi.veriOku("robot/komut/mesafe");
                hedefAdim = hedefMesafeCM / adimBasinaCM;
                
                bulutSistemi.veriGonder("robot/komut", "yeni_komut", 0);
                mpu.resetFIFO();
                
                float anlikHata = targetYaw - yawDegrees;
                if (anlikHata > 180.0) anlikHata -= 360.0;
                else if (anlikHata < -180.0) anlikHata += 360.0;
                ilkDonusYonu = (anlikHata > 0) ? 1 : -1;

                if (abs(anlikHata) <= 4.0) {
                    leftCount = 0; rightCount = 0; durum = ILERLIYOR;
                } else {
                    durum = DONUYOR;
                }
            }
            sonInternetKontrol = millis();
        }
    }
    
    // --- 2. HEDEFE DÖNÜŞ (KESTİRİMCİ FREN) ---
    else if (durum == DONUYOR) {
        if (abs(errorYaw) <= ogrenilenKaymaPayi) { 
            leftMotor.stop(); rightMotor.stop();
            durum = DONUS_KONTROL; beklemeZamanlayici = millis();
        } else {
            int turnSpeed = dinamikMinPWM + 15; 
            if (errorYaw > 0) { leftMotor.runContinuous(turnSpeed); rightMotor.runContinuous(-turnSpeed); } 
            else { leftMotor.runContinuous(-turnSpeed); rightMotor.runContinuous(turnSpeed); }
        }
    }

    // --- 3. DÖNÜŞ MOMENTUM ÖĞRENME ---
    else if (durum == DONUS_KONTROL) {
        leftMotor.stop(); rightMotor.stop();
        if (millis() - beklemeZamanlayici > 600) {
            float durmaHatasi = errorYaw * ilkDonusYonu; 
            ogrenilenKaymaPayi = ogrenilenKaymaPayi - (durmaHatasi * 0.5); 
            if (ogrenilenKaymaPayi < 1.0) ogrenilenKaymaPayi = 1.0; 
            if (ogrenilenKaymaPayi > 40.0) ogrenilenKaymaPayi = 40.0;
            bellek.putFloat("kayma_yon", ogrenilenKaymaPayi);
            
            Serial.printf("Yon Durusu. Hata: %.2f | Yeni Pay: %.2f\n", errorYaw, ogrenilenKaymaPayi);

            if (abs(errorYaw) <= 4.0) {
                leftCount = 0; rightCount = 0; durum = ILERLIYOR; mpu.resetFIFO();
            } else {
                ilkDonusYonu = (errorYaw > 0) ? 1 : -1; durum = DONUYOR;
            }
        }
    }
    
    // --- 4. İLERİ SÜRÜŞ (KESTİRİMCİ FREN) ---
    else if (durum == ILERLIYOR) {
        long ortalamaAdim = (abs(leftCount) + abs(rightCount)) / 2;
        if (hedefMesafeCM == 0) {
            leftMotor.stop(); rightMotor.stop(); durum = BEKLIYOR; return;
        }

        if (ortalamaAdim >= (hedefAdim - ogrenilenAdimKayma)) {
            leftMotor.stop(); rightMotor.stop();
            durum = ILERI_KONTROL; beklemeZamanlayici = millis();
        } else {
            if (correction > 25) correction = 25; if (correction < -25) correction = -25;
            int baseDrivingSpeed = dinamikMinPWM + 20; 
            leftMotor.runContinuous(baseDrivingSpeed + correction);
            rightMotor.runContinuous(baseDrivingSpeed - correction);
        }
    }

    // --- 5. MESAFE MOMENTUM ÖĞRENME ---
    else if (durum == ILERI_KONTROL) {
        leftMotor.stop(); rightMotor.stop();
        if (millis() - beklemeZamanlayici > 600) {
            long ortalamaAdim = (abs(leftCount) + abs(rightCount)) / 2;
            float durmaHatasi = hedefAdim - ortalamaAdim; 
            
            ogrenilenAdimKayma = ogrenilenAdimKayma - (durmaHatasi * 0.5);
            if (ogrenilenAdimKayma < 0.0) ogrenilenAdimKayma = 0.0;
            if (ogrenilenAdimKayma > 50.0) ogrenilenAdimKayma = 50.0;
            bellek.putFloat("kayma_mesafe", ogrenilenAdimKayma);

            Serial.printf("Mesafe Durusu. Hata: %.1f | Yeni Pay: %.2f\n", durmaHatasi, ogrenilenAdimKayma);

            if (durmaHatasi > 4.0) {
                durum = ILERLIYOR;
            } else {
                durum = BEKLIYOR;
                Serial.println("Gorev Kusursuz Tamamlandi!");
            }
        }
    }
}