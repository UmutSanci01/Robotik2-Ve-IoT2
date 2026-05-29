#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Motor.h" 
#include "internet.h"
#include "RobotMemory.h"
#include "Odometry.h"
#include "MotionController.h"

// --- Donanım ve Nesne Tanımlamaları ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/"; 

InternetManager bulutSistemi(WIFI_SSID, WIFI_PASS, FIREBASE_URL);
RobotMemory hafiza;

// Sarhoş teker arkada (Önden çekiş) için pinler yer değiştirdi:
Odometry odometri(32, 23);

volatile long leftCount = 0; volatile int leftDir = 0;
volatile long rightCount = 0; volatile int rightDir = 0;
Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);

const int SABIT_MIN_PWM = 170;
int dinamikMinPWM = SABIT_MIN_PWM;
MotionController hareket(leftMotorObj, rightMotorObj, SABIT_MIN_PWM);

// --- MPU6050 Global Alanı ---
MPU6050 mpu;
#define INTERRUPT_PIN 27  
bool dmpReady = false;
uint8_t mpuIntStatus, devStatus, fifoBuffer[64]; 
uint16_t packetSize; Quaternion q; VectorFloat gravity; float ypr[3];
volatile bool mpuInterrupt = false;
void IRAM_ATTR dmpDataReady() { mpuInterrupt = true; }

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 2000) { leftCount += leftDir; lastMicros = micros(); }
}
void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 2000) { rightCount += rightDir; lastMicros = micros(); }
}

// --- Durum Makinesi ve PID ---
enum GorevDurumu { BEKLIYOR, DONUYOR, DONUS_KONTROL, ILERLIYOR, ILERI_KONTROL, KALIBRASYON_MODU };
GorevDurumu durum = BEKLIYOR;

float Kp_Y = 1.5, Ki_Y = 0.0, Kd_Y = 0.8;
float targetYaw = 0.0, integralYaw = 0.0, lastErrorYaw = 0.0;
float hedefMesafeCM = 0.0;
long hedefAdim = 0;
const float adimBasinaCM = 1.068;

float ogrenilenKaymaPayi = 10.0;
float ogrenilenAdimKayma = 5.0;
int ilkDonusYonu = 1;
bool anaDonusMu = false;
unsigned long sonInternetKontrol = 0;
unsigned long beklemeZamanlayici = 0;

void setup() {
    Wire.begin(17, 5);
    Wire.setClock(400000); 
    Serial.begin(115200);

    bulutSistemi.init();
    
    hafiza.begin();
    ogrenilenKaymaPayi = hafiza.getYonKayma();
    ogrenilenAdimKayma = hafiza.getMesafeKayma();
    hareket.setVerimCarpan(hafiza.getVerimCarpan());
    
    odometri.begin(leftISR, rightISR);
    hareket.begin();

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    devStatus = mpu.dmpInitialize();
    mpu.setXGyroOffset(220); mpu.setYGyroOffset(76); mpu.setZGyroOffset(-85); mpu.setZAccelOffset(1788);
    
    if (devStatus == 0) {
        mpu.CalibrateAccel(6); mpu.CalibrateGyro(6); mpu.setDMPEnabled(true);
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.println(F("Gozler Baglandi, Sadece Hareket! Sistem Hazir."));
    }
}

void loop() {
    // 1. İZOLASYON: İNTERNET SADECE BEKLERKEN ÇALIŞIR!
    if (durum == BEKLIYOR) {
        bulutSistemi.loop(); 
    }
    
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

    float absError = abs(errorYaw);
    if (absError > 15.0) { Kp_Y = 2.5; Kd_Y = 0.5; }
    else if (absError > 5.0) { Kp_Y = 1.2; Kd_Y = 1.5; }
    else { Kp_Y = 0.8; Kd_Y = 2.5; }

    static unsigned long sonHareketZamani = millis();
    if (abs(derivativeYaw) > 0.5 || durum == BEKLIYOR) {
        sonHareketZamani = millis();
        if (dinamikMinPWM > SABIT_MIN_PWM) {
            dinamikMinPWM = SABIT_MIN_PWM;
            hareket.setDinamikMinPWM(dinamikMinPWM);
        }
    } else if (durum == DONUYOR || durum == ILERLIYOR) {
        if (millis() - sonHareketZamani > 300) {
            dinamikMinPWM += 2;
            if (dinamikMinPWM > 255) dinamikMinPWM = 255;
            hareket.setDinamikMinPWM(dinamikMinPWM);
            sonHareketZamani = millis();
        }
    }

    integralYaw += errorYaw;
    int correction = (Kp_Y * errorYaw) + (Ki_Y * integralYaw) + (Kd_Y * derivativeYaw);
    lastErrorYaw = errorYaw;

    if (durum == BEKLIYOR) {
        hareket.dur();
        if (millis() - sonInternetKontrol > 2000) {
            int kalibrasyonTetik = bulutSistemi.veriOku("robot/ayarlar/kalibrasyon_modu");
            if (kalibrasyonTetik == 1) {
                odometri.sifirla(); durum = KALIBRASYON_MODU;
                bulutSistemi.veriGonder("robot/ayarlar", "kalibrasyon_modu", 0);
                mpu.resetFIFO();
            } 
            else if (bulutSistemi.veriOku("robot/komut/yeni_komut") == 1) {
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

                float aciFarki = abs(anlikHata); 

                // 90 dereceyi referans (1.0 çarpan) kabul ediyoruz. 
                // 45 derece dönüyorsa çarpan 0.5 olur. 180 dönüyorsa 2.0 olur.
                float orantiCarpani = aciFarki / 90.0;

                // Çarpanı güvenlik için limitliyoruz ki çok uç değerlerde algoritma sapıtmasın
                if (orantiCarpani < 0.4) orantiCarpani = 0.4; // Çok kısa dönüşlerde bile en az %40 pay bırak
                if (orantiCarpani > 1.5) orantiCarpani = 1.5; // Çok uzun dönüşlerde %150'den fazla abartma

                // O anki dönüş için uygulanacak GERÇEK fren payı!
                float anlikHedefPayi = ogrenilenKaymaPayi * orantiCarpani;

                anaDonusMu = true;

                if (abs(anlikHata) <= 4.0) {
                    odometri.sifirla(); durum = ILERLIYOR;
                } else {
                    durum = DONUYOR;
                }
            }
            sonInternetKontrol = millis();
        }
    }
    else if (durum == DONUYOR) {
        if (abs(errorYaw) <= ogrenilenKaymaPayi) {
            hareket.dur(); 
            durum = DONUS_KONTROL; 
            beklemeZamanlayici = millis();
        } else {
            // Senin vites küçültme mantığın çalışıyor mu onu da görelim
            int turnSpeed = dinamikMinPWM + 20; 
            if (abs(errorYaw) < (ogrenilenKaymaPayi + 25.0)) {
                turnSpeed = dinamikMinPWM; 
                // Ekrana flood yapmasın diye sadece bir kere vites küçülttüğünü görmek için:
                static bool vitesDustuMu = false;
                if (!vitesDustuMu) {
                    vitesDustuMu = true;
                }
            } else {
                // Her yeni dönüşte bayrağı sıfırla ki bir dahakine yine yazsın (Burası biraz trickli ama idare eder)
            }
            
            hareket.noktadaDon(turnSpeed, (errorYaw > 0));
        }
    }
    else if (durum == DONUS_KONTROL) {
        hareket.dur();
        if (millis() - beklemeZamanlayici > 600) {
            // [DEBUG 2] DURUŞ TAMAMLANDI!
            Serial.printf(">>> [TAM DURUŞ] MPU'nun Şu Anki Açısı: %.1f | Kalan Hata: %.1f\n", yawDegrees, errorYaw);
            
            float durmaHatasi = errorYaw * ilkDonusYonu;
            ogrenilenKaymaPayi = ogrenilenKaymaPayi - (durmaHatasi * 0.5);
            if (ogrenilenKaymaPayi < 1.0) ogrenilenKaymaPayi = 1.0;
            if (ogrenilenKaymaPayi > 90.0) ogrenilenKaymaPayi = 90.0; 
            hafiza.setYonKayma(ogrenilenKaymaPayi);
            
            Serial.printf(">>> [ÖĞRENME] Yeni Fren Mesafesi Payı: %.1f Derece olarak kaydedildi.\n--------------------------------\n", ogrenilenKaymaPayi);

            if (abs(errorYaw) <= 6.0) {
                odometri.sifirla(); durum = ILERLIYOR; mpu.resetFIFO();
            } else {
                ilkDonusYonu = (errorYaw > 0) ? 1 : -1; durum = DONUYOR;
            }
        }
    }
    else if (durum == ILERLIYOR) {
        long ortalamaAdim = odometri.getOrtalamaAdim();
        if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

        // --- YENİ: TAKTİKSEL MOLA ---
        if (abs(errorYaw) > 25.0) { // Hata 10 dereceyi aşarsa
            hareket.dur();
            hedefAdim = hedefAdim - ortalamaAdim; // Kalan yolu güncelle
            odometri.sifirla(); // Enkoderleri sıfırla
            durum = DONUYOR; // Dönüş durumuna atla
            return;
        }

        if (ortalamaAdim >= (hedefAdim - ogrenilenAdimKayma)) {
            hareket.dur(); durum = ILERI_KONTROL; beklemeZamanlayici = millis();
        } else {
            if (correction > 25) correction = 25;
            if (correction < -25) correction = -25;
            hareket.duzGit(dinamikMinPWM + 20, correction);
        }
    }
    else if (durum == ILERI_KONTROL) {
        hareket.dur();
        if (millis() - beklemeZamanlayici > 600) {
            long ortalamaAdim = odometri.getOrtalamaAdim();
            float durmaHatasi = hedefAdim - ortalamaAdim;
            
            ogrenilenAdimKayma = ogrenilenAdimKayma - (durmaHatasi * 0.5);
            if (ogrenilenAdimKayma < 0.0) ogrenilenAdimKayma = 0.0;
            if (ogrenilenAdimKayma > 50.0) ogrenilenAdimKayma = 50.0;
            hafiza.setMesafeKayma(ogrenilenAdimKayma);

            if (durmaHatasi > 4.0) {
                durum = ILERLIYOR;
            } else {
                durum = BEKLIYOR;
            }
        }
    }
    else if (durum == KALIBRASYON_MODU) {
        long testHedefAdim = 120; 
        long solAdim = odometri.getSolAdim();
        
        if (solAdim >= testHedefAdim) {
            hareket.dur();
            delay(500); 
            
            long finalSol = odometri.getSolAdim();
            long finalSag = odometri.getSagAdim();
            
            float yeniCarpan = (float)finalSol / (float)finalSag;
            
            if (yeniCarpan < 0.7) yeniCarpan = 0.7;
            if (yeniCarpan > 1.4) yeniCarpan = 1.4;
            
            hareket.setVerimCarpan(yeniCarpan);
            hafiza.setVerimCarpan(yeniCarpan);
            
            durum = BEKLIYOR;
            mpu.resetFIFO();
        } else {
            hareket.duzGitHam(SABIT_MIN_PWM + 15); 
        }
    }
}