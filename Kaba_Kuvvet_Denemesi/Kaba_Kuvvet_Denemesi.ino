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
        float absError = abs(errorYaw);
        
        // 1. KUSURSUZLUK EŞİĞİ (4 Derece TT motorun altın standartıdır)
        if (absError <= 4.0) {
            hareket.dur(); 
            durum = DONUS_KONTROL; 
            beklemeZamanlayici = millis();
        } else {
            // 2. TRAPEZOIDAL HIZ PROFİLİ (Öğrenmek yok, mesafeye göre hız var)
            int turnSpeed;
            if (absError > 40.0) {
                turnSpeed = 230; // Hedef uzaksa kaba kuvvetle hızlı dön
            } else if (absError > 15.0) {
                turnSpeed = 190; // Hedef yaklaştı, vites düşür (Frene hazırlık)
            } else {
                turnSpeed = 175; // Son 15 derece sadece sürün, aktif frende sıfır savrulma!
            }
            hareket.noktadaDon(turnSpeed, (errorYaw > 0));
        }
    }
    
    else if (durum == DONUS_KONTROL) {
        hareket.dur();
        if (millis() - beklemeZamanlayici > 300) {
            // 3. ÖĞRENMEYİ ÇÖPE ATTIK! Robot olduğu gibi kabul edilir.
            if (abs(errorYaw) <= 5.0) {
                odometri.sifirla(); durum = ILERLIYOR; mpu.resetFIFO();
                Serial.printf(">>> [DÖNÜŞ BİTTİ] Hedefe Oturdu. Kalan Hata: %.1f\n", errorYaw);
            } else {
                // Eğer inat edip 5 derecenin dışında kaldıysa, tekrar DONUYOR'a atıp süründürerek içeri sokuyoruz
                ilkDonusYonu = (errorYaw > 0) ? 1 : -1; 
                durum = DONUYOR;
            }
        }
    }
    
    else if (durum == ILERLIYOR) {
        long ortalamaAdim = odometri.getOrtalamaAdim();
        if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

        if (ortalamaAdim >= hedefAdim) {
            hareket.dur(); durum = ILERI_KONTROL; beklemeZamanlayici = millis();
        } else {
            // 4. KESİNTİSİZ DİFERANSİYEL SÜRÜŞ (Durmak, mola vermek YALAN OLDU!)
            float absError = abs(errorYaw);
            int baseSpeed = 200; // Akıcı ve tok bir sürüş hızı
            
            if (absError > 2.0) { // Burnumuz 2 dereceden fazla saptıysa anında düzeltme başlar
                // Agresif P-Kontrol Tokadı: Hatayı 5 ile çarp, tekerleğe göm
                int correction = absError * 5.0; 
                if (correction > 55) correction = 55; // Tokadın da bir sınırı var (Maksimum 55 PWM fark)
                
                if (errorYaw > 0) { 
                    // Burnumuz sağa kaymış (Hata pozitif) -> Sağ motoru frenle (yavaşlat), Solu şahlandır
                    leftMotorObj.runContinuous(baseSpeed + correction);
                    rightMotorObj.runContinuous(baseSpeed - correction);
                } else {
                    // Burnumuz sola kaymış (Hata negatif) -> Sol motoru frenle, Sağı şahlandır
                    leftMotorObj.runContinuous(baseSpeed - correction);
                    rightMotorObj.runContinuous(baseSpeed + correction);
                }
            } else {
                // Burnumuz ip gibi düzse, PID ile falan yorma elemanı, dümdüz gücü ver gitsin
                hareket.duzGitHam(baseSpeed);
            }
        }
    }
    else if (durum == ILERI_KONTROL) {
        hareket.dur();
        if (millis() - beklemeZamanlayici > 300) {
            Serial.println(">>> [GÖREV TAMAM] Hedefe Varıldı. Yeni komut bekleniyor...");
            durum = BEKLIYOR; // Robotu araftan kurtarıp yeni komuta açıyoruz!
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