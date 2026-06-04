#include "RobotCore.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Motor.h" 
#include "internet.h"
#include "RobotMemory.h"
#include "Odometry.h"
#include "MotionController.h"

// --- GİZLİ GLOBAL DONANIM NESNELERİ VE KESMELER ---
// Bu değişkenler ve fonksiyonlar .ino dosyasını kirletmemek için burada anonim olarak yaşar.
volatile long leftCount = 0; volatile int leftDir = 0;
volatile long rightCount = 0; volatile int rightDir = 0;
volatile bool mpuInterrupt = false;

Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);
Odometry odometri(32, 23);
const int SABIT_MIN_PWM = 170;
MotionController hareket(leftMotorObj, rightMotorObj, SABIT_MIN_PWM);

RobotMemory hafiza;
InternetManager* bulutSistemi = nullptr; // Pointer olarak tanımladık, begin() içinde oluşturacağız

MPU6050 mpu;
#define INTERRUPT_PIN 27  
bool dmpReady = false;
uint8_t mpuIntStatus, devStatus, fifoBuffer[64];
uint16_t packetSize; Quaternion q; VectorFloat gravity; float ypr[3];

void IRAM_ATTR dmpDataReady() { mpuInterrupt = true; }

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 2000) { leftCount += leftDir; lastMicros = micros(); }
}
void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 2000) { rightCount += rightDir; lastMicros = micros(); }
}
// ----------------------------------------------------

RobotCore::RobotCore() {
    durum = BEKLIYOR;
    Kp_Y = 1.5; Ki_Y = 0.0; Kd_Y = 0.8;
    targetYaw = 0.0; integralYaw = 0.0; lastErrorYaw = 0.0;
    hedefMesafeCM = 0.0; hedefAdim = 0;
    ogrenilenKaymaPayi = 10.0; ogrenilenAdimKayma = 5.0;
    ilkDonusYonu = 1; anaDonusMu = false;
    sonInternetKontrol = 0; beklemeZamanlayici = 0;
    dinamikMinPWM = SABIT_MIN_PWM;
    yawDegrees = 0.0;
}

void RobotCore::begin(const char* ssid, const char* pass, const String& firebaseUrl) {
    Wire.begin(17, 5);
    Wire.setClock(400000); 

    bulutSistemi = new InternetManager(ssid, pass, firebaseUrl);
    bulutSistemi->init();
    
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

void RobotCore::run() {
    if (durum == BEKLIYOR && bulutSistemi != nullptr) {
        bulutSistemi->loop();
    }
    
    if (!dmpReady) return;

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
    lastErrorYaw = errorYaw;

    // --- DURUM YÖNETİMİ ---
    if (durum == BEKLIYOR) stateBekliyor();
    else if (durum == DONUYOR) stateDonuyor(errorYaw);
    else if (durum == DONUS_KONTROL) stateDonusKontrol(errorYaw);
    else if (durum == ILERLIYOR) stateIlerliyor(errorYaw);
    else if (durum == ILERI_KONTROL) stateIleriKontrol();
    else if (durum == KALIBRASYON_MODU) stateKalibrasyon();
}

void RobotCore::stateBekliyor() {
    hareket.dur();
    if (millis() - sonInternetKontrol > 2000 && bulutSistemi != nullptr) {
        int kalibrasyonTetik = bulutSistemi->veriOku("robot/ayarlar/kalibrasyon_modu");
        if (kalibrasyonTetik == 1) {
            odometri.sifirla();
            durum = KALIBRASYON_MODU;
            bulutSistemi->veriGonder("robot/ayarlar", "kalibrasyon_modu", 0);
            mpu.resetFIFO();
        } 
        else if (bulutSistemi->veriOku("robot/komut/yeni_komut") == 1) {
            targetYaw += bulutSistemi->veriOku("robot/komut/aci");
            if (targetYaw > 180.0) targetYaw -= 360.0;
            else if (targetYaw < -180.0) targetYaw += 360.0;
            
            hedefMesafeCM = bulutSistemi->veriOku("robot/komut/mesafe");
            hedefAdim = hedefMesafeCM / adimBasinaCM;
            
            bulutSistemi->veriGonder("robot/komut", "yeni_komut", 0);
            mpu.resetFIFO();
            
            float anlikHata = targetYaw - yawDegrees;
            if (anlikHata > 180.0) anlikHata -= 360.0;
            else if (anlikHata < -180.0) anlikHata += 360.0;
            ilkDonusYonu = (anlikHata > 0) ? 1 : -1;

            anaDonusMu = true;
            if (abs(anlikHata) <= 4.0) {
                odometri.sifirla();
                durum = ILERLIYOR;
            } else {
                durum = DONUYOR;
            }
        }
        sonInternetKontrol = millis();
    }
}

void RobotCore::stateDonuyor(float errorYaw) {
    float absError = abs(errorYaw);
    if (absError <= 4.0) {
        hareket.dur();
        durum = DONUS_KONTROL; 
        beklemeZamanlayici = millis();
    } else {
        int turnSpeed;
        if (absError > 40.0) turnSpeed = 230;
        else if (absError > 15.0) turnSpeed = 190;
        else turnSpeed = 175;
        hareket.noktadaDon(turnSpeed, (errorYaw > 0));
    }
}

void RobotCore::stateDonusKontrol(float errorYaw) {
    hareket.dur();
    if (millis() - beklemeZamanlayici > 300) {
        if (abs(errorYaw) <= 5.0) {
            odometri.sifirla();
            durum = ILERLIYOR; mpu.resetFIFO();
            Serial.printf(">>> [DÖNÜŞ BİTTİ] Hedefe Oturdu. Kalan Hata: %.1f\n", errorYaw);
        } else {
            ilkDonusYonu = (errorYaw > 0) ? 1 : -1; 
            durum = DONUYOR;
        }
    }
}

void RobotCore::stateIlerliyor(float errorYaw) {
    long ortalamaAdim = odometri.getOrtalamaAdim();
    if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

    if (ortalamaAdim >= hedefAdim) {
        hareket.dur();
        durum = ILERI_KONTROL; beklemeZamanlayici = millis();
    } else {
        float absError = abs(errorYaw);
        int baseSpeed = 200; 
        
        if (absError > 2.0) {
            int correction = absError * 5.0;
            if (correction > 55) correction = 55; 
            if (errorYaw > 0) hareket.duzGit(baseSpeed, correction);
            else hareket.duzGit(baseSpeed, -correction);
        } else {
            hareket.duzGitHam(baseSpeed);
        }
    }
}

void RobotCore::stateIleriKontrol() {
    hareket.dur();
    if (millis() - beklemeZamanlayici > 300) {
        Serial.println(">>> [GÖREV TAMAM] Hedefe Varıldı. Yeni komut bekleniyor...");
        durum = BEKLIYOR; 
    }
}

void RobotCore::stateKalibrasyon() {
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