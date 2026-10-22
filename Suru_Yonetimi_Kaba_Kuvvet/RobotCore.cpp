#include "RobotCore.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Motor.h" 
#include "internet.h"
#include "RobotMemory.h"
#include "Odometry.h"
#include "MotionController.h"
#include "SwarmPacket.h"

extern volatile bool yeniPaketVar;
extern volatile SwarmPacket sonGelenPaket;

const int SABIT_MIN_PWM = 170; 

volatile long leftCount = 0; volatile int leftDir = 0;
volatile long rightCount = 0; volatile int rightDir = 0;

Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);
Odometry odometri(32, 23);
MotionController hareket(leftMotorObj, rightMotorObj, SABIT_MIN_PWM);

RobotMemory hafiza;
InternetManager* bulutSistemi = nullptr; 

MPU6050 mpu;
#define INTERRUPT_PIN 27  
bool dmpReady = false;
uint8_t fifoBuffer[64];
uint16_t packetSize; Quaternion q; VectorFloat gravity; float ypr[3];

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 1000) { 
        leftCount += leftDir; 
        lastMicros = micros(); 
    }
}

void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 1000) { 
        rightCount += rightDir; 
        lastMicros = micros(); 
    }
}

RobotCore::RobotCore() {
    durum = BEKLIYOR;
    targetYaw = 0.0; lastErrorYaw = 0.0; 
    hedefMesafeCM = 0.0; hedefAdim = 0;
    sonInternetKontrol = 0; 
    yawDegrees = 0.0;
    beklemeZamanlayici = 0;
}

void RobotCore::begin() {
    Wire.begin(17, 5);
    Wire.setClock(400000); 
    
    hareket.setVerimCarpan(1.0); 
    odometri.begin(leftISR, rightISR);
    hareket.begin();

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    if (mpu.dmpInitialize() == 0) {
        mpu.setXGyroOffset(220); mpu.setYGyroOffset(76); mpu.setZGyroOffset(-85); mpu.setZAccelOffset(1788);
        mpu.CalibrateAccel(6); mpu.CalibrateGyro(6); mpu.setDMPEnabled(true);
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.println("Mekanik Katman Hazir. Kaba Kuvvet ve Sürü Modu Aktif.");
    }
}

void RobotCore::bulutBaslat(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int kanal, int robotID) {
    isBrokerDevice = isBroker;
    myRobotID = robotID; // Kendi yaka kartını ezberledi
    bulutSistemi = new InternetManager(ssid, pass, firebaseUrl, isBroker, kanal);
    bulutSistemi->init();
}

void RobotCore::internetDongusu() {
    if (bulutSistemi == nullptr) return;
    bulutSistemi->loop(); 

    if (millis() - sonInternetKontrol > 2000) {
        sonInternetKontrol = millis();

        if (isBrokerDevice) {
            float anlikX, anlikY, anlikAci;
            getAnlikDurum(anlikX, anlikY, anlikAci);
            bulutSistemi->veriGonder("robot/konum", "x", (int)anlikX);
            bulutSistemi->veriGonder("robot/konum", "y", (int)anlikY);
            bulutSistemi->veriGonder("robot/konum", "aci", (int)anlikAci);

            if (durum == BEKLIYOR) {
                if (bulutSistemi->veriOku("robot/komut/yeni_komut") == 1) {
                    float okunanAci = bulutSistemi->veriOku("robot/komut/aci");
                    float okunanMesafe = bulutSistemi->veriOku("robot/komut/mesafe");
                    bulutSistemi->veriGonder("robot/komut", "yeni_komut", 0);

                    // Her yeni komutta yoklama listesini sıfırla
                    hazirRobotlar[1] = false; hazirRobotlar[2] = false; hazirRobotlar[3] = false;

                    SwarmPacket paket;
                    paket.msgType = 1;
                    paket.targetYaw = okunanAci;
                    paket.targetMesafe = okunanMesafe;
                    bulutSistemi->espNowYayinla(paket); 

                    randevuAci = okunanAci;
                    randevuMesafe = okunanMesafe;
                    randevuZamani = millis() + 2000;
                    durum = RANDEVU_BEKLIYOR;
                }
            }
        }
    }
}

void RobotCore::run() {
    if (!dmpReady) return;

    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        yawDegrees = ypr[0] * 180 / M_PI;
    }

if (yeniPaketVar) {
        if (sonGelenPaket.msgType == 1 && durum == BEKLIYOR && !isBrokerDevice) {
            hazirRobotlar[1] = false; hazirRobotlar[2] = false; hazirRobotlar[3] = false;
            randevuAci = sonGelenPaket.targetYaw;
            randevuMesafe = sonGelenPaket.targetMesafe;
            randevuZamani = millis() + 2000; 
            durum = RANDEVU_BEKLIYOR;
        } 
        else if (sonGelenPaket.msgType == 2) {
            // Başka bir robot dönüşü bitirdiğini bildirdi!
            hazirRobotlar[sonGelenPaket.senderID] = true;
            Serial.printf(">>> Robot %d dönüşü tamamladı, cephede bekliyor...\n", sonGelenPaket.senderID);
        }
        yeniPaketVar = false; 
    }

    // GECİKME BLOKLARI TAMAMEN SİLİNDİ!
    // Robot artık referans kodda olduğu gibi MPU'yu yakaladığı milisaniye tepki verecek.

    float errorYaw = targetYaw - yawDegrees;
    if (errorYaw > 180.0) errorYaw -= 360.0;
    else if (errorYaw < -180.0) errorYaw += 360.0;

    if (durum == BEKLIYOR) stateBekliyor();
    else if (durum == RANDEVU_BEKLIYOR) {
        hareket.dur(); 
        if (millis() >= randevuZamani) {
            targetYaw += randevuAci;
            if (targetYaw > 180.0) targetYaw -= 360.0;
            else if (targetYaw < -180.0) targetYaw += 360.0;
            
            hedefMesafeCM = randevuMesafe;
            hedefAdim = hedefMesafeCM / adimBasinaCM;
            mpu.resetFIFO();

            float anlikHata = targetYaw - yawDegrees;
            if (anlikHata > 180.0) anlikHata -= 360.0;
            else if (anlikHata < -180.0) anlikHata += 360.0;

            if (abs(anlikHata) <= 4.0) {
                odometri.sifirla();
                durum = ILERLIYOR;
            } else {
                durum = DONUYOR;
            }
        }
    }
    else if (durum == DONUYOR) stateDonuyor(errorYaw);
    else if (durum == DONUS_KONTROL) stateDonusKontrol(errorYaw);
    else if (durum == ILERLIYOR) stateIlerliyor(errorYaw);
    else if (durum == SURUYU_BEKLE) stateSuruyuBekle();
    else if (durum == ILERI_KONTROL) stateIleriKontrol();
    else if (durum == KALIBRASYON_MODU) stateKalibrasyon();
}

void RobotCore::stateBekliyor() {
    hareket.dur(); 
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
    hareket.dur(); // Elektromanyetik fren tutuluyor
    
    if (millis() - beklemeZamanlayici > 300) {
        if (abs(errorYaw) <= 5.0) {
            Serial.printf(">>> [DÖNÜŞ BİTTİ] Sürü bekleniyor...\n");
            
            // 1. Önce kendini hazır listesine ekle
            hazirRobotlar[myRobotID] = true;
            
            // 2. Havaya fişek at (Telsize bas: Ben hazırım!)
            SwarmPacket pkt;
            pkt.msgType = 2;
            pkt.senderID = myRobotID;
            bulutSistemi->espNowYayinla(pkt);
            
            // 3. İleri fırlama, toplanma kampında (SURUYU_BEKLE) arkadaşlarını bekle!
            durum = SURUYU_BEKLE; 
        } else {
            // Dönüş tam oturmadıysa toparlamak için tekrar dönüş moduna at
            durum = DONUYOR;
        }
    }
}

void RobotCore::stateSuruyuBekle() {
    hareket.dur(); // Elektromanyetik frenle çakılı bekle
    
    // Eğer 3 asker de hazır bayrağını kaldırdıysa...
    if (hazirRobotlar[1] && hazirRobotlar[2] && hazirRobotlar[3]) {
        Serial.println(">>> SÜRÜ TAMAMLANDI! İleri Atılım Başlıyor!");
        
        // Bir sonraki görev için bayrakları indir
        hazirRobotlar[1] = false; hazirRobotlar[2] = false; hazirRobotlar[3] = false;
        
        odometri.sifirla();
        mpu.resetFIFO();
        durum = ILERLIYOR;
    }
}

void RobotCore::stateIlerliyor(float errorYaw) {
    long ortalamaAdim = odometri.getOrtalamaAdim();
    if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

    if (ortalamaAdim >= hedefAdim) {
        hareket.dur();
        durum = ILERI_KONTROL; 
        beklemeZamanlayici = millis();
    } else {
        float absError = abs(errorYaw);
        int baseSpeed = 200; 
        
        if (absError > 2.0) { 
            int correction = absError * 5.0;
            if (correction > 55) correction = 55; 
            
            if (errorYaw > 0) { 
                leftMotorObj.runContinuous(baseSpeed + correction);
                rightMotorObj.runContinuous(baseSpeed - correction);
            } else {
                leftMotorObj.runContinuous(baseSpeed - correction);
                rightMotorObj.runContinuous(baseSpeed + correction);
            }
        } else {
            hareket.duzGitHam(baseSpeed);
        }
    }
}

void RobotCore::stateIleriKontrol() {
    hareket.dur();
    if (millis() - beklemeZamanlayici > 300) {
        Serial.println(">>> [GÖREV TAMAM] Hedefe Varıldı. Sürü beklemede...");
        durum = BEKLIYOR; 
    }
}

void RobotCore::stateKalibrasyon() {
    // Kalibrasyon boşta
}