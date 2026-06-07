#include "RobotCore.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Motor.h" 
#include "internet.h"
#include "RobotMemory.h"
#include "Odometry.h"
#include "MotionController.h"

volatile long leftCount = 0; volatile int leftDir = 0;
volatile long rightCount = 0; volatile int rightDir = 0;

Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);
Odometry odometri(32, 23);

// Geçici 100 veriyoruz, begin() içinde hafızadan çekip ezeceğiz
MotionController hareket(leftMotorObj, rightMotorObj, 100); 

RobotMemory hafiza;
InternetManager* bulutSistemi = nullptr; 

MPU6050 mpu;
#define INTERRUPT_PIN 27  
bool dmpReady = false;
uint8_t mpuIntStatus, devStatus, fifoBuffer[64];
uint16_t packetSize; Quaternion q; VectorFloat gravity; float ypr[3];

void IRAM_ATTR dmpDataReady() {} // Artık sadece flag değil, FIFO bufferı kullanacağız

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 1000) { leftCount += leftDir; lastMicros = micros(); }
}
void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    if (micros() - lastMicros > 1000) { rightCount += rightDir; lastMicros = micros(); }
}

RobotCore::RobotCore() {
    durum = BEKLIYOR;
    Kp_Y = 4.0; Kd_Y = 2.0; // Reçetedeki agresif ve kararlı başlangıç değerleri
    targetYaw = 0.0; lastErrorYaw = 0.0; lastControl = 0;
    hedefMesafeCM = 0.0; hedefAdim = 0;
    sonInternetKontrol = 0; 
    yawDegrees = 0.0;
    
    gercekMinPWM = 100; 
    kalibrasyonAsamasi = 0;
    testPWM = 30; // Min PWM testi 30'dan başlayacak
}

void RobotCore::begin(const char* ssid, const char* pass, const String& firebaseUrl) {
    Wire.begin(17, 5);
    Wire.setClock(400000); 

    bulutSistemi = new InternetManager(ssid, pass, firebaseUrl);
    bulutSistemi->init();
    
    hafiza.begin();
    hareket.setVerimCarpan(hafiza.getVerimCarpan());
    
    // HAFIZADAN ÖĞRENİLEN PWM'İ ÇEK VE +10 GÜVENLİK PAYI EKLE
    int ogrenilenPWM = hafiza.getMotorBaslamaPWM();
    gercekMinPWM = ogrenilenPWM + 10;
    hareket.setDinamikMinPWM(gercekMinPWM);
    
    odometri.begin(leftISR, rightISR);
    hareket.begin();

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    devStatus = mpu.dmpInitialize();
    mpu.setXGyroOffset(220); mpu.setYGyroOffset(76); mpu.setZGyroOffset(-85); mpu.setZAccelOffset(1788);
    
    if (devStatus == 0) {
        mpu.CalibrateAccel(6); mpu.CalibrateGyro(6); mpu.setDMPEnabled(true);
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.printf("Sistem Hazir. Ogr. Min PWM: %d, Kull. Min PWM: %d\n", ogrenilenPWM, gercekMinPWM);
    }
}

void RobotCore::run() {
    if (durum == BEKLIYOR && bulutSistemi != nullptr) {
        bulutSistemi->loop();
    }
    
    if (!dmpReady) return;

    // 1. MPU GÜNCELLEMESİ (Her döngüde FIFO'yu temiz tutup oku)
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        yawDegrees = ypr[0] * 180 / M_PI;
    }

    // 2. 50 HZ KONTROL DÖNGÜSÜ (Tam 20ms'de bir çalışacak)
    uint32_t now = millis();
    if (now - lastControl < 20) return; 
    
    float dt = (now - lastControl) / 1000.0; // Genelde 0.02 olacak
    lastControl = now;

    // Açı hesaplaması (-180 ile +180 arası sabitleme)
    float errorYaw = targetYaw - yawDegrees;
    if (errorYaw > 180.0) errorYaw -= 360.0;
    else if (errorYaw < -180.0) errorYaw += 360.0;
    
    // Gerçek Türev (Derivative) Hesabı
    float derivativeYaw = (errorYaw - lastErrorYaw) / dt;
    lastErrorYaw = errorYaw;

    if (durum == BEKLIYOR) stateBekliyor();
    else if (durum == DONUYOR) stateDonuyor(errorYaw, derivativeYaw);
    else if (durum == ILERLIYOR) stateIlerliyor(errorYaw, derivativeYaw);
    else if (durum == KALIBRASYON_MODU) stateKalibrasyon();
}

void RobotCore::stateBekliyor() {
    hareket.dur();
    if (millis() - sonInternetKontrol > 2000 && bulutSistemi != nullptr) {
        int kalibrasyonTetik = bulutSistemi->veriOku("robot/ayarlar/kalibrasyon_modu");
        if (kalibrasyonTetik == 1) {
            odometri.sifirla();
            durum = KALIBRASYON_MODU;
            kalibrasyonAsamasi = 0; // Baştan başla
            testPWM = 30; // Testleri 30'dan başlat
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

            // Eğer baştan hedefe bakıyorsak direkt yola çık
            if (abs(anlikHata) <= 2.5) {
                odometri.sifirla();
                durum = ILERLIYOR;
            } else {
                durum = DONUYOR;
            }
        }
        sonInternetKontrol = millis();
    }
}

void RobotCore::stateDonuyor(float errorYaw, float derivativeYaw) {
    // REÇETE MADDE 7: Hem hedefe gir (2.5°), hem de durmuş ol (türev < 3)
    // if (abs(errorYaw) <= 2.5 && abs(derivativeYaw) < 3.0) {
    //     hareket.dur(); 
    //     odometri.sifirla();
    //     durum = ILERLIYOR;
    //     mpu.resetFIFO();
    //     return;
    // }
    if (abs(errorYaw) <= 4.0 && abs(derivativeYaw) < 6.0) {
        hareket.dur(); 
        odometri.sifirla();
        durum = ILERLIYOR;
        mpu.resetFIFO();
        return;
    }

    // REÇETE MADDE 3: PD ile dönüş gücü (If blokları çöpe atıldı)
    float pd = (Kp_Y * errorYaw) + (Kd_Y * derivativeYaw);
    int turnSpeed = abs(pd);
    
    turnSpeed = constrain(turnSpeed, gercekMinPWM, 220);
    hareket.noktadaDon(turnSpeed, (pd > 0)); 
}

void RobotCore::stateIlerliyor(float errorYaw, float derivativeYaw) {
    long ortalamaAdim = odometri.getOrtalamaAdim();
    if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

    if (ortalamaAdim >= hedefAdim) {
        hareket.dur();
        Serial.println(">>> Hedefe Varildi.");
        durum = BEKLIYOR; 
    } else {
        int baseSpeed = 180; 
        
        // Düz giderken de aynı PD mantığı rotayı düzeltir
        float pd = (Kp_Y * errorYaw) + (Kd_Y * derivativeYaw);
        int correction = constrain(pd, -40, 40); // 40'tan fazla düzeltme torku vermesin
        
        hareket.duzGit(baseSpeed, correction);
    }
}

void RobotCore::stateKalibrasyon() {
    static uint32_t lastTestTime = 0;
    
    // AŞAMA 0: ENKODER İLE MOTOR UYANMA SINIRI (MİN PWM) BULMA
    if (kalibrasyonAsamasi == 0) {
        if (millis() - lastTestTime > 100) { 
            hareket.duzGitHam(testPWM);
            
            // Motor kımıldadıysa
            if (odometri.getOrtalamaAdim() > 0) {
                hareket.dur();
                
                // İlk hareket PWM'ini kaydet
                hafiza.setMotorBaslamaPWM(testPWM);
                
                // Güvenlik payı ekleyip sistemi güncelle
                gercekMinPWM = testPWM + 10; 
                hareket.setDinamikMinPWM(gercekMinPWM);
                
                Serial.printf(">>> MIN PWM ÖĞRENİLDİ: %d (Kullanılacak: %d)\n", testPWM, gercekMinPWM);
                
                odometri.sifirla();
                kalibrasyonAsamasi = 1; // 2. aşamaya geç
                delay(1000); // Sistem otursun
            } else {
                testPWM += 1; // Yavaşça artır
            }
            lastTestTime = millis();
        }
    }
    // AŞAMA 1: VERİM ÇARPANI ÖĞRENME
    else if (kalibrasyonAsamasi == 1) {
        long testHedefAdim = 120;
        long solAdim = odometri.getSolAdim();
        
        if (solAdim >= testHedefAdim) {
            hareket.dur();
            delay(500); 
            
            long finalSol = odometri.getSolAdim();
            long finalSag = odometri.getSagAdim();
            
            float yeniCarpan = (float)finalSol / (float)finalSag;
            yeniCarpan = constrain(yeniCarpan, 0.7, 1.4);
            
            hareket.setVerimCarpan(yeniCarpan);
            hafiza.setVerimCarpan(yeniCarpan);
            
            Serial.printf(">>> CARPAN ÖĞRENİLDİ: %.2f\n", yeniCarpan);
            
            durum = BEKLIYOR;
            mpu.resetFIFO();
        } else {
            // Öğrenilen güvenli eşikle yürü
            hareket.duzGitHam(gercekMinPWM + 20); 
        }
    }
}