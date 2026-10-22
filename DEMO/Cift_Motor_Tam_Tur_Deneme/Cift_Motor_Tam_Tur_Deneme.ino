#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Motor.h" 
#include "internet.h"

// --- Wi-Fi ve Firebase Ayarları ---
const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/"; 

InternetManager bulutSistemi(WIFI_SSID, WIFI_PASS, FIREBASE_URL);

const int LEFT_ENC_PIN = 23;
const int RIGHT_ENC_PIN = 32;
const unsigned long DEBOUNCE_DELAY = 2000; 

volatile long leftCount = 0;
volatile int leftDir = 0;
volatile long rightCount = 0;
volatile int rightDir = 0;

Motor leftMotor(26, 25, &leftCount, &leftDir);
Motor rightMotor(18, 19, &rightCount, &rightDir);

// --- DİNAMİK AYAR DEĞİŞKENLERİ ---
int dinamikMinPWM = 170; 
float Kp_Y = 1.5; 
float Ki_Y = 0.0; 
float Kd_Y = 0.8; 

MPU6050 mpu;
#define INTERRUPT_PIN 27  

bool dmpReady = false;
uint8_t mpuIntStatus;   
uint8_t devStatus;      
uint16_t packetSize;    
uint8_t fifoBuffer[64]; 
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

    bulutSistemi.init();

    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftISR, RISING);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightISR, RISING);
    
    leftMotor.begin();
    rightMotor.begin();
    
    leftMotor.setMinPWM(dinamikMinPWM);
    rightMotor.setMinPWM(dinamikMinPWM);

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
    ILERLIYOR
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

    integralYaw += errorYaw;
    float derivativeYaw = errorYaw - lastErrorYaw;
    int correction = (Kp_Y * errorYaw) + (Ki_Y * integralYaw) + (Kd_Y * derivativeYaw);
    lastErrorYaw = errorYaw;

    // --- 1. BEKLEME VE FIREBASE ---
    if (durum == BEKLIYOR) {
        leftMotor.stop();
        rightMotor.stop();

        if (millis() - sonInternetKontrol > 2000) {
            int yeniKomutVarMi = bulutSistemi.veriOku("robot/komut/yeni_komut");
            
            if (yeniKomutVarMi == 1) {
                Serial.println("YENI KOMUT ALINDI! Ayarlar Cekiliyor...");
                
                // 1. Ayarları Oku
                float okunanKp = bulutSistemi.veriOkuFloat("robot/ayarlar/kp");
                float okunanKd = bulutSistemi.veriOkuFloat("robot/ayarlar/kd");
                int okunanMinPwm = bulutSistemi.veriOku("robot/ayarlar/min_pwm");
                
                // Bağlantı kopukluğu yoksa ayarları sisteme göm
                if (okunanKp != -999.0) Kp_Y = okunanKp;
                if (okunanKd != -999.0) Kd_Y = okunanKd;
                if (okunanMinPwm != -999) {
                    dinamikMinPWM = okunanMinPwm;
                    leftMotor.setMinPWM(dinamikMinPWM);
                    rightMotor.setMinPWM(dinamikMinPWM);
                }

                // 2. Görevleri Oku
                int okunanAci = bulutSistemi.veriOku("robot/komut/aci");
                int okunanMesafe = bulutSistemi.veriOku("robot/komut/mesafe");
                
                targetYaw += okunanAci; 
                if (targetYaw > 180.0) targetYaw -= 360.0;
                else if (targetYaw < -180.0) targetYaw += 360.0;
                
                hedefMesafeCM = okunanMesafe;
                hedefAdim = hedefMesafeCM / adimBasinaCM;
                
                bulutSistemi.veriGonder("robot/komut", "yeni_komut", 0);
                mpu.resetFIFO();
                
                // "0 DERECE SAPITMASI" ÇÖZÜMÜ
                // Eğer gönderilen açı 0 ise veya robot zaten hedeflediğimiz açıya 
                // çok yakınsa (örn: hata < 4.0), titrememek için dönüşü atla.
                float anlikHata = targetYaw - yawDegrees;
                if (anlikHata > 180.0) anlikHata -= 360.0;
                else if (anlikHata < -180.0) anlikHata += 360.0;

                if (abs(anlikHata) <= 4.0) {
                    leftCount = 0;
                    rightCount = 0;
                    durum = ILERLIYOR;
                    Serial.println("Zaten hedeflenen yondeyiz. Titrememek icin dogrudan suruse geciliyor.");
                } else {
                    durum = DONUYOR;
                }
                
                Serial.printf("Uygulanan PID -> Kp: %.2f | Kd: %.2f | MinPWM: %d\n", Kp_Y, Kd_Y, dinamikMinPWM);
            }
            sonInternetKontrol = millis();
        }
    }
    
    // --- 2. HEDEFE DÖNÜŞ (SPOT TURN) ---
    else if (durum == DONUYOR) {
        if (abs(errorYaw) <= 3.0) { // Tolerans genişletildi, titremeyi önler
            leftMotor.stop();
            rightMotor.stop();
            durum = DONUS_KONTROL; 
            beklemeZamanlayici = millis();
        } else {
            int turnSpeed = dinamikMinPWM + 10; 
            if(abs(errorYaw) < 15.0) turnSpeed = dinamikMinPWM; 
            
            if (errorYaw > 0) {
                leftMotor.runContinuous(turnSpeed);
                rightMotor.runContinuous(-turnSpeed);
            } else {
                leftMotor.runContinuous(-turnSpeed);
                rightMotor.runContinuous(turnSpeed);
            }
        }
    }

    // --- 3. SAVRULMA KONTROLÜ VE BEKLEME ---
    else if (durum == DONUS_KONTROL) {
        leftMotor.stop();
        rightMotor.stop();

        if (millis() - beklemeZamanlayici > 600) {
            // Toleransı biraz geniş tutuyoruz ki 1-2 derecelik fark için sonsuz titreme döngüsüne girmesin
            if (abs(errorYaw) <= 4.5) {
                leftCount = 0;
                rightCount = 0;
                durum = ILERLIYOR;
                mpu.resetFIFO();
            } else {
                durum = DONUYOR;
            }
        }
    }
    
    // --- 4. DÜMDÜZ İLERİ (DİFERANSİYEL İZLEME) ---
    else if (durum == ILERLIYOR) {
        long ortalamaAdim = (abs(leftCount) + abs(rightCount)) / 2;
        
        if (ortalamaAdim >= hedefAdim || hedefMesafeCM == 0) {
            leftMotor.stop();
            rightMotor.stop();
            durum = BEKLIYOR;
            Serial.println("Gorev Tamamlandi! Yeni Komut Bekleniyor.");
        } else {
            if (correction > 25) correction = 25;
            if (correction < -25) correction = -25;
            
            int baseDrivingSpeed = dinamikMinPWM + 20; 
            
            leftMotor.runContinuous(baseDrivingSpeed + correction);
            rightMotor.runContinuous(baseDrivingSpeed - correction);
        }
    }
}