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

// KALİBRASYON YERİNE SABİT GÜÇ (Önceki loglarınıza göre 170 çok iyiydi)
const int SABIT_MIN_PWM = 170; 

// --- MPU6050 Ayarları ---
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

    // İnterneti Başlat
    bulutSistemi.init();

    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightISR, CHANGE);
    
    leftMotor.begin();
    rightMotor.begin();
    
    // Sabit gücü motorlara tanımla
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

// PID ve ODOMETRİ
float Kp_Y = 1.5; 
float Ki_Y = 0.0; 
float Kd_Y = 0.8; 

float targetYaw = 0.0; 
float integralYaw = 0.0;
float lastErrorYaw = 0.0;

float hedefMesafeCM = 0.0; 
long hedefAdim = 0; 
const float adimBasinaCM = 1.068; 

// --- DURUM MAKİNESİ (STATE MACHINE) ---
enum GorevDurumu {
    BEKLIYOR,
    DONUYOR,
    ILERLIYOR
};
GorevDurumu durum = BEKLIYOR; 
unsigned long sonInternetKontrol = 0;

void loop() {
    bulutSistemi.loop(); // Wi-Fi koparsa arkadan bağlar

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

    // --- 1. BEKLEME VE FIREBASE DİNLEME ---
    if (durum == BEKLIYOR) {
        leftMotor.stop();
        rightMotor.stop();

        // Her 2 saniyede bir buluta bak (Sistemi kilitlememek için millis kullanılır)
        if (millis() - sonInternetKontrol > 2000) {
            int yeniKomutVarMi = bulutSistemi.veriOku("robot/komut/yeni_komut");
            
            if (yeniKomutVarMi == 1) {
                Serial.println("YENI KOMUT ALINDI! Işleniyor...");
                
                int okunanAci = bulutSistemi.veriOku("robot/komut/aci");
                int okunanMesafe = bulutSistemi.veriOku("robot/komut/mesafe");
                
                // Görevi ayarla (Buluttan gelen açı kadar dön, buluttan gelen mesafe kadar git)
                targetYaw += okunanAci; 
                
                // targetYaw'ı -180 ile 180 arasına sıkıştır
                if (targetYaw > 180.0) targetYaw -= 360.0;
                else if (targetYaw < -180.0) targetYaw += 360.0;
                
                hedefMesafeCM = okunanMesafe;
                hedefAdim = hedefMesafeCM / adimBasinaCM;
                
                // Firebase'e komutu aldığımızı bildirip bayrağı indiriyoruz
                bulutSistemi.veriGonder("robot/komut", "yeni_komut", 0);
                
                // MPU6050 HTTP isteği yüzünden beklerken şiştiyse FIFO'yu temizle
                mpu.resetFIFO();
                
                // Dönüşü başlat
                durum = DONUYOR;
                Serial.printf("Hedef Aci: %d derece, Hedef Mesafe: %d cm\n", okunanAci, okunanMesafe);
            }
            sonInternetKontrol = millis();
        }
    }
    
    // --- 2. HEDEFE DÖNÜŞ (SPOT TURN) ---
    else if (durum == DONUYOR) {
        if (abs(errorYaw) <= 2.0) { // 2 derece hassasiyetle kilitlendi
            leftMotor.stop();
            rightMotor.stop();
            
            // Dönüş bitti, mesafe için enkoderleri sıfırla
            leftCount = 0;
            rightCount = 0;
            durum = ILERLIYOR;
            Serial.println("Donus Bitti. Ileri Surus Basliyor.");
            delay(500); // Sistemin momentumu atması için yarım saniye es
            mpu.resetFIFO();
        } else {
            leftMotor.runContinuous(correction);
            rightMotor.runContinuous(-correction);
        }
    }
    
    // --- 3. DÜMDÜZ İLERİ GİDİŞ ---
    else if (durum == ILERLIYOR) {
        long ortalamaAdim = (abs(leftCount) + abs(rightCount)) / 2;
        
        if (ortalamaAdim >= hedefAdim) {
            leftMotor.stop();
            rightMotor.stop();
            durum = BEKLIYOR;
            Serial.println("Gorev Tamamlandi! Yeni Komut Bekleniyor.");
        } else {
            // Patinaj önleyici sınır
            if (correction > 25) correction = 25;
            if (correction < -25) correction = -25;
            
            int baseDrivingSpeed = SABIT_MIN_PWM + 20; 
            leftMotor.runContinuous(baseDrivingSpeed + correction);
            rightMotor.runContinuous(baseDrivingSpeed - correction);
        }
    }
}