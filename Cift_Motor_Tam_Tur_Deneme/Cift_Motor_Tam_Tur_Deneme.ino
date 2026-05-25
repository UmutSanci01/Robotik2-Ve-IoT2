#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Motor.h" 

const int LEFT_ENC_PIN = 23;
const int RIGHT_ENC_PIN = 32;
const unsigned long DEBOUNCE_DELAY = 2000; 

volatile long leftCount = 0;
volatile int leftDir = 0;
volatile long rightCount = 0;
volatile int rightDir = 0;

Motor leftMotor(26, 25, &leftCount, &leftDir);
Motor rightMotor(18, 19, &rightCount, &rightDir);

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
void IRAM_ATTR dmpDataReady() {
    mpuInterrupt = true;
}

void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    unsigned long now = micros();
    if (now - lastMicros > DEBOUNCE_DELAY) {
        leftCount += leftDir;
        lastMicros = now;
    }
}

void IRAM_ATTR rightISR() {
    static unsigned long lastMicros = 0;
    unsigned long now = micros();
    if (now - lastMicros > DEBOUNCE_DELAY) {
        rightCount += rightDir;
        lastMicros = now;
    }
}

int systemMinPWM = 0;

void calibrateMinimumPower() {
    Serial.println(F("\n--- MIN PWM KALIBRASYONU BASLIYOR ---"));
    Serial.println(F("Guc yavasca artiriliyor..."));
    
    leftCount = 0;
    rightCount = 0;
    
    int testPWM = 50; 
    int leftFoundPWM = 0;
    int rightFoundPWM = 0;
    
    bool leftDone = false;
    bool rightDone = false;

    while (!leftDone || !rightDone) {
        if (!leftDone) {
            leftMotor.runContinuous(testPWM);
            if (abs(leftCount) > 0) { 
                leftFoundPWM = testPWM;
                leftDone = true;
                leftMotor.stop();
                Serial.printf("-> Sol motor ILK ADIMI atti! PWM: %d\n", leftFoundPWM);
            }
        }

        if (!rightDone) {
            rightMotor.runContinuous(testPWM);
            if (abs(rightCount) > 0) { 
                rightFoundPWM = testPWM;
                rightDone = true;
                rightMotor.stop();
                Serial.printf("-> Sag motor ILK ADIMI atti! PWM: %d\n", rightFoundPWM);
            }
        }

        testPWM++;
        delay(60); 
        
        if (testPWM > 255) {
            Serial.println(F("HATA: Motorlar donmedi! Varsayilan guvenli tork ataniyor."));
            if (!leftDone) leftFoundPWM = 130;
            if (!rightDone) rightFoundPWM = 130;
            break;
        }
    }

    leftMotor.stop();
    rightMotor.stop();

    systemMinPWM = max(leftFoundPWM, rightFoundPWM) + 5; 

    Serial.printf("\nKALIBRASYON TAMAMLANDI! Ortak Kalkis PWM Degeri: %d\n", systemMinPWM);
    Serial.println(F("---------------------------------------\n"));

    leftMotor.setMinPWM(systemMinPWM);
    rightMotor.setMinPWM(systemMinPWM);
}

void setup() {
    Wire.begin(17, 5);
    Wire.setClock(400000); 
    
    Serial.begin(115200);

    pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
    pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightISR, CHANGE);
    
    leftMotor.begin();
    rightMotor.begin();

    Serial.println(F("DMP Baslatiliyor..."));
    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    
    devStatus = mpu.dmpInitialize();

    // Sizin MPU6050 kalibrasyon değerleriniz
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
    } else {
        Serial.print(F("DMP Hatasi: "));
        Serial.println(devStatus);
    }

    delay(1000);
    calibrateMinimumPower();
    
    Serial.println(F("3 Saniye Icinde Yumusak ve Kesintisiz Duz Surus Baslayacak..."));
    delay(3000);
}

// --- YUMUŞAK İZLEME (LINE FOLLOWING) PID KATSAYILARI ---
// Eskisine göre çok daha sakin ve kararlı çalışması için ayarlandı.
float Kp_Y = 1.5; 
float Ki_Y = 0.0; 
float Kd_Y = 0.8; // Salınımı ve yalpalamayı yutacak olan frenleme katsayısı

float targetYaw = 0.0; 
float integralYaw = 0.0;
float lastErrorYaw = 0.0;

void loop() {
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

    // --- KİLİT NOKTA: DÜZELTME SINIRLAMASI (SATURATION LIMIT) ---
    // Robot rotadan çok çıksa bile maksimum +- 25 PWM farkla dönecek.
    // Bu sayede asla şiddetli patinaj çekip yalpalamayacak, yavaşça çizgiye kayacak.
    if (correction > 25) correction = 25;
    if (correction < -25) correction = -25;

    // Rahat bir seyir hızı (Sürtünmeyi yenen minimum gücün biraz üstü)
    int baseDrivingSpeed = systemMinPWM + 20; 

    // Her iki tekerlek aynı anda dönüyor, sadece aralarında en fazla 25 PWM'lik yumuşak bir fark oluşuyor
    int leftSpeed = baseDrivingSpeed + correction;
    int rightSpeed = baseDrivingSpeed - correction;

    leftMotor.runContinuous(leftSpeed);
    rightMotor.runContinuous(rightSpeed);

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 150) {
        Serial.printf("Aci: %.2f | Hata: %.2f | Duzeltme: %d | Sol_Pwm: %d | Sag_Pwm: %d\n", 
                       yawDegrees, errorYaw, correction, leftSpeed, rightSpeed);
        lastPrint = millis();
    }
}