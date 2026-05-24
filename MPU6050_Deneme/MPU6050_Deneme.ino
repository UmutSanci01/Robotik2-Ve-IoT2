#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"

// MPU6050 nesnesini oluşturuyoruz
MPU6050 mpu;

// INT pinini ESP32'de bağladığımız GPIO numarası
#define INTERRUPT_PIN 19  

// Durum değişkenleri
bool dmpReady = false;  
uint8_t mpuIntStatus;   
uint8_t devStatus;      
uint16_t packetSize;    
uint8_t fifoBuffer[64]; 

// Yönelim değişkenleri
Quaternion q;           // [w, x, y, z] quaternion (Uzay vektörü)
VectorFloat gravity;    // [x, y, z] yerçekimi vektörü
float ypr[3];           // [yaw, pitch, roll] açıları

// Kesme bayrağı (Interrupt tetiklendiğinde true olur)
// ESP32'de kesme fonksiyonları belleğin hızlı bölümünde (IRAM) çalışmalıdır
volatile bool mpuInterrupt = false;
void IRAM_ATTR dmpDataReady() {
    mpuInterrupt = true;
}

void setup() {
    // I2C pinlerimiz (D21 = SDA, D22 = SCL)
    Wire.begin(21, 22);
    Wire.setClock(400000); // 400kHz Yüksek Hızlı I2C
    
    Serial.begin(115200);
    while (!Serial);

    Serial.println(F("I2C cihazlari baslatiliyor..."));
    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);

    Serial.println(F("DMP (Dijital Hareket Islemcisi) baslatiliyor..."));
    devStatus = mpu.dmpInitialize();

    // Sensör hassasiyet ofsetleri (İleride kalibre edildiğinde buraya kendi değerlerinizi yazacaksınız)
    mpu.setXGyroOffset(220);
    mpu.setYGyroOffset(76);
    mpu.setZGyroOffset(-85);
    mpu.setZAccelOffset(1788); 

    // devStatus 0 ise DMP başarıyla başlatılmış demektir
    if (devStatus == 0) {
        // Otomatik kalibrasyon (Sensör ilk açıldığında düz bir zeminde olmalıdır)
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        
        mpu.setDMPEnabled(true);

        // ESP32'nin Kesme (Interrupt) pimini aktifleştiriyoruz
        Serial.println(F("Kesme (Interrupt) aktif ediliyor..."));
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();

        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.println(F("DMP Hazir! Otonom sistem veri bekliyor..."));
    } else {
        Serial.print(F("DMP Hatasi (Kodu: "));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
}

void loop() {
    // DMP hazır değilse hiçbir şey yapma
    if (!dmpReady) return;

    // DMP'den en güncel veri paketini çekiyoruz
    // Bu yeni kütüphane versiyonu FIFO taşmalarını otomatik yönetir
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        
        // Ham veriyi Quaternion ve Euler açılarına dönüştürüyoruz
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

        // Radyan olarak gelen verileri Dereceye (* 180/PI) çevirip ekrana basıyoruz
        Serial.print("Yaw: ");
        Serial.print(ypr[0] * 180/M_PI);
        Serial.print("\tPitch: ");
        Serial.print(ypr[1] * 180/M_PI);
        Serial.print("\tRoll: ");
        Serial.println(ypr[2] * 180/M_PI);
    }
}