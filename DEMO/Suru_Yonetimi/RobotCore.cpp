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

// --- ENKODER KESME (INTERRUPT) FONKSİYONLARI ---
void IRAM_ATTR leftISR() {
    static unsigned long lastMicros = 0;
    // 1 milisaniye (1000 mikrosaniye) debounce koruması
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
    targetYaw = 0.0; lastErrorYaw = 0.0; lastControl = 0;
    hedefMesafeCM = 0.0; hedefAdim = 0;
    sonInternetKontrol = 0; 
    yawDegrees = 0.0;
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
        Serial.println("Mekanik Katman Hazir. Sabit Istikrar Modu Aktif.");
    }
}

// --- ÇEKİRDEK 0 TARAFINDAN ÇAĞIRILACAK İNTERNET BAŞLATICISI ---
void RobotCore::bulutBaslat(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int kanal) {
    isBrokerDevice = isBroker;
    bulutSistemi = new InternetManager(ssid, pass, firebaseUrl, isBroker, kanal);
    bulutSistemi->init();
    Serial.println("Sürü Haberleşme Ağı Başlatıldı.");
}

// --- ÇEKİRDEK 0'DA DÖNECEK ASIL AĞ TRAFİĞİ ---
void RobotCore::internetDongusu() {
    if (bulutSistemi == nullptr) return;
    bulutSistemi->loop(); 

    if (millis() - sonInternetKontrol > 2000) {
        sonInternetKontrol = millis();

        // 1. SADECE LİDER (BROKER) FİREBASE İLE KONUŞUR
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

                    // 2. LİDER SÜRÜ PAKETİNİ HAZIRLAR VE HAVAYA FIRLATIR
                    SwarmPacket paket;
                    paket.msgType = 1;
                    paket.targetYaw = okunanAci;
                    paket.targetMesafe = okunanMesafe;
                    bulutSistemi->espNowYayinla(paket); // Askerlere emir gitti!

                    // 3. LİDER KENDİ ALARMINI KURAR (2 Saniye Sonraya Randevu)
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

    // --- ASKERLERİN (CLIENT) EMİR DİNLEME NOKTASI ---
    // Eğer internetten değil, telsizden (ESP-NOW) yeni bir paket düştüyse:
    if (!isBrokerDevice && yeniPaketVar) {
        if (sonGelenPaket.msgType == 1 && durum == BEKLIYOR) {
            randevuAci = sonGelenPaket.targetYaw;
            randevuMesafe = sonGelenPaket.targetMesafe;
            // Biz de 2 saniye sonraya alarm kuruyoruz!
            randevuZamani = millis() + 2000; 
            durum = RANDEVU_BEKLIYOR;
        }
        yeniPaketVar = false; // Paketi okuduk, bayrağı indir
    }

    uint32_t now = millis();
    if (now - lastControl < 20) return; 
    lastControl = now;

    float errorYaw = targetYaw - yawDegrees;
    if (errorYaw > 180.0) errorYaw -= 360.0;
    else if (errorYaw < -180.0) errorYaw += 360.0;

    // --- DURUM YÖNETİMİ ---
    if (durum == BEKLIYOR) stateBekliyor();
    else if (durum == RANDEVU_BEKLIYOR) {
        hareket.dur(); // Alarm çalana kadar kımıldama!
        
        if (millis() >= randevuZamani) {
            // ALARM ÇALDI! HÜCUM VAKTİ! (3 Robot da bu satıra aynı milisaniyede girer)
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
    else if (durum == ILERLIYOR) stateIlerliyor(errorYaw);
    else if (durum == KALIBRASYON_MODU) stateKalibrasyon();
}

void RobotCore::stateBekliyor() {
    // ARTIK İÇİNDE İNTERNET YOK! 
    // Çekirdek 0 durum değişkenini değiştirene kadar motorları kilitli tutar, CPU'yu yormaz.
    hareket.dur(); 
}

void RobotCore::stateDonuyor(float errorYaw) {
    float absError = abs(errorYaw);

    // 1. ERKEN FREN VE ATALET PAYI
    // 170 PWM'in getirdiği fiziksel savrulmayı (kaymayı) hesaba katıyoruz.
    // Motorları hedefe 4 derece kala değil, 7-8 derece kala tamamen kapatıyoruz!
    // Robot zaten fiziksel olarak kayarak hedefin merkezine (0-3 derece arasına) kendiliğinden oturacaktır.
    if (absError <= 7.0) {
        hareket.dur(); 
        odometri.sifirla();
        durum = ILERLIYOR;
        mpu.resetFIFO();
        return;
    }

    // 2. VİTES KUTUSU
    // Hedefe 20 dereceden uzaksa agresif (210 PWM), yakınsa sınırda (170 PWM) vur.
    int turnSpeed = (absError > 20.0) ? (SABIT_MIN_PWM + 40) : SABIT_MIN_PWM;
    
    hareket.noktadaDon(turnSpeed, (errorYaw > 0)); 
}

void RobotCore::stateIlerliyor(float errorYaw) {
    long ortalamaAdim = odometri.getOrtalamaAdim();
    if (hedefMesafeCM == 0) { hareket.dur(); durum = BEKLIYOR; return; }

    if (ortalamaAdim >= hedefAdim) {
        hareket.dur();
        Serial.println(">>> Hedefe Varildi.");
        durum = BEKLIYOR; 
    } else {
        int baseSpeed = SABIT_MIN_PWM + 50; 
        float Kp_Duz = 4.0;
        int correction = constrain((int)(Kp_Duz * errorYaw), -40, 40); 
        hareket.duzGit(baseSpeed, correction);
    }
}

void RobotCore::stateKalibrasyon() {
    // Kalibrasyon kodunun gövdesi (Aşama 0 ve Aşama 1) bir önceki halinin aynısı olarak kalacak...
}