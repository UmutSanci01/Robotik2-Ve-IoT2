#include "RobotCore.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Motor.h"
#include "internet.h"
#include "RobotMemory.h"
#include "Odometry.h"
#include "MotionController.h"
#include "SwarmPacket.h"

extern volatile bool newPacketAvailable;
extern volatile SwarmPacket latestPacket;

const int FIXED_MIN_PWM = 170;

volatile long leftCount = 0;
volatile int leftDir = 0;
volatile long rightCount = 0;
volatile int rightDir = 0;

Motor leftMotorObj(19, 18, &leftCount, &leftDir);
Motor rightMotorObj(25, 26, &rightCount, &rightDir);
Odometry odometry(32, 23);
MotionController motionController(leftMotorObj, rightMotorObj, FIXED_MIN_PWM);

RobotMemory memory;
InternetManager* cloudSystem = nullptr;

MPU6050 mpu;
#define INTERRUPT_PIN 27
bool dmpReady = false;
uint8_t fifoBuffer[64];
uint16_t packetSize;
Quaternion q;
VectorFloat gravity;
float ypr[3];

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
    state = IDLE;
    targetYaw = 0.0;
    lastErrorYaw = 0.0;
    targetDistanceCm = 0.0;
    targetStepCount = 0;
    lastInternetCheck = 0;
    yawDegrees = 0.0;
    holdTimer = 0;
}

void RobotCore::begin() {
    Wire.begin(17, 5);
    Wire.setClock(400000);

    motionController.setEfficiencyFactor(1.0);
    odometry.begin(leftISR, rightISR);
    motionController.begin();

    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);
    if (mpu.dmpInitialize() == 0) {
        mpu.setXGyroOffset(220);
        mpu.setYGyroOffset(76);
        mpu.setZGyroOffset(-85);
        mpu.setZAccelOffset(1788);
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        mpu.setDMPEnabled(true);
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        Serial.println("Mechanical layer ready. Rough force and swarm mode active.");
    }
}

void RobotCore::startCloud(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int channel, int robotId) {
    isBrokerDevice = isBroker;
    myRobotId = robotId;
    cloudSystem = new InternetManager(ssid, pass, firebaseUrl, isBroker, channel);
    cloudSystem->init();
}

void RobotCore::internetLoop() {
    if (cloudSystem == nullptr) return;
    cloudSystem->loop();

    if (millis() - lastInternetCheck > 2000) {
        lastInternetCheck = millis();

        if (isBrokerDevice) {
            float currentX, currentY, currentAngle;
            getCurrentState(currentX, currentY, currentAngle);
            cloudSystem->sendData("robot/konum", "x", (int)currentX);
            cloudSystem->sendData("robot/konum", "y", (int)currentY);
            cloudSystem->sendData("robot/konum", "aci", (int)currentAngle);

            if (state == IDLE) {
                if (cloudSystem->readInt("robot/komut/yeni_komut") == 1) {
                    float commandAngle = cloudSystem->readFloat("robot/komut/aci");
                    float commandDistance = cloudSystem->readFloat("robot/komut/mesafe");
                    cloudSystem->sendData("robot/komut", "yeni_komut", 0);

                    readyRobots[1] = false;
                    readyRobots[2] = false;
                    readyRobots[3] = false;

                    SwarmPacket packet;
                    packet.msgType = 1;
                    packet.targetYaw = commandAngle;
                    packet.targetDistance = commandDistance;
                    cloudSystem->broadcastPacket(packet);

                    appointmentAngle = commandAngle;
                    appointmentDistance = commandDistance;
                    appointmentTime = millis() + 2000;
                    state = APPOINTMENT_WAITING;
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

    if (newPacketAvailable) {
        if (latestPacket.msgType == 1 && state == IDLE && !isBrokerDevice) {
            readyRobots[1] = false;
            readyRobots[2] = false;
            readyRobots[3] = false;
            appointmentAngle = latestPacket.targetYaw;
            appointmentDistance = latestPacket.targetDistance;
            appointmentTime = millis() + 2000;
            state = APPOINTMENT_WAITING;
        } else if (latestPacket.msgType == 2) {
            readyRobots[latestPacket.senderId] = true;
            Serial.printf(">>> Robot %d completed turn and is waiting in formation...\n", latestPacket.senderId);
        }
        newPacketAvailable = false;
    }

    float errorYaw = targetYaw - yawDegrees;
    if (errorYaw > 180.0) errorYaw -= 360.0;
    else if (errorYaw < -180.0) errorYaw += 360.0;

    if (state == IDLE) stateIdle();
    else if (state == APPOINTMENT_WAITING) {
        motionController.stop();
        if (millis() >= appointmentTime) {
            targetYaw += appointmentAngle;
            if (targetYaw > 180.0) targetYaw -= 360.0;
            else if (targetYaw < -180.0) targetYaw += 360.0;

            targetDistanceCm = appointmentDistance;
            targetStepCount = (long)(targetDistanceCm / stepsPerCm);
            mpu.resetFIFO();

            float instantError = targetYaw - yawDegrees;
            if (instantError > 180.0) instantError -= 360.0;
            else if (instantError < -180.0) instantError += 360.0;

            if (abs(instantError) <= 4.0) {
                odometry.reset();
                state = MOVING_FORWARD;
            } else {
                state = ROTATING;
            }
        }
    } else if (state == ROTATING) stateRotating(errorYaw);
    else if (state == TURN_CONTROL) stateTurnControl(errorYaw);
    else if (state == MOVING_FORWARD) stateMovingForward(errorYaw);
    else if (state == WAIT_FOR_SWARM) stateWaitForSwarm();
    else if (state == FORWARD_CONTROL) stateForwardControl();
    else if (state == CALIBRATION_MODE) stateCalibration();
}

void RobotCore::stateIdle() {
    motionController.stop();
}

void RobotCore::stateRotating(float errorYaw) {
    float absError = abs(errorYaw);

    if (absError <= 4.0) {
        motionController.stop();
        state = TURN_CONTROL;
        holdTimer = millis();
    } else {
        int turnSpeed;
        if (absError > 40.0) turnSpeed = 230;
        else if (absError > 15.0) turnSpeed = 190;
        else turnSpeed = 175;

        motionController.turnInPlace(turnSpeed, (errorYaw > 0));
    }
}

void RobotCore::stateTurnControl(float errorYaw) {
    motionController.stop();

    if (millis() - holdTimer > 300) {
        if (abs(errorYaw) <= 5.0) {
            Serial.printf(">>> [TURN COMPLETE] Waiting for swarm...\n");
            readyRobots[myRobotId] = true;

            SwarmPacket packet;
            packet.msgType = 2;
            packet.senderId = myRobotId;
            cloudSystem->broadcastPacket(packet);

            state = WAIT_FOR_SWARM;
        } else {
            state = ROTATING;
        }
    }
}

void RobotCore::stateWaitForSwarm() {
    motionController.stop();

    if (readyRobots[1] && readyRobots[2] && readyRobots[3]) {
        Serial.println(">>> SWARM READY! Forward advance begins!");

        readyRobots[1] = false;
        readyRobots[2] = false;
        readyRobots[3] = false;

        odometry.reset();
        mpu.resetFIFO();
        state = MOVING_FORWARD;
    }
}

void RobotCore::stateMovingForward(float errorYaw) {
    long averageStep = odometry.getAverageStep();
    if (targetDistanceCm == 0) {
        motionController.stop();
        state = IDLE;
        return;
    }

    if (averageStep >= targetStepCount) {
        motionController.stop();
        state = FORWARD_CONTROL;
        holdTimer = millis();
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
            motionController.moveStraightRaw(baseSpeed);
        }
    }
}

void RobotCore::stateForwardControl() {
    motionController.stop();
    if (millis() - holdTimer > 300) {
        Serial.println(">>> [TASK COMPLETE] Target reached. Swarm is waiting...");
        state = IDLE;
    }
}

void RobotCore::stateCalibration() {
    // calibration idle
}