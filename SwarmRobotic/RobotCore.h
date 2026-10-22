#ifndef ROBOTCORE_H
#define ROBOTCORE_H

#include <Arduino.h>

enum RobotState {
    IDLE,
    ROTATING,
    TURN_CONTROL,
    MOVING_FORWARD,
    FORWARD_CONTROL,
    CALIBRATION_MODE,
    APPOINTMENT_WAITING,
    WAIT_FOR_SWARM
};

class RobotCore {
private:
    RobotState state;
    float targetYaw;
    float lastErrorYaw;
    float targetDistanceCm;
    long targetStepCount;
    uint32_t lastInternetCheck;
    float yawDegrees;
    int actualMinPwm;
    int calibrationStage;
    int testPwm;
    const float stepsPerCm = 1.068;
    float posX = 0.0;
    float posY = 0.0;

    uint8_t myRobotId;

    uint32_t appointmentTime;
    float appointmentAngle;
    float appointmentDistance;
    bool isBrokerDevice;
    bool readyRobots[4] = {false, false, false, false};

    uint32_t holdTimer;

    void stateIdle();
    void stateRotating(float errorYaw);
    void stateTurnControl(float errorYaw);
    void stateMovingForward(float errorYaw);
    void stateForwardControl();
    void stateCalibration();
    void stateWaitForSwarm();

public:
    RobotCore();

    void begin();
    void startCloud(const char* ssid, const char* pass, const String& firebaseUrl, bool isBroker, int channel, int robotId);
    void internetLoop();
    void run();

    bool motorsRunning() {
        return (state == ROTATING || state == TURN_CONTROL || state == MOVING_FORWARD || state == FORWARD_CONTROL || state == CALIBRATION_MODE);
    }

    void getCurrentState(float& x, float& y, float& angle) {
        x = posX;
        y = posY;
        angle = yawDegrees;
    }

    float getX() { return posX; }
    float getY() { return posY; }
    float getAngle() { return yawDegrees; }

    void setPosition(float x, float y) {
        posX = x;
        posY = y;
    }
};

#endif