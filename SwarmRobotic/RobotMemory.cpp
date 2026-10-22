#include "RobotMemory.h"

void RobotMemory::begin() {
    prefs.begin("robot_memory", false);
}

float RobotMemory::getYawDrift() { return prefs.getFloat("yaw_drift", 10.0); }
void RobotMemory::setYawDrift(float value) { prefs.putFloat("yaw_drift", value); }

float RobotMemory::getDistanceDrift() { return prefs.getFloat("distance_drift", 5.0); }
void RobotMemory::setDistanceDrift(float value) { prefs.putFloat("distance_drift", value); }

float RobotMemory::getEfficiencyFactor() { return prefs.getFloat("efficiency_factor", 1.0); }
void RobotMemory::setEfficiencyFactor(float value) { prefs.putFloat("efficiency_factor", value); }

int RobotMemory::getMotorStartPwm() { return prefs.getInt("start_pwm", 100); }
void RobotMemory::setMotorStartPwm(int value) { prefs.putInt("start_pwm", value); }