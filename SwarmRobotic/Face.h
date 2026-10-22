#ifndef FACE_H
#define FACE_H

#include <Arduino.h>

// Initialize the OLED face, sound, touch, and LDR system.
// IMPORTANT: call this only after Wire.begin(17, 5) has been invoked in robot.begin().
void faceBegin();

// Call this inside loop() alongside robot.run().
// It does not use delay() and does not block the robot control loop.
// If motorsRunning is true, the sleep/lazy modes are disabled and the face displays a more active expression.
void faceUpdate(bool motorsRunning = false);

#endif
