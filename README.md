# ESP32 Swarm Robot Firmware

[![LinkedIn](https://img.shields.io/badge/LinkedIn-Umut%20Sanc%C4%B1-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white)](https://www.linkedin.com/in/umut-sanc%C4%B1-990820363)

Keywords: ESP32 swarm robot, swarm robotics, robotics project, IoT robot, autonomous robot, embedded systems, ESP-NOW, Wi-Fi robot, Firebase robotics, Arduino ESP32, mobile robot, robot coordination, multi-agent robotics, smart robot, robotics engineering

This project contains the firmware for a cooperative ESP32-based swarm robot system. The main implementation is under the `SwarmRobotic/` folder and focuses on:

- ESP32 control and motion management
- encoder-based odometry
- MPU6050 inertial measurement for heading estimation
- Wi-Fi and ESP-NOW communication
- cloud/Firebase integration
- coordinated swarm behavior with leader/worker robot roles
- OLED face interface for user feedback

The `DEMO/` directory is not part of the active project firmware.

## Project Structure

```text
Codes/
├── DEMO/
├── SwarmRobotic/
│   ├── Face.cpp
│   ├── Face.h
│   ├── internet.cpp
│   ├── internet.h
│   ├── MotionController.cpp
│   ├── MotionController.h
│   ├── Motor.cpp
│   ├── Motor.h
│   ├── Odometry.cpp
│   ├── Odometry.h
│   ├── RobotCore.cpp
│   ├── RobotCore.h
│   ├── RobotMemory.cpp
│   ├── RobotMemory.h
│   ├── Swarm.ino
│   ├── SwarmPacket.h
│   └── ...
├── .vscode/
│   └── c_cpp_properties.json
├── README.md
└── ...
```

## Main Components

### `Swarm.ino`
Entry point for the robot firmware. It initializes the robot, starts the face interface, and launches the internet/network task on a dedicated core.

### `RobotCore.h` / `RobotCore.cpp`
Core state machine for the robot. This layer handles:

- robot state transitions
- target yaw and distance control
- waiting and coordination phases
- swarm packet handling
- cloud command processing

### `MotionController.*`
Controls left/right motor motion, turning, straight motion, and smoothing behavior.

### `Odometry.*`
Tracks encoder steps and estimates traveled distance. Used for dead-reckoning and movement validation.

### `Motor.*`
Low-level motor driver abstraction with PWM and direction control.

### `internet.*`
Responsible for:

- Wi-Fi connection
- ESP-NOW packet transmission and receiving
- Firebase/cloud data communication
- leader/robot broadcast logic

### `RobotMemory.*`
Stores calibration and runtime values such as drift, efficiency factors, and motor calibration settings using the ESP32 `Preferences` API.

### `Face.*`
Handles the OLED display face animation and the robot’s reactive visual/sensor behavior.

## Hardware Overview

This firmware is designed for an ESP32-based mobile robot with:

- 2 brushed DC motors
- rotary encoders on both wheels
- MPU6050 IMU
- ESP32 development board
- Wi-Fi connectivity for cloud access
- ESP-NOW for local robot-to-robot communication
- optional OLED face display and sensors

## Typical Robot Workflow

1. Robot boots and initializes motors, sensors, and network services.
2. Wi-Fi is connected and the cloud manager is started.
3. ESP-NOW receives or broadcasts swarm packets.
4. The robot follows its state machine:
   - `IDLE`
   - `ROTATING`
   - `TURN_CONTROL`
   - `MOVING_FORWARD`
   - `FORWARD_CONTROL`
   - `WAIT_FOR_SWARM`
   - `CALIBRATION_MODE`
5. If a swarm command is received, robots align orientation, wait for the formation, then advance together.

## Configuration Before Upload

Edit the constants in `SwarmRobotic/Swarm.ino` to match your setup:

```cpp
#define IS_BROKER false
#define ROBOT_ID 3
#define WIFI_CHANNEL 1

const char* WIFI_SSID = "WifiNetwork";
const char* WIFI_PASS = "******";
String FIREBASE_URL = "https://my-project-default-rtdb.firebaseio.com/";
```

Important:

- Replace the Wi-Fi SSID and password with your own network credentials.
- Set the correct `ROBOT_ID` for each robot.
- Set `IS_BROKER` to `true` only for the leader device.
- Update the Firebase URL if your database is different.

## Arduino / ESP32 Setup

This project targets the ESP32 Arduino core.

Required tools:

- Arduino IDE or VS Code + C/C++ extension
- ESP32 board package installed via Boards Manager
- ESP32 USB drivers and serial port configured

The project configuration has been updated to use the installed ESP32 board package under the local Arduino15 directory, and the IntelliSense config was corrected so the Arduino core headers resolve correctly.

## VS Code C++ Include Fix

The project includes a VS Code configuration at:

- `.vscode/c_cpp_properties.json`

This file was corrected to reference the actual ESP32 SDK path so headers such as `Arduino.h` and `FreeRTOS.h` resolve properly.

## Build Notes

- The main working robot firmware is in `SwarmRobotic/`.
- Use the Arduino framework for ESP32 and compile for the correct ESP32 board variant.
- If a different ESP32 board is used, verify the selected board and pin mapping.

## Recommended Workflow

1. Open the `SwarmRobotic` sketch in the Arduino IDE or a compatible editor.
2. Select the target ESP32 board and port.
3. Confirm Wi-Fi and Firebase settings.
4. Compile and upload to the robot hardware.
5. Validate motor direction, encoder counts, heading, and swarm coordination.

## Notes

This project is a research/education firmware for swarm robotics. It uses a combination of:

- low-level hardware control
- sensor calibration
- local wireless packet exchange
- network-based coordination

It is suitable for experimentation and iterative tuning of movement, turn control, and swarm synchronization.

## License

This repository does not currently declare a formal license. If you plan to distribute or reuse the code, add an appropriate open-source license before publication.
