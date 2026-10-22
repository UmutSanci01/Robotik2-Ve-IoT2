#include "RobotCore.h"
#include "Face.h"

// =================================================================
#define IS_BROKER false
#define ROBOT_ID 3
#define WIFI_CHANNEL 1
// =================================================================

const char* WIFI_SSID = "Umudo";
const char* WIFI_PASS = "9m4hqjjkj";
String FIREBASE_URL = "https://robot-kontrol-default-rtdb.firebaseio.com/";

RobotCore robot;
TaskHandle_t internetTask;

void internetTaskRoutine(void* parameter) {
    vTaskDelay(3000 / portTICK_PERIOD_MS);

    robot.startCloud(WIFI_SSID, WIFI_PASS, FIREBASE_URL, IS_BROKER, WIFI_CHANNEL, ROBOT_ID);

    for (;;) {
        robot.internetLoop();
        vTaskDelay(30 / portTICK_PERIOD_MS);
    }
}

void setup() {
    Serial.begin(115200);
    robot.begin();
    faceBegin();

    xTaskCreatePinnedToCore(internetTaskRoutine, "Internet_Task", 10000, NULL, 1, &internetTask, 0);
}

void loop() {
    robot.run();

    static unsigned long lastFaceDraw = 0;
    bool motionActive = robot.motorsRunning();
    int faceDelay = motionActive ? 100 : 15;

    if (millis() - lastFaceDraw > faceDelay) {
        faceUpdate(motionActive);
        lastFaceDraw = millis();
    }
    vTaskDelay(1 / portTICK_PERIOD_MS);
}