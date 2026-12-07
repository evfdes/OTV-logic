#include <Arduino.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"
#include "navigation.h"
#include "sensors.h"

constexpr float MIDDLE_Y = 1.00f;

bool testReady = false;

void setup() {
    Serial.begin(9600);
    initDrivePins();
    setupSensors();
    setupFan();
    stopMoving();

    if (!Enes100.begin("Pyromaniacs", FIRE, MARKER_ID, ROOM_NUMBER)) {
        Serial.println("[FAILED] ENES100 could not initialize");
        return;
    }

    const unsigned long visionStart = micros();
    const float theta = Enes100.getTheta();
    const unsigned long visionTime = micros() - visionStart;
    Enes100.println(String("[VISION] getTheta took ") + String(visionTime) + " us");

    // Wait for vision and record whether the robot started at the bottom.
    // This does not approach the payload.
    setupNavigation();

    Enes100.println("[TEST] Obstacle-only test; skipping payload");

    testReady = true;
}

void loop() {
    bool success = false;

    const unsigned long visionStart = micros();
    const float theta = Enes100.getTheta();
    const unsigned long visionTime = micros() - visionStart;
    Enes100.println(String("[VISION] getTheta took ") + String(visionTime) + " us");

    if (testReady) {
        const int middleHeading = startedAtBottom() ? 90 : 270;

        Enes100.println("[TEST] Turning toward middle lane; heading=", middleHeading);

        success = rotateTo(middleHeading);

        if (success) {
            Enes100.println("[TEST] Moving to middle lane y=", MIDDLE_Y);
            success = moveTo(-1, MIDDLE_Y);
        }

        const unsigned long visionStart = micros();
        const float theta = Enes100.getTheta();
        const unsigned long visionTime = micros() - visionStart;
        Enes100.println(String("[VISION] getTheta took ") + String(visionTime) + " us");

        if (success) {
            Enes100.println("[TEST] Turning east toward obstacles");
            success = rotateTo(0);
        }

        if (success) {
            Enes100.println("[TEST] Beginning obstacle navigation");
            success = navigateObstacles();
        }
    }

    stopMoving();
    turnFanOff();

    Enes100.println(success ? "[TEST] Obstacle test passed" : "[TEST] Obstacle test failed");

    // Run once.
    while (true) {
        delay(1000);
    }
}