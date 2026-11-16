#include <Arduino.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"
#include "navigation.h"
#include "sensors.h"

// Minimal high-level state machine. Existing drive/motion functions are retained.
enum class MissionStage { PAYLOAD, EXTINGUISH, EXIT, OBSTACLES, DONE, FAILED };
MissionStage stage = MissionStage::PAYLOAD;

void setup() {
    Serial.begin(9600);
    initDrivePins();
    setupSensors();
    setupFan();
    if (!Enes100.begin("Pyromaniacs", FIRE, MARKER_ID, ROOM_NUMBER))
        Serial.println("No vision initialization; using timed fallback.");
    setupNavigation();
    startRunTimer();
    Serial.println(startedAtBottom() ? "Lower start" : "Upper start");
}

void loop() {
    switch (stage) {
        case MissionStage::PAYLOAD:
            stage = approachPayload() ? MissionStage::EXTINGUISH : MissionStage::FAILED;
            break;
        case MissionStage::EXTINGUISH:
            stage = extinguishFlames() ? MissionStage::EXIT : MissionStage::FAILED;
            break;
        case MissionStage::EXIT:
            stage = leavePayload() ? MissionStage::OBSTACLES : MissionStage::FAILED;
            break;
        case MissionStage::OBSTACLES:
            stage = navigateObstacles() ? MissionStage::DONE : MissionStage::FAILED;
            break;
        case MissionStage::DONE:
        case MissionStage::FAILED:
            stopMoving();
            turnFanOff();
            delay(100);
            break; // Never restart the mission automatically.
    }
}
