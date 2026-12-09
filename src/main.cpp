#ifdef OTV_OBSTACLE_TEST
#include "../tests/obstacle_test.cpp"
#else
#include <Arduino.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"
#include "navigation.h"
#include "sensors.h"

enum class MissionStage { PAYLOAD, EXTINGUISH, EXIT, OBSTACLES, DONE, FAILED };
MissionStage stage = MissionStage::PAYLOAD;

void setup() {
    Serial.begin(9600);
    initDrivePins();
    setupSensors();
    setupFan();
    stopMoving();

    Serial.println("[SETUP] Starting ENES100 connection");

    if (!Enes100.begin("Pyromaniacs", FIRE, MARKER_ID, ROOM_NUMBER)) {
        Serial.println("[FAILED] ENES100 could not initialize");
        stage = MissionStage::FAILED;
        return;
    }

    // begin() starts the connection task; setupNavigation() waits for vision.
    setupNavigation();
    Enes100.println("=========================================NEW RUN=========================================");
    Enes100.println("[SETUP] Ready to begin mission");
}

void loop() {
    switch (stage) {
        case MissionStage::PAYLOAD:
            Enes100.println("[STAGE] Approaching payload");
            stage = approachPayload() ? MissionStage::EXTINGUISH : MissionStage::FAILED;
            break;

        case MissionStage::EXTINGUISH:
            Enes100.println("[STAGE] Payload seated; extinguishing flames");
            stage = extinguishFlames() ? MissionStage::EXIT : MissionStage::FAILED;
            break;

        case MissionStage::EXIT:
            Enes100.println("[STAGE] Flames extinguished; leaving payload");
            stage = leavePayload() ? MissionStage::OBSTACLES : MissionStage::FAILED;
            break;

        case MissionStage::OBSTACLES:
            Enes100.println("[STAGE] Payload cleared; navigating obstacles");
            stage = navigateObstacles() ? MissionStage::DONE : MissionStage::FAILED;
            break;

        case MissionStage::DONE:
        case MissionStage::FAILED: {
            static bool reported = false;

            stopMoving();
            turnFanOff();

            if (!reported) {
                Enes100.println(stage == MissionStage::DONE ? "[DONE] Reached destination" : "[FAILED] Mission stopped; see previous stage");
                reported = true;
            }

            delay(100);
            break;
        }
    }
}
#endif
