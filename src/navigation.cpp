#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "navigation.h"
#include "sensors.h"

namespace {
    bool startBottom = false;

    void printPosition() {
        Enes100.println("[POSE] x=", Enes100.getX(), " y=", Enes100.getY(), " heading=", getThetaDegrees());
    }

    bool enterLane(float y) {
        Enes100.println("[LANE] Moving to y=", y);

        // moveTo() drives along the current heading, so turn first.
        if (y > Enes100.getY()) {
            if (!rotateTo(90)) return false;
        } else if (y < Enes100.getY()) {
            if (!rotateTo(270)) return false;
        }

        if (!moveTo(-1, y)) return false;
        if (!rotateTo(0)) return false;

        printPosition();
        return true;
    }

    bool obstacleAhead() {
        int blockedReadings = 0;

        for (int sample = 0; sample < 3; ++sample) {
            const int distance = getFrontDistance();

            Enes100.println("[SONAR] Sample ", sample + 1, ": ", distance, " cm (-1 = no reliable echo)");

            if (distance >= 0 && distance <= OBSTACLE_DETECTION_CM) {
                ++blockedReadings;
            }
        }

        // Scan only at the fixed positions, within the sensors' useful range.
        // Two detections confirm an obstacle; missing echoes are not distances.
        const bool blocked = blockedReadings >= 2;

        Enes100.println(blocked ? "[SONAR] Lane BLOCKED" : "[SONAR] No repeated obstacle detection; using lane");
        return blocked;
    }
}

void setupNavigation() {
    stopMoving();
    Serial.println("[VISION] Waiting for connection and visible marker");

    while (!Enes100.isConnected() || !Enes100.isVisible()) {
        delay(20);
    }

    startBottom = Enes100.getY() < 1.0f;

    Enes100.println(startBottom ? "[START] Bottom start; using upper payload" : "[START] Top start; using lower payload");
    printPosition();
}

bool startedAtBottom() {
    return startBottom;
}

bool turnToPayload() {
    const int heading = startBottom ? 90 : 270;

    Enes100.println("[PAYLOAD] Facing approach row at heading ", heading);
    return rotateTo(heading);
}

bool approachPayload() {
    const float approachY = startBottom ? UPPER_APPROACH_Y : LOWER_APPROACH_Y;
    const float stageX = startBottom ? UPPER_STAGE_X : LOWER_STAGE_X;
    const float stageY = startBottom ? UPPER_STAGE_Y : LOWER_STAGE_Y;
    const int payloadHeading = startBottom ? 135 : 315;

    Enes100.println("[PAYLOAD] Moving vertically to approach row y=", approachY);

    if (!turnToPayload()) return false;
    if (!moveTo(-1, approachY)) return false;

    // Establish the diagram's (0.50, approachY) waypoint if starting x varies.
    if (Enes100.getX() != APPROACH_X) {
        Enes100.println("[PAYLOAD] Aligning approach waypoint x=", APPROACH_X);

        if (!rotateTo(Enes100.getX() < APPROACH_X ? 0 : 180)) return false;
        if (!moveTo(APPROACH_X, -1)) return false;
    }

    Enes100.println("[PAYLOAD] Moving sideways to staging x=", stageX);

    if (!rotateTo(startBottom ? 0 : 180)) return false;
    if (!moveTo(stageX, -1)) return false;

    Enes100.println("[PAYLOAD] Moving vertically to staging y=", stageY);

    if (!rotateTo(startBottom ? 90 : 270)) return false;
    if (!moveTo(-1, stageY)) return false;
    if (!rotateTo(payloadHeading)) return false;

    printPosition();

    // Either KW12-3 switch ends the diagonal approach.
    Enes100.println("[PAYLOAD] Advancing until either contact switch is pressed");

    while (!isPayloadTouched()) {
        moveForward();
        delay(10);
    }

    const unsigned long contactTime = millis();

    Enes100.println("[PAYLOAD] Contact detected; seating for ", SEATING_TIME_MS, " ms");

    while (millis() - contactTime < SEATING_TIME_MS) {
        moveForward();
        delay(10);
    }

    stopMoving();
    Enes100.println("[PAYLOAD] Seating complete; motors stopped");

    return true;
}

bool leavePayload() {
    Enes100.println("[EXIT] Reversing diagonally away from payload");

    if (startBottom) {
        // Upper payload: reverse southeast, move east, then south.
        if (!rotateTo(135)) return false;
        if (!moveTo(UPPER_STAGE_X, UPPER_STAGE_Y, true)) return false;

        Enes100.println("[EXIT] Moving east to clear upper payload");

        if (!rotateTo(0)) return false;
        if (!moveTo(PAYLOAD_CLEARANCE_X, -1)) return false;

        Enes100.println("[EXIT] Moving south into middle lane");

        if (!rotateTo(270)) return false;
        if (!moveTo(-1, MIDDLE_LANE_Y)) return false;
    } else {
        // Lower payload: reverse northwest, north, then east.
        if (!rotateTo(315)) return false;
        if (!moveTo(LOWER_STAGE_X, LOWER_STAGE_Y, true)) return false;

        Enes100.println("[EXIT] Facing south; reversing north into middle lane");

        if (!rotateTo(270)) return false;
        if (!moveTo(-1, MIDDLE_LANE_Y, true)) return false;

        Enes100.println("[EXIT] Facing west; reversing east to clearance x");

        if (!rotateTo(180)) return false;
        if (!moveTo(PAYLOAD_CLEARANCE_X, -1, true)) return false;

        Enes100.println("[EXIT] Turning 180 degrees to face obstacles");
    }

    if (!rotateTo(0)) return false;

    Enes100.println("[EXIT] Payload cleared; facing east in middle lane");
    printPosition();

    return true;
}

bool navigateObstacles() {
    Enes100.println("[OBSTACLES] Using middle and bottom lanes only");

    if (!enterLane(MIDDLE_LANE_Y)) return false;

    float lane = MIDDLE_LANE_Y;

    for (int column = 0; column < 2; ++column) {
        Enes100.println("[OBSTACLES] Approaching column ", column + 1, " in lane y=", lane);

        if (!rotateTo(0)) return false;

        // Column 1's exit and column 2's scan share x=1.90. Do not request
        // an eastward move to a scan coordinate already reached or passed.
        if (Enes100.getX() < OBSTACLE_SCAN_X_M[column]) {
            if (!moveTo(OBSTACLE_SCAN_X_M[column], -1)) return false;
        } else {
            Enes100.println("[OBSTACLES] Already at scan position; retaining current x=", Enes100.getX());
        }

        // Column 1 checks middle first. Column 2 checks straight ahead first.
        if (obstacleAhead()) {
            lane = lane == MIDDLE_LANE_Y ? BOTTOM_LANE_Y : MIDDLE_LANE_Y;

            Enes100.println("[OBSTACLES] Trying other lane y=", lane);

            if (!enterLane(lane)) return false;

            if (obstacleAhead()) {
                stopMoving();
                Enes100.println("[FAILED] Both permitted lanes are blocked at column ", column + 1);
                return false;
            }
        }

        Enes100.println("[OBSTACLES] Crossing column ", column + 1, " in lane y=", lane);

        if (!moveTo(OBSTACLE_CLEAR_X_M[column], -1)) return false;

        Enes100.println("[OBSTACLES] Rear cleared column ", column + 1);
    }

    Enes100.println("[LOG] Moving beyond obstacles before changing lanes");

    if (!moveTo(LOG_APPROACH_X, -1)) return false;
    if (!enterLane(FINISH_Y_M)) return false;

    Enes100.println("[LOG] Final approach to x=", FINISH_X_M, " in bottom lane");

    if (!moveTo(FINISH_X_M, -1)) return false;

    stopMoving();
    Enes100.println("[LOG] Destination reached");
    printPosition();

    return true;
}