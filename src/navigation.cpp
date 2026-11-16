#include <math.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "navigation.h"
#include "sensors.h"

namespace {
    bool startBottom = false;

    float stageX() { return startBottom ? UPPER_STAGE_X_M : LOWER_STAGE_X_M; }
    float stageY() { return startBottom ? UPPER_STAGE_Y_M : LOWER_STAGE_Y_M; }

    // Confirm a nearby obstacle with two similar readings; distant or
    // fluctuating echoes are not trusted (no side sensors are used).
    bool laneBlocked() {
        int samples[3];
        for (int i = 0; i < 3; ++i)
            samples[i] = getFrontDistance();
        for (int i = 0; i < 3; ++i) {
            if (samples[i] < 0 || samples[i] > OBSTACLE_DETECTION_CM) continue;
            for (int j = i + 1; j < 3; ++j) {
                if (samples[j] >= 0 && samples[j] <= OBSTACLE_DETECTION_CM &&
                    abs(samples[i] - samples[j]) <= 8)
                    return true;
            }
        }
        return false;
    }
}

void setupNavigation() {
    startBottom = visionUsable() ? (getRobotY() < 1.0f) : FALLBACK_START_BOTTOM;
}

bool startedAtBottom() {
    return startBottom;
}

bool turnToPayload() {
    return rotateTo(startBottom ? 90 : 270);
}

bool approachPayload() {
    // Approach corners are NON-NEGOTIABLE:
    // upper start -> lower pedestal TOP-LEFT, heading 315 degrees;
    // lower start -> upper pedestal BOTTOM-RIGHT, heading 135 degrees.
    // Move vertically, then sideways, then vertically again. This keeps
    // the 22.5 cm rear overhang away from both the wall and the pedestal.
    const float waypointY = startBottom ? UPPER_PAYLOAD_WAYPOINT_Y_M
                                          : LOWER_PAYLOAD_WAYPOINT_Y_M;
    if (!turnToPayload() ||
        !moveTo(PAYLOAD_WAYPOINT_X_M, waypointY) ||
        !moveTo(stageX(), waypointY) ||
        !moveTo(stageX(), stageY()) ||
        !rotateTo(startBottom ? 135 : 315))
        return false;

    // Contact point lies farther along the same diagonal. The switch MUST
    // activate before we reach this point. It can be offset by the allowed
    // 5 cm pedestal placement randomization.
    const float step = PAYLOAD_CONTACT_DRIVE_M / 1.41421356f;
    const float targetX = stageX() + (startBottom ? -step : step);
    const float targetY = stageY() + (startBottom ? step : -step);

    if (!moveTo(targetX, targetY, false, isPayloadTouched) || !isPayloadTouched()) {
        stopMoving();
        return false;
    }

    // Keep driving for exactly 5 s AFTER FIRST KW12-3 contact, then stop.
    // Original behavior uses EITHER switch, not both switches together.
    const int heading = startBottom ? 135 : 315;
    const unsigned long contactTime = millis();
    while (millis() - contactTime < SEATING_TIME_MS) {
        driveHeading(heading);
        delay(20);
    }
    stopMoving();
    return true;
}

bool leavePayload() {
    // Reverse along the same diagonal until the marker is back at staging.
    if (!moveTo(stageX(), stageY(), true)) return false;

    // Turn to face east and travel beyond the whole payload + rear overhang
    // before moving up/down toward the middle lane. No side sensor required.
    return rotateTo(0) && moveTo(1.00f, stageY()) &&
           moveTo(1.00f, 1.00f) && rotateTo(0);
}

bool navigateObstacles() {
    float lane = 1.0f;
    for (unsigned int column = 0; column < 2; ++column) {
        const float scanX = OBSTACLE_SCAN_X_M[column];
        if (!moveTo(scanX, lane) || !rotateTo(0)) return false;

        // First column: middle lane. Second: whichever lane was used last.
        // If blocked, try the other lane. Never use the top lane.
        const float choices[2] = {
            lane,
            lane == 1.00f ? 0.50f : 1.00f
        };
        bool found = false;
        for (float y : choices) {
            if (!moveTo(scanX, y) || !rotateTo(0)) return false;
            if (!laneBlocked()) {
                lane = y;
                found = true;
                break;
            }
        }
        if (!found) return false;

        // 1.90 clears the first obstacle with 22.5 cm behind the marker.
        if (!moveTo(OBSTACLE_CLEAR_X_M[column], lane)) return false;
    }

    // Finish through the bottom/log lane.
    return moveTo(3.05f, lane) && moveTo(3.05f, FINISH_Y_M) &&
           moveTo(FINISH_X_M, FINISH_Y_M);
}

