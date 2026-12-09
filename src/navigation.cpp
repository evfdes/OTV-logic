#include <math.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "navigation.h"
#include "sensors.h"

namespace {
    bool startBottom = false;

    struct Waypoint {
        float x;
        float y;
        int heading;
    };

    struct PayloadRoute {
        Waypoint legs[3];
        Waypoint seating;
    };

    constexpr PayloadRoute bottomRoute = {
        {{0.50f, 0.85f, 90}, {0.90f, 0.85f, 0}, {0.90f, 1.10f, 90}},
        {0.77867f, 1.22133f, 135}
    };
    constexpr PayloadRoute topRoute = {
        {{0.50f, 1.15f, 270}, {0.10f, 1.15f, 180}, {0.10f, 0.90f, 270}},
        {0.22133f, 0.77867f, 315}
    };

    const PayloadRoute& payloadRoute() {
        return startBottom ? bottomRoute : topRoute;
    }

    template <typename State>
    State waitForStableSwitchState(State (*readState)()) {
        constexpr unsigned long debounceMs = 40;
        State state = readState();
        unsigned long lastChange = millis();

        while (true) {
            delay(5);
            const State sample = readState();
            if (sample != state) {
                state = sample;
                lastChange = millis();
            }
            if (millis() - lastChange >= debounceMs) return state;
        }
    }

    void printPosition() {
        const VisionPose pose = waitForVisionPose();
        Enes100.println("[POSE] x=", pose.x, " y=", pose.y, " heading=", pose.heading);
    }

    bool laneTurnHasClearance(float westLimit, float eastLimit) {
        const VisionPose pose = waitForVisionPose();
        const float radians = pose.heading * (PI / 180.0f);
        const float centerX = pose.x - MARKER_FORWARD_FROM_TURN_CENTER_M * cosf(radians);
        const float centerY = pose.y - MARKER_FORWARD_FROM_TURN_CENTER_M * sinf(radians);
        if (centerX < WALL_TURN_CLEARANCE_M || centerX > ARENA_LENGTH_M - WALL_TURN_CLEARANCE_M
            || centerY < WALL_TURN_CLEARANCE_M || centerY > ARENA_WIDTH_M - WALL_TURN_CLEARANCE_M) return false;

        // East-to-sideways turns sweep the rear west and the arm east of the pivot.
        return (westLimit == 0.0f || centerX - REAR_TURN_SWEEP_M - OBSTACLE_TURN_MARGIN_M >= westLimit)
            && (eastLimit == ARENA_LENGTH_M || centerX + FRONT_TURN_SWEEP_M + OBSTACLE_TURN_MARGIN_M <= eastLimit);
    }

    bool enterLane(float y, float westLimit = 0.0f, float eastLimit = ARENA_LENGTH_M) {
        Enes100.println("[LANE] Moving to y=", y);

        const float laneInset = WALL_TURN_CLEARANCE_M + LONGITUDINAL_TOLERANCE_M;
        if (y < laneInset || y > ARENA_WIDTH_M - laneInset) return false;
        const bool obstacleBound = westLimit > 0.0f || eastLimit < ARENA_LENGTH_M;
        const int turnErrorDeg = obstacleBound ? OBSTACLE_SIDESTEP_HEADING_ERROR_DEG : MAX_HEADING_TOLERANCE_DEG;
        const int travelErrorDeg = obstacleBound ? OBSTACLE_SIDESTEP_HEADING_ERROR_DEG : MAX_LINEAR_HEADING_ERROR_DEG;
        const float deltaY = y - waitForVisionPose().y;
        if (fabsf(deltaY) > POSITION_TOLERANCE_M) {
            const bool north = deltaY > 0.0f;
            const int sidestepHeading = north ? 90 : 270;
            if (!laneTurnHasClearance(westLimit, eastLimit)) {
                Enes100.println("[LANE] Insufficient room to start lane change");
                return false;
            }
            if (!rotateTo(sidestepHeading, turnErrorDeg)) return false;
            // Allow for the marker's Y shift when turning east again.
            const float markerY = y + (north ? MARKER_FORWARD_FROM_TURN_CENTER_M
                                             : -MARKER_FORWARD_FROM_TURN_CENTER_M);
            // Restore scan X after facing east, where it can be adjusted without a turn.
            if (!moveAlongAxisTo(-1, markerY, sidestepHeading,
                                 travelErrorDeg, POSITION_TOLERANCE_M)) return false;
        }

        if (!laneTurnHasClearance(westLimit, eastLimit)) {
            Enes100.println("[LANE] Insufficient room to face east");
            return false;
        }
        if (!rotateTo(0, turnErrorDeg)) return false;

        printPosition();
        return true;
    }

    bool alignForScan(float y, float x, float westLimit, float eastLimit) {
        while (true) {
            if (!enterLane(y, westLimit, eastLimit)) return false;
            // Restore scan X facing east, even if the adjustment requires reversing.
            if (!moveAlongAxisTo(x, -1, 0, OBSTACLE_SIDESTEP_HEADING_ERROR_DEG)) return false;
            const VisionPose pose = waitForVisionPose();
            if (fabsf(pose.y - y) <= POSITION_TOLERANCE_M &&
                abs(angleError(0, pose.heading)) <= OBSTACLE_SIDESTEP_HEADING_ERROR_DEG) return true;
        }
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

    bool crossFinalObstacle(float laneY) {
        if (!moveAlongAxisTo(FINAL_APPROACH_X_M, -1, 0)) return false;
        const float lastObstacleEdge = OBSTACLE_CENTER_X_M[1] + OBSTACLE_HALF_DEPTH_M;
        VisionPose pose;
        do {
            if (!enterLane(laneY, lastObstacleEdge)) return false;
            pose = waitForVisionPose();
        } while (fabsf(pose.y - laneY) > POSITION_TOLERANCE_M ||
                 abs(angleError(0, pose.heading)) > FINAL_HEADING_TOLERANCE_DEG);

        Enes100.println("[FINISH] Full power east in lane y=", laneY, " to x=", FINISH_X_M);
        driveFullSpeedToX(FINISH_X_M, pose);
        Enes100.println("[FINISH] Destination reached");
        printPosition();
        return true;
    }
}

void setupNavigation() {
    stopMoving();
    Serial.println("[VISION] Waiting for connection and visible marker");
    startBottom = waitForVisionPose().y < MIDDLE_LANE_Y;

    Enes100.println(startBottom ? "[START] Bottom start; using upper payload" : "[START] Top start; using lower payload");
    printPosition();
}

bool startedAtBottom() {
    return startBottom;
}

bool turnToPayload() {
    return rotateTo(payloadRoute().legs[0].heading, PAYLOAD_DRIVE_HEADING_ERROR_DEG);
}

bool approachPayload() {
    const PayloadRoute& route = payloadRoute();

    for (const Waypoint& leg : route.legs) {
        rotateTo(leg.heading, PAYLOAD_DRIVE_HEADING_ERROR_DEG);
        moveToWaypoint(leg.x, leg.y, leg.heading);
        Serial.print("[PAYLOAD] Reached waypoint x=");
        Serial.print(leg.x, 3);
        Serial.print(" y=");
        Serial.println(leg.y, 3);
    }

    Waypoint target = route.seating;
    rotateTo(target.heading, PAYLOAD_DRIVE_HEADING_ERROR_DEG);
    bool extendedSearch = false;
    while (true) {
        const bool reachedTarget = moveToWaypoint(target.x, target.y, target.heading, isPayloadTouched);
        if (waitForStableSwitchState(isPayloadTouched)) break;
        if (!reachedTarget) continue;

        if (extendedSearch) {
            Serial.println("[PAYLOAD] Waiting at contact-search limit for D12 or D13");
            while (!waitForStableSwitchState(isPayloadTouched)) {}
            break;
        }

        // Search along the same diagonal for a pedestal shifted from its nominal location.
        const float extraTravel = sqrtf(2.0f) * PAYLOAD_PLACEMENT_TOLERANCE_M
            + PAYLOAD_CONTACT_APPROACH_TOLERANCE_M;
        const float radians = target.heading * (PI / 180.0f);
        target.x += extraTravel * cosf(radians);
        target.y += extraTravel * sinf(radians);
        extendedSearch = true;
    }

    moveForwardAtFullPower();
    delay(PAYLOAD_SEATING_MS);
    brakeMoving();
    delay(COMPLETED_ACTION_SETTLE_MS);

    const PayloadOrientation orientation = waitForStableSwitchState(readPayloadOrientation);
    const int topography = orientation == PayloadOrientation::C ? TOP_C :
                           orientation == PayloadOrientation::B ? TOP_B : TOP_A;
    Enes100.mission(TOPOGRAPHY, topography);
    return true;
}

bool leavePayload() {
    const Waypoint& staging = payloadRoute().legs[2];
    Enes100.println("[EXIT] Reversing diagonally away from payload");

    // Back out on the seating heading before making any turn.
    if (!moveTo(staging.x, staging.y, true, false, PAYLOAD_DRIVE_HEADING_ERROR_DEG, true)) return false;

    // Both staging rows are clear of the pedestal. Travel east there before joining the middle lane.
    rotateTo(0, PAYLOAD_DRIVE_HEADING_ERROR_DEG);
    moveToWaypoint(PAYLOAD_CLEARANCE_X, staging.y, 0);
    return enterLane(MIDDLE_LANE_Y);
}

bool navigateObstacles() {
    if (!OBSTACLE_GAP_FITS_TAIL) {
        Enes100.println("[OBSTACLES] Configured footprint cannot turn in the obstacle gap");
        return false;
    }
    Enes100.println("[OBSTACLES] Using all three lanes");

    if (!enterLane(MIDDLE_LANE_Y)) return false;

    const float lanes[] = {BOTTOM_LANE_Y, MIDDLE_LANE_Y, TOP_LANE_Y};
    // Try the current lane, then the nearest alternatives. Prefer bottom in a tie.
    const int scanOrder[][3] = {{0, 1, 2}, {1, 0, 2}, {2, 1, 0}};
    int lane = 1;

    for (int column = 0; column < 2; ++column) {
        const float scanX = OBSTACLE_SCAN_X_M[column];
        const float westLimit = column == 0 ? 0.0f : OBSTACLE_CENTER_X_M[column - 1] + OBSTACLE_HALF_DEPTH_M;
        const float eastLimit = OBSTACLE_CENTER_X_M[column] - OBSTACLE_HALF_DEPTH_M;
        Enes100.println("[OBSTACLES] Approaching column ", column + 1, " in lane y=", lanes[lane]);

        // Reach the scan strip first; enterLane sets the absolute lane Y there.
        if (!moveAlongAxisTo(scanX, -1, 0)) return false;

        // Choose an open lane independently in this column, starting with the arrival lane.
        bool foundLane = false;
        int currentLane = lane;
        for (const int candidate : scanOrder[lane]) {
            // Re-center in the scan strip midway through a two-lane sidestep.
            if (abs(candidate - currentLane) == 2 &&
                !alignForScan(MIDDLE_LANE_Y, scanX, westLimit, eastLimit)) return false;
            if (!alignForScan(lanes[candidate], scanX, westLimit, eastLimit)) return false;
            currentLane = candidate;
            if (!obstacleAhead()) {
                lane = candidate;
                foundLane = true;
                break;
            }
        }
        if (!foundLane) {
            Enes100.println("[FAILED] All three lanes blocked at column ", column + 1);
            return false;
        }

        Enes100.println("[OBSTACLES] Crossing column ", column + 1, " in lane y=", lanes[lane]);

        // Continue east until the rear clears; the next lane change sets Y.
        if (!moveAlongAxisTo(OBSTACLE_CLEAR_X_M[column], -1, 0)) return false;

        Enes100.println("[OBSTACLES] Rear cleared column ", column + 1);
    }

    // Quick swap: comment the limbo call and uncomment the log call.
    return crossFinalObstacle(TOP_LANE_Y);         // Under the limbo.
    // return crossFinalObstacle(BOTTOM_LANE_Y);   // Over the log.
}
