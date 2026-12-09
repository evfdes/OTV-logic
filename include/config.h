#pragma once
#include <Arduino.h>
#include <math.h>

// ENES100 connection
constexpr int MARKER_ID = 95;
constexpr int ROOM_NUMBER = 1201;

// Arena and robot dimensions, in meters
// Headings: east = 0, north = 90, west = 180, south = 270.
constexpr float ARENA_LENGTH_M = 4.00f;
constexpr float ARENA_WIDTH_M = 2.00f;

constexpr float FRONT_ARM_LENGTH_M = 0.16f;
constexpr float FRONT_ARM_WIDTH_M = 0.085f;
constexpr float CHASSIS_LENGTH_M = 0.15f;
constexpr float CHASSIS_WIDTH_M = 0.24f;
constexpr float PRIMARY_TAIL_LENGTH_M = 0.24f;
constexpr float PRIMARY_TAIL_WIDTH_M = 0.125f;
constexpr float FALLBACK_TAIL_LENGTH_M = 0.16f;
constexpr float FALLBACK_TAIL_WIDTH_M = 0.085f;
constexpr float CHASSIS_HALF_LENGTH_M = CHASSIS_LENGTH_M / 2.0f;
constexpr float CHASSIS_HALF_WIDTH_M = CHASSIS_WIDTH_M / 2.0f;
// The ArUco marker and turn pivot coincide at the chassis midpoint.
constexpr float MARKER_FORWARD_FROM_TURN_CENTER_M = 0.0f;

// Movement tolerances
constexpr float POSITION_TOLERANCE_M = 0.02f;
constexpr float LONGITUDINAL_TOLERANCE_M = 0.025f;
constexpr int MAX_HEADING_TOLERANCE_DEG = 5;

// L298N electrical braking and straight-line approach tuning.
constexpr int ACTIVE_BRAKE_PWM = 255;
constexpr unsigned long FORWARD_ACTIVE_BRAKE_MS = 1000UL;
constexpr unsigned long REVERSE_ACTIVE_BRAKE_MS = 150UL;
constexpr unsigned long BRAKE_VISION_SETTLE_MS = 250UL;
constexpr unsigned long COMPLETED_ACTION_SETTLE_MS = 1000UL;
constexpr float BRAKE_APPROACH_DISTANCE_M = 0.25f;
constexpr int MAX_LINEAR_HEADING_ERROR_DEG = 8;

constexpr int PAYLOAD_DRIVE_HEADING_ERROR_DEG = 3;
constexpr float PAYLOAD_CONTACT_APPROACH_TOLERANCE_M = 0.01f;
constexpr unsigned long PAYLOAD_SEATING_MS = 5000UL;

// Navigation lanes, in meters
constexpr float MIDDLE_LANE_Y = 1.00f;
constexpr float BOTTOM_LANE_Y = 0.50f;
constexpr float TOP_LANE_Y = ARENA_WIDTH_M - BOTTOM_LANE_Y;

// Obstacle scan and exit coordinates, in meters
constexpr float OBSTACLE_CENTER_X_M[] = {1.50f, 2.30f};
constexpr float OBSTACLE_HALF_DEPTH_M = 0.10f;      // Nominal block depth from the scan geometry.
constexpr float OBSTACLE_TURN_MARGIN_M = 0.02f;
constexpr float SIDE_WALL_TURN_MARGIN_M = 0.02f;
constexpr int OBSTACLE_SIDESTEP_HEADING_ERROR_DEG = 1;

// Only the chassis sweeps into arena walls. Obstacles see all three sections.
const float CHASSIS_TURN_RADIUS_M = hypotf(CHASSIS_HALF_LENGTH_M, CHASSIS_HALF_WIDTH_M);
const float WALL_TURN_CLEARANCE_M = CHASSIS_TURN_RADIUS_M + SIDE_WALL_TURN_MARGIN_M;
const float FRONT_TURN_SWEEP_M = fmaxf(CHASSIS_TURN_RADIUS_M,
    hypotf(CHASSIS_HALF_LENGTH_M + FRONT_ARM_LENGTH_M, FRONT_ARM_WIDTH_M / 2.0f));
const float PRIMARY_REAR_TURN_SWEEP_M = fmaxf(CHASSIS_TURN_RADIUS_M,
    hypotf(CHASSIS_HALF_LENGTH_M + PRIMARY_TAIL_LENGTH_M, PRIMARY_TAIL_WIDTH_M / 2.0f));
constexpr float INTERCOLUMN_WEST_FACE_X_M = OBSTACLE_CENTER_X_M[0] + OBSTACLE_HALF_DEPTH_M;
constexpr float INTERCOLUMN_EAST_FACE_X_M = OBSTACLE_CENTER_X_M[1] - OBSTACLE_HALF_DEPTH_M;
constexpr float INTERCOLUMN_GAP_M = INTERCOLUMN_EAST_FACE_X_M - INTERCOLUMN_WEST_FACE_X_M;
// Adjacent-lane travel includes both waypoint tolerances and half a degree of vision rounding.
const float SIDESTEP_X_DRIFT_M = (fmaxf(MIDDLE_LANE_Y - BOTTOM_LANE_Y, TOP_LANE_Y - MIDDLE_LANE_Y)
    + POSITION_TOLERANCE_M + LONGITUDINAL_TOLERANCE_M)
    * tanf((OBSTACLE_SIDESTEP_HEADING_ERROR_DEG + 0.5f) * (PI / 180.0f));
const float SCAN_TURN_RESERVE_M = OBSTACLE_TURN_MARGIN_M + LONGITUDINAL_TOLERANCE_M + SIDESTEP_X_DRIFT_M;

const bool USE_PRIMARY_TAIL =
    PRIMARY_REAR_TURN_SWEEP_M + FRONT_TURN_SWEEP_M + 2.0f * SCAN_TURN_RESERVE_M <= INTERCOLUMN_GAP_M;
const float REAR_TAIL_LENGTH_M = USE_PRIMARY_TAIL ? PRIMARY_TAIL_LENGTH_M : FALLBACK_TAIL_LENGTH_M;
const float REAR_TAIL_WIDTH_M = USE_PRIMARY_TAIL ? PRIMARY_TAIL_WIDTH_M : FALLBACK_TAIL_WIDTH_M;
constexpr float FRONT_FROM_MARKER_M =
    CHASSIS_HALF_LENGTH_M + FRONT_ARM_LENGTH_M - MARKER_FORWARD_FROM_TURN_CENTER_M;
const float REAR_FROM_MARKER_M =
    CHASSIS_HALF_LENGTH_M + REAR_TAIL_LENGTH_M + MARKER_FORWARD_FROM_TURN_CENTER_M;
const float REAR_TURN_SWEEP_M = fmaxf(CHASSIS_TURN_RADIUS_M,
    hypotf(REAR_FROM_MARKER_M - MARKER_FORWARD_FROM_TURN_CENTER_M, REAR_TAIL_WIDTH_M / 2.0f));
const bool OBSTACLE_GAP_FITS_TAIL =
    REAR_TURN_SWEEP_M + FRONT_TURN_SWEEP_M + 2.0f * SCAN_TURN_RESERVE_M <= INTERCOLUMN_GAP_M;

// Center the pivot in the asymmetric turn window, then convert to east-facing marker X.
const float INTERCOLUMN_SCAN_X_M = 0.5f * (INTERCOLUMN_WEST_FACE_X_M + REAR_TURN_SWEEP_M
    + INTERCOLUMN_EAST_FACE_X_M - FRONT_TURN_SWEEP_M) + MARKER_FORWARD_FROM_TURN_CENTER_M;
const float OBSTACLE_SCAN_X_M[] = {
    OBSTACLE_CENTER_X_M[0] - OBSTACLE_HALF_DEPTH_M - FRONT_TURN_SWEEP_M - SCAN_TURN_RESERVE_M
        + MARKER_FORWARD_FROM_TURN_CENTER_M,
    INTERCOLUMN_SCAN_X_M
};

// Reach these marker coordinates before changing lanes behind a column.
const float OBSTACLE_CLEAR_X_M[] = {
    INTERCOLUMN_SCAN_X_M,
    OBSTACLE_CENTER_X_M[1] + OBSTACLE_HALF_DEPTH_M + REAR_TURN_SWEEP_M
        + OBSTACLE_TURN_MARGIN_M + LONGITUDINAL_TOLERANCE_M + MARKER_FORWARD_FROM_TURN_CENTER_M
};

// Clear the pedestal's east face before turning south, including placement variation.
constexpr float PAYLOAD_HALF_WIDTH_M = 0.1125f;
constexpr float PAYLOAD_PLACEMENT_TOLERANCE_M = 0.05f;
const float PAYLOAD_CLEARANCE_X = 0.50f + PAYLOAD_HALF_WIDTH_M + PAYLOAD_PLACEMENT_TOLERANCE_M
    + REAR_TURN_SWEEP_M + OBSTACLE_TURN_MARGIN_M + LONGITUDINAL_TOLERANCE_M + MARKER_FORWARD_FROM_TURN_CENTER_M;

// Align before the limbo or log, then drive east to the goal.
constexpr int FINAL_HEADING_TOLERANCE_DEG = 1;
const float FINAL_APPROACH_X_M = fmaxf(2.975f + MARKER_FORWARD_FROM_TURN_CENTER_M,
    OBSTACLE_CLEAR_X_M[1] + SIDESTEP_X_DRIFT_M);
const float FINISH_X_M = fminf(3.705f + MARKER_FORWARD_FROM_TURN_CENTER_M, ARENA_LENGTH_M
    - hypotf(FRONT_FROM_MARKER_M, FRONT_ARM_WIDTH_M / 2.0f) - LONGITUDINAL_TOLERANCE_M);

// Ultrasonic sensors, in centimeters
constexpr int OBSTACLE_DETECTION_CM = 40;
constexpr int ULTRASONIC_MAX_RELIABLE_CM = 60;

// Flame sensors and candle reporting
constexpr int FLAME_THRESHOLD = 800;               // Lower readings indicate flame.
constexpr int CENTER_CANDLES = 1;

// Fan operation, in milliseconds
constexpr uint8_t FAN_ATTEMPTS = 3;
constexpr unsigned long FAN_RUN_MS = 10000UL;
constexpr unsigned long POST_EXTINGUISH_WAIT_MS = 3000UL;
