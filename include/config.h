#pragma once
#include <Arduino.h>

// ENES100 connection
constexpr int MARKER_ID = 95;
constexpr int ROOM_NUMBER = 1201;

// Arena and robot dimensions, in meters
// Headings: east = 0, north = 90, west = 180, south = 270.
constexpr float ARENA_LENGTH_M = 4.00f;
constexpr float ARENA_WIDTH_M = 2.00f;

constexpr float FRONT_FROM_MARKER_M = 0.075f;
constexpr float REAR_FROM_MARKER_M = 0.225f;
constexpr float HALF_WIDTH_M = 0.075f;

// Movement tolerances
constexpr float POSITION_TOLERANCE_M = 0.05f;       // Allow up to 5 cm lateral drift.
constexpr int IDEAL_HEADING_TOLERANCE_DEG = 1;      // Normal turn tolerance.
constexpr int MAX_HEADING_TOLERANCE_DEG = 5;        // Tolerance after overshooting.

// Payload approach coordinates, in meters
// Bottom start approaches the upper payload at heading 135 degrees.
// Top start approaches the lower payload at heading 315 degrees.
constexpr float APPROACH_X = 0.50f;

constexpr float LOWER_APPROACH_Y = 0.95f;
constexpr float UPPER_APPROACH_Y = 1.05f;

constexpr float LOWER_STAGE_X = 0.26f;
constexpr float LOWER_STAGE_Y = 0.74f;

constexpr float UPPER_STAGE_X = 0.74f;
constexpr float UPPER_STAGE_Y = 1.26f;

// Payload departure and navigation lanes, in meters
constexpr float PAYLOAD_CLEARANCE_X = 1.00f;
constexpr float MIDDLE_LANE_Y = 1.00f;
constexpr float BOTTOM_LANE_Y = 0.50f;

// Obstacle scan and exit coordinates, in meters
// Column 1 is centered at x = 1.50; column 2 at x = 2.30.
// Each scan position leaves about 22.5 cm ahead of the robot's front.
constexpr float OBSTACLE_SCAN_X_M[] = {1.10f, 1.90f};

// Reach these marker coordinates before changing lanes behind a column.
constexpr float OBSTACLE_CLEAR_X_M[] = {1.90f, 2.75f};

// Log destination, in meters
constexpr float LOG_APPROACH_X = 3.05f;             // Change to the bottom lane here.
constexpr float FINISH_X_M = 3.78f;
constexpr float FINISH_Y_M = BOTTOM_LANE_Y;

// Ultrasonic sensors, in centimeters
constexpr int OBSTACLE_DETECTION_CM = 40;
constexpr int ULTRASONIC_MAX_RELIABLE_CM = 60;

// Flame sensors and candle reporting
constexpr int FLAME_THRESHOLD = 800;               // Lower readings indicate flame.
constexpr int CENTER_CANDLES = 1;

// Payload seating and fan operation, in milliseconds
constexpr unsigned long SEATING_TIME_MS = 5000UL;

constexpr uint8_t FAN_ATTEMPTS = 3;
constexpr unsigned long FAN_RUN_MS = 10000UL;
constexpr unsigned long POST_EXTINGUISH_WAIT_MS = 3000UL;

// Compatibility with the older drive.cpp included in the ZIP.
// Your final vision-only drive.cpp does not use these settings.
constexpr int HEADING_TOLERANCE_DEG = MAX_HEADING_TOLERANCE_DEG;
constexpr unsigned long MOVE_TIMEOUT_MS = 60000UL;
constexpr unsigned long TURN_TIMEOUT_MS = 15000UL;

constexpr unsigned long RUN_DURATION_MS = 300000UL;
constexpr unsigned long HIGH_SPEED_WINDOW_MS = 30000UL;
constexpr int FAST_DRIVE_SPEED = 230;

constexpr bool USE_VISION_FEEDBACK = true;

constexpr bool FALLBACK_START_BOTTOM = true;
constexpr float FALLBACK_START_X_M = 0.25f;
constexpr float FALLBACK_START_Y_M = FALLBACK_START_BOTTOM ? 0.50f : 1.50f;
constexpr float FALLBACK_START_HEADING_DEG = 0.0f;

constexpr float CALIBRATION_PWM = 200.0f;
constexpr float FALLBACK_DRIVE_M_PER_S = 0.25f;
constexpr float FALLBACK_TURN_DEG_PER_S = 90.0f;