#pragma once
#include <Arduino.h>

constexpr int MARKER_ID = 98;
constexpr int ROOM_NUMBER = 1201;

// Arena dimensions in meters w/ +x to the right, +y up, and headings from 0=+x (deg)
constexpr float ARENA_LENGTH_M = 4.0f;
constexpr float ARENA_WIDTH_M = 2.0f;
constexpr float POSITION_TOLERANCE_M = 0.05f; // Vision is ~4 Hz; 5 cm may be unrealistic at speed.
constexpr int HEADING_TOLERANCE_DEG = 5;
constexpr unsigned long MOVE_TIMEOUT_MS = 60000UL;
constexpr unsigned long TURN_TIMEOUT_MS = 15000UL;

// ArUco marker is NOT at the midpoint of the entire OTV+tail: 7.5 cm in front, 22.5 cm behind
constexpr float FRONT_FROM_MARKER_M = 0.075f;
constexpr float REAR_FROM_MARKER_M = 0.225f;
constexpr float HALF_WIDTH_M = 0.075f;

// Payload ideal center is (0.50, 0.50) OR (0.50, 1.50), square width 22.5 cm
// Upper start -> LOWER payload TOP-LEFT corner (heading -45 degrees)
// Lower start -> UPPER payload BOTTOM-RIGHT corner (heading 135 degrees)
constexpr float PAYLOAD_WAYPOINT_X_M = 0.50f;
constexpr float LOWER_PAYLOAD_WAYPOINT_Y_M = 0.95f;
constexpr float UPPER_PAYLOAD_WAYPOINT_Y_M = 1.05f;
constexpr float LOWER_STAGE_X_M = 0.26f;
constexpr float LOWER_STAGE_Y_M = 0.79f;
constexpr float UPPER_STAGE_X_M = 0.74f;
constexpr float UPPER_STAGE_Y_M = 1.21f;
constexpr float PAYLOAD_CONTACT_DRIVE_M = 0.40f; // Waypoint beyond payload; switches stop first
constexpr unsigned long SEATING_TIME_MS = 5000UL;

// Obstacle columns located at x=1.50 and x=2.30 m
// Scan x leaves ~22 cm between the robot FRONT and the column face
constexpr float OBSTACLE_SCAN_X_M[] = {
    1.50f - 0.10f - FRONT_FROM_MARKER_M - 0.225f,
    2.30f - 0.10f - FRONT_FROM_MARKER_M - 0.225f
};
// After column 1, rear is clear when marker reaches x=1.90
constexpr float OBSTACLE_CLEAR_X_M[] = {
    1.50f + 0.10f + REAR_FROM_MARKER_M + 0.075f,
    2.30f + 0.10f + REAR_FROM_MARKER_M + 0.125f
};
constexpr float LANE_Y_M[] = {1.00f, 0.50f, 1.50f};
constexpr int OBSTACLE_DETECTION_CM = 40;
constexpr int ULTRASONIC_MAX_RELIABLE_CM = 60; // Discard echoes reported beyond measured reliable range (60 cm from testing).
constexpr float FINISH_X_M = 3.78f;
constexpr float FINISH_Y_M = 0.50f;

constexpr int FLAME_THRESHOLD = 800;
constexpr int CENTER_CANDLES = 1;
constexpr uint8_t FAN_ATTEMPTS = 3;
constexpr unsigned long FAN_RUN_MS = 10000UL;
constexpr unsigned long POST_EXTINGUISH_WAIT_MS = 3000UL;
constexpr unsigned long RUN_DURATION_MS = 300000UL;
constexpr unsigned long HIGH_SPEED_WINDOW_MS = 30000UL;
constexpr int FAST_DRIVE_SPEED = 230;

// Vision is optional. If unavailable, movements use estimated pose and time.
constexpr bool USE_VISION_FEEDBACK = true;

// Used ONLY when no usable camera pose has been received yet.
// Set these to the ACTUAL physical starting pose if running without vision.
constexpr bool FALLBACK_START_BOTTOM = true;
constexpr float FALLBACK_START_X_M = 0.25f;
constexpr float FALLBACK_START_Y_M = FALLBACK_START_BOTTOM ? 0.50f : 1.50f;
constexpr float FALLBACK_START_HEADING_DEG = 0.0f;

// Mandatory calibration for timed fallback (with the OTV loaded, on its floor).
// At CALIBRATION_PWM, measure both: straight distance/s, and pivot degrees/s.
// These numbers are initial guesses, not measured properties of your OTV.
constexpr float CALIBRATION_PWM = 200.0f;
constexpr float FALLBACK_DRIVE_M_PER_S = 0.25f;
constexpr float FALLBACK_TURN_DEG_PER_S = 90.0f;
