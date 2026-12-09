#pragma once
#include <Arduino.h>
#include "config.h"

// ==================== MOTOR PINS ====================

constexpr uint8_t LEFT_MOTORS_PWM_PIN = 5;
constexpr uint8_t LEFT_MOTORS_IN1_PIN = 3;
constexpr uint8_t LEFT_MOTORS_IN2_PIN = 2;

constexpr uint8_t RIGHT_MOTORS_PWM_PIN = 6;
constexpr uint8_t RIGHT_MOTORS_IN1_PIN = 7;
constexpr uint8_t RIGHT_MOTORS_IN2_PIN = 4;

// ==================== MOTOR SPEED ====================

constexpr int DRIVE_SPEED = 100;
constexpr int TURN_SPEED = 255;
constexpr int FULL_DRIVE_SPEED = 255;

// ==================== MOTOR CONTROL ====================

void initDrivePins();
void setMotors(int leftSpeed, int rightSpeed);
// A stop request while already braking lets the brake finish.
void stopMoving();
// Starts a timed brake for straight motion and returns immediately.
void brakeMoving();
void moveForward();
void moveBackward();
void moveForwardAtFullPower();

// ==================== VISION ====================

float getX();
float getY();
int getThetaDegrees();
int normalizeAngle(int angle);
int angleError(int target, int current);

struct VisionPose {
    float x;
    float y;
    int heading;
};

VisionPose waitForVisionPose();

// ==================== ROTATION ====================

bool rotateTo(int targetDegrees, int maxErrorDeg = MAX_HEADING_TOLERANCE_DEG);
bool rotate(int degrees);
bool rotateCW90();
bool rotateCCW90();
bool rotateCW45();
bool rotateCCW45();

// ==================== NAVIGATION ====================

// Use -1 for an ignored axis. Opt in to holding the starting cross-track coordinate on single-axis moves.
bool moveTo(float x, float y, bool backwards = false, bool correctLateralDrift = false,
            int maxHeadingErrorDeg = MAX_LINEAR_HEADING_ERROR_DEG, bool pulseOnly = false);

// Hold the commanded cardinal heading and reverse along the same axis after overshoot.
bool moveAlongAxisTo(float x, float y, int heading,
                     int maxHeadingErrorDeg = MAX_LINEAR_HEADING_ERROR_DEG,
                     float positionToleranceM = LONGITUDINAL_TOLERANCE_M);

// Returns false when the optional contact check interrupts travel.
bool moveToWaypoint(float x, float y, int heading, bool (*contactDetected)() = nullptr);

// Drive straight at full power to the goal X and verify it after braking.
void driveFullSpeedToX(float goalX, VisionPose pose);
