#pragma once
#include <Arduino.h>

// ==================== MOTOR PINS ====================

constexpr uint8_t LEFT_MOTORS_PWM_PIN = 5;
constexpr uint8_t LEFT_MOTORS_IN1_PIN = 3;
constexpr uint8_t LEFT_MOTORS_IN2_PIN = 2;

constexpr uint8_t RIGHT_MOTORS_PWM_PIN = 6;
constexpr uint8_t RIGHT_MOTORS_IN1_PIN = 7;
constexpr uint8_t RIGHT_MOTORS_IN2_PIN = 4;

// ==================== MOTOR SPEED ====================

constexpr int DRIVE_SPEED = 100;

// ==================== MOTOR CONTROL ====================

void initDrivePins();
void setMotors(int leftSpeed, int rightSpeed);
void stopMoving();
void moveForward();
void moveBackward();

// ==================== VISION ====================

float getX();
float getY();
int getThetaDegrees();
int normalizeAngle(int angle);
int angleError(int target, int current);

// ==================== ROTATION ====================

bool rotateTo(int targetDegrees);
bool rotate(int degrees);
bool rotateCW90();
bool rotateCCW90();
bool rotateCW45();
bool rotateCCW45();

// ==================== NAVIGATION ====================

bool moveTo(float x, float y, bool backwards = false);