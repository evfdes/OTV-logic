#pragma once
#include <Arduino.h>

constexpr uint8_t LEFT_MOTORS_PWM_PIN = 5;
constexpr uint8_t LEFT_MOTORS_IN1_PIN = 3;
constexpr uint8_t LEFT_MOTORS_IN2_PIN = 2;
constexpr uint8_t RIGHT_MOTORS_PWM_PIN = 6;
constexpr uint8_t RIGHT_MOTORS_IN1_PIN = 7;
constexpr uint8_t RIGHT_MOTORS_IN2_PIN = 4;

constexpr int DRIVE_SPEED = 200;  // Tune for actual loaded motors.
constexpr int TURN_SPEED = 200;   // Tune for actual loaded motors.
constexpr int MIN_TURN_PWM = 150; // Must exceed loaded wheel breakaway PWM.

// Brief L298N active braking; set false if the driver overheats/overcurrents.
constexpr bool USE_ACTIVE_BRAKE = true;
constexpr unsigned int BRAKE_DURATION_MS = 25;

void initDrivePins();
void setMotors(int leftSpeed, int rightSpeed);
void moveForward();
void moveBackward();
void stopMoving();

void startRunTimer();
int getDriveSpeed();

bool visionUsable();
float getRobotX();
float getRobotY();
int getThetaDegrees();
int normalizeAngle(int angle);
int angleError(int target, int current);

bool rotateTo(int targetDegrees);
bool rotate(int degrees);
bool rotateCW90();
bool rotateCCW90();
bool rotateCW45();
bool rotateCCW45();
void driveHeading(int headingDegrees, bool backwards = false, int speed = 0);
bool moveTo(float x, float y, bool backwards = false, bool (*stopCondition)() = nullptr);
