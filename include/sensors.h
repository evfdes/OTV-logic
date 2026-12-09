#pragma once
#include <Arduino.h>

//Ultrasonic Distance Sensor Pin Definitions
constexpr uint8_t COMMON_ULTRASONIC_TRIG_PIN = 9;
constexpr uint8_t RIGHT_ULTRASONIC_ECHO_PIN = 10;
constexpr uint8_t LEFT_ULTRASONIC_ECHO_PIN = 11;

//Flame IR Sensor Pin Definitions
constexpr uint8_t FRONT_FLAME_IR_PIN = A3;
constexpr uint8_t LEFT_FLAME_IR_PIN = A0;
constexpr uint8_t RIGHT_FLAME_IR_PIN = A2;
constexpr uint8_t BACK_FLAME_IR_PIN = A1;

// KW12-3 switches, wired active-low.
constexpr uint8_t RIGHT_PAYLOAD_CONTACT_PIN = 12;
constexpr uint8_t LEFT_PAYLOAD_CONTACT_PIN = 13;
constexpr uint8_t LEFT_PAYLOAD_ORIENTATION_PIN = A4;
constexpr uint8_t RIGHT_PAYLOAD_ORIENTATION_PIN = A5;

enum class PayloadOrientation { A, B, C };

void setupSensors();
int getFrontDistance();
bool isPayloadTouched();
PayloadOrientation readPayloadOrientation();
bool isFlameDetected();
int countFlamesDetected();
