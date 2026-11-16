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

//KW12-3 Switch Pin Definitions
constexpr uint8_t RIGHT_KW12_3_PIN = 12;
constexpr uint8_t LEFT_KW12_3_PIN = 13;

void setupSensors();
int getFrontDistance();
bool isPayloadTouched();
bool isFlameDetected();
int countFlamesDetected();