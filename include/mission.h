#pragma once
#include <Arduino.h>

constexpr uint8_t FAN_PIN = 8;

void setupFan();
void turnFanOn();
void turnFanOff();
bool extinguishFlames();
