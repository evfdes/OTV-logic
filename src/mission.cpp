#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"
#include "navigation.h"
#include "sensors.h"

void setupFan() {
    pinMode(FAN_PIN, OUTPUT);
    digitalWrite(FAN_PIN, LOW);
}

void turnFanOn() {
    stopMoving();
    delay(50);
    digitalWrite(FAN_PIN, HIGH);
}

void turnFanOff() {
    digitalWrite(FAN_PIN, LOW);
    delay(5000);
}

bool extinguishFlames() {
    
    stopMoving();

    Enes100.mission(NUM_CANDLES, countFlamesDetected() + CENTER_CANDLES);

    for (uint8_t attempt = 0; attempt < FAN_ATTEMPTS; ++attempt) {
        turnFanOn();
        delay(FAN_RUN_MS);
        turnFanOff();

        // Read only with the fan OFF; the four sensors observe the outer flames.
        if (!isFlameDetected()) {
            delay(POST_EXTINGUISH_WAIT_MS);
            return true;
        }
    }
    return false;
}
