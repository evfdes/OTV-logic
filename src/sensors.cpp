#include <Arduino.h>
#include "config.h"
#include "sensors.h"

void setupSensors() {
    //Digital Output
    pinMode(COMMON_ULTRASONIC_TRIG_PIN, OUTPUT);
        
    //Digital Input
    pinMode(LEFT_ULTRASONIC_ECHO_PIN, INPUT);
    pinMode(RIGHT_ULTRASONIC_ECHO_PIN, INPUT);

    //Analog Input
    pinMode(FRONT_FLAME_IR_PIN, INPUT);
    pinMode(BACK_FLAME_IR_PIN, INPUT);
    pinMode(LEFT_FLAME_IR_PIN, INPUT);
    pinMode(RIGHT_FLAME_IR_PIN, INPUT);

    //Digital Input with Pullup
    pinMode(RIGHT_PAYLOAD_CONTACT_PIN, INPUT_PULLUP);
    pinMode(LEFT_PAYLOAD_CONTACT_PIN, INPUT_PULLUP);
    pinMode(LEFT_PAYLOAD_ORIENTATION_PIN, INPUT_PULLUP);
    pinMode(RIGHT_PAYLOAD_ORIENTATION_PIN, INPUT_PULLUP);
}

int getFrontDistance() {

    static unsigned long lastTrigger = 0;
    const unsigned long elapsed = millis() - lastTrigger;
    if (elapsed < 60) delay(60 - elapsed);
    lastTrigger = millis();

    digitalWrite(COMMON_ULTRASONIC_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(COMMON_ULTRASONIC_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(COMMON_ULTRASONIC_TRIG_PIN, LOW);

    unsigned long startTime = micros();
    unsigned long leftStart = 0, rightStart = 0;
    unsigned long leftDuration = 0, rightDuration = 0;

    // 0 = waiting for HIGH, 1 = waiting for LOW, 2 = finished
    uint8_t leftState = 0, rightState = 0;

    while ((leftState != 2 || rightState != 2) &&
           (micros() - startTime < 25000UL)) {

        unsigned long now = micros();

        if (leftState == 0 && digitalRead(LEFT_ULTRASONIC_ECHO_PIN)) {
            leftStart = now;
            leftState = 1;
        } else if (leftState == 1 && !digitalRead(LEFT_ULTRASONIC_ECHO_PIN)) {
            leftDuration = now - leftStart;
            leftState = 2;
        }

        if (rightState == 0 && digitalRead(RIGHT_ULTRASONIC_ECHO_PIN)) {
            rightStart = now;
            rightState = 1;
        } else if (rightState == 1 && !digitalRead(RIGHT_ULTRASONIC_ECHO_PIN)) {
            rightDuration = now - rightStart;
            rightState = 2;
        }
    }

    // Treat missing, excessively close, and >60 cm echoes as unknown.
    // Never use an unreliable long-range result as an obstacle measurement.
    const int leftCm = leftState == 2
        ? (int)((leftDuration * 343UL + 10000UL) / 20000UL) : -1;
    const int rightCm = rightState == 2
        ? (int)((rightDuration * 343UL + 10000UL) / 20000UL) : -1;

    const bool leftValid = leftCm >= 2 && leftCm <= ULTRASONIC_MAX_RELIABLE_CM;
    const bool rightValid = rightCm >= 2 && rightCm <= ULTRASONIC_MAX_RELIABLE_CM;

    if (leftValid && rightValid)
        return min(leftCm, rightCm);
    if (leftValid)
        return leftCm;
    if (rightValid)
        return rightCm;
        
    return -1; // No trustworthy in-range echo.
}

bool isPayloadTouched() {
    return digitalRead(RIGHT_PAYLOAD_CONTACT_PIN) == LOW ||
           digitalRead(LEFT_PAYLOAD_CONTACT_PIN) == LOW;
}

PayloadOrientation readPayloadOrientation() {
    if (digitalRead(LEFT_PAYLOAD_ORIENTATION_PIN) == LOW) return PayloadOrientation::C;
    if (digitalRead(RIGHT_PAYLOAD_ORIENTATION_PIN) == LOW) return PayloadOrientation::B;
    return PayloadOrientation::A;
}

int countFlamesDetected() {
    int frontFlameValue = analogRead(FRONT_FLAME_IR_PIN);
    int backFlameValue = analogRead(BACK_FLAME_IR_PIN);
    int leftFlameValue = analogRead(LEFT_FLAME_IR_PIN);
    int rightFlameValue = analogRead(RIGHT_FLAME_IR_PIN);


    int count = 0;
    if (frontFlameValue < FLAME_THRESHOLD)
        count++;
    if (backFlameValue < FLAME_THRESHOLD)
        count++;
    if (leftFlameValue < FLAME_THRESHOLD)
        count++;
    if (rightFlameValue < FLAME_THRESHOLD)
        count++;

    return count;
}

bool isFlameDetected() {
    return countFlamesDetected() > 0;
}
