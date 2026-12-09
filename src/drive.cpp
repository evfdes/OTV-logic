#include <math.h>
#include <Arduino_FreeRTOS.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"

namespace {
    constexpr unsigned long maxPoseAgeMs = 350;
    int leftLastPWM = 0, rightLastPWM = 0;
    int leftLastDirection = 0, rightLastDirection = 0;
    TimerHandle_t brakeTimer = nullptr;
    bool brakeActive = false;
    bool needsZeroPWMCycle = false;
    TickType_t brakeStarted = 0;
    TickType_t brakeDuration = 0;

    void disableMotorEnables() {
        analogWrite(LEFT_MOTORS_PWM_PIN, 0);
        analogWrite(RIGHT_MOTORS_PWM_PIN, 0);
    }

    // Called with the scheduler's critical section held.
    void releaseBrake() {
        disableMotorEnables();
        brakeActive = false;
    }

    void expireBrake(TimerHandle_t) {
        taskENTER_CRITICAL();
        // An expiry from an earlier stop must not release a newer brake.
        if (brakeActive && xTaskGetTickCount() - brakeStarted >= brakeDuration) {
            releaseBrake();
        }
        taskEXIT_CRITICAL();
    }

    int signOf(int value) {
        return (value > 0) - (value < 0);
    }

    bool readVisionPose(VisionPose& pose) {
        static uint32_t lastSequence = 0;
        static unsigned long lastUpdateMs = 0;

        const uint32_t sequence = Enes100.poseSequence();
        if (!Enes100.isConnected() || !Enes100.isVisible() || sequence == 0) return false;

        const float x = Enes100.getX();
        const float y = Enes100.getY();
        const float theta = Enes100.getTheta();
        if (sequence != Enes100.poseSequence() || !Enes100.isVisible() ||
            !isfinite(x) || !isfinite(y) || !isfinite(theta) || x == -1.0f || y == -1.0f) return false;

        if (sequence != lastSequence) {
            lastSequence = sequence;
            lastUpdateMs = millis();
        }
        if (millis() - lastUpdateMs > maxPoseAgeMs) return false;

        pose = {x, y, normalizeAngle(lroundf(theta * (180.0f / PI)))};
        return true;
    }

    bool waitForPoseUpdate(uint32_t previousSequence, VisionPose& pose,
                           bool (*contactDetected)() = nullptr) {
        while (true) {
            if (contactDetected && contactDetected()) return false;
            if (Enes100.poseSequence() != previousSequence && readVisionPose(pose)) return true;
            delay(10);
        }
    }

    bool waitForSettledPose(unsigned long settleMs, VisionPose& pose,
                           bool (*contactDetected)() = nullptr) {
        const uint32_t beforeSettle = Enes100.poseSequence();
        delay(settleMs);
        return waitForPoseUpdate(beforeSettle, pose, contactDetected);
    }

    bool confirmStoppedPose(VisionPose& pose, bool (*contactDetected)() = nullptr) {
        delay(COMPLETED_ACTION_SETTLE_MS);
        // Wait for a new camera update after the full pause.
        return waitForPoseUpdate(Enes100.poseSequence(), pose, contactDetected);
    }

    void runMotorPulse(unsigned long durationMs, bool (*contactDetected)()) {
        const unsigned long started = millis();
        while (millis() - started < durationMs) {
            if (!Enes100.isConnected() || !Enes100.isVisible() ||
                (contactDetected && contactDetected())) return;
            delay(5);
        }
    }
}

float getX() {
    return Enes100.getX();
}

float getY() {
    return Enes100.getY();
}

int getThetaDegrees() {
    return normalizeAngle(
        lroundf(Enes100.getTheta() * 180.0f / PI)
    );
}

int normalizeAngle(int angle) {
    return (angle % 360 + 360) % 360;
}

int angleError(int target, int current) {
    return (normalizeAngle(target) - normalizeAngle(current) + 540) % 360 - 180;
}

void initDrivePins() {
    pinMode(LEFT_MOTORS_PWM_PIN, OUTPUT);
    pinMode(LEFT_MOTORS_IN1_PIN, OUTPUT);
    pinMode(LEFT_MOTORS_IN2_PIN, OUTPUT);

    pinMode(RIGHT_MOTORS_PWM_PIN, OUTPUT);
    pinMode(RIGHT_MOTORS_IN1_PIN, OUTPUT);
    pinMode(RIGHT_MOTORS_IN2_PIN, OUTPUT);

    disableMotorEnables();

    digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
    digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);

    brakeTimer = xTimerCreate("Motor brake", pdMS_TO_TICKS(FORWARD_ACTIVE_BRAKE_MS),
                             pdFALSE, nullptr, expireBrake);
}

void setMotors(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    if (leftSpeed == leftLastPWM &&
        rightSpeed == rightLastPWM)
        return;

    if (leftSpeed == 0 && rightSpeed == 0) {
        disableMotorEnables();

        digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
        digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);

        leftLastPWM = rightLastPWM = 0;
        leftLastDirection = rightLastDirection = 0;

        return;
    }

    taskENTER_CRITICAL();
    if (brakeActive) releaseBrake();
    const bool waitForZeroPWM = needsZeroPWMCycle;
    needsZeroPWMCycle = false;
    taskEXIT_CRITICAL();

    // Allow a full UNO R4 PWM cycle at 0% before setting the direction.
    if (waitForZeroPWM) delay(4);

    const int leftSign = signOf(leftSpeed);
    const int rightSign = signOf(rightSpeed);

    const bool directionChange =
        (leftSign && leftSign != leftLastDirection) ||
        (rightSign && rightSign != rightLastDirection);

    const bool starting =
        leftLastPWM == 0 && rightLastPWM == 0;

    if (directionChange || starting) {
        // Disable both sides before changing direction.
        disableMotorEnables();

        if (leftSign && leftSign != leftLastDirection) {
            digitalWrite(
                LEFT_MOTORS_IN1_PIN,
                leftSign > 0 ? HIGH : LOW
            );

            digitalWrite(
                LEFT_MOTORS_IN2_PIN,
                leftSign > 0 ? LOW : HIGH
            );
        }

        if (rightSign && rightSign != rightLastDirection) {
            digitalWrite(
                RIGHT_MOTORS_IN1_PIN,
                rightSign > 0 ? HIGH : LOW
            );

            digitalWrite(
                RIGHT_MOTORS_IN2_PIN,
                rightSign > 0 ? LOW : HIGH
            );
        }

        if (directionChange && !starting)
            delay(3);
    }

    analogWrite(LEFT_MOTORS_PWM_PIN, abs(leftSpeed));
    analogWrite(RIGHT_MOTORS_PWM_PIN, abs(rightSpeed));

    leftLastPWM = leftSpeed;
    rightLastPWM = rightSpeed;

    if (leftSign)
        leftLastDirection = leftSign;

    if (rightSign)
        rightLastDirection = rightSign;
}

void stopMoving() {
    setMotors(0, 0);
}

void brakeMoving() {
    if (!brakeTimer || leftLastPWM == 0 || leftLastPWM != rightLastPWM) {
        stopMoving();
        return;
    }

    const TickType_t duration = pdMS_TO_TICKS(leftLastPWM > 0 ? FORWARD_ACTIVE_BRAKE_MS
                                                            : REVERSE_ACTIVE_BRAKE_MS);

    taskENTER_CRITICAL();
    // L298N fast stop: both direction inputs LOW, both bridges enabled.
    disableMotorEnables();
    digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
    digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);
    analogWrite(LEFT_MOTORS_PWM_PIN, ACTIVE_BRAKE_PWM);
    analogWrite(RIGHT_MOTORS_PWM_PIN, ACTIVE_BRAKE_PWM);
    leftLastPWM = rightLastPWM = 0;
    leftLastDirection = rightLastDirection = 0;
    brakeStarted = xTaskGetTickCount();
    brakeDuration = duration;
    brakeActive = true;
    needsZeroPWMCycle = true;
    taskEXIT_CRITICAL();

    if (xTimerChangePeriod(brakeTimer, duration, 0) != pdPASS) {
        // Release the bridge if the timer could not be scheduled.
        taskENTER_CRITICAL();
        releaseBrake();
        taskEXIT_CRITICAL();
    }
}

VisionPose waitForVisionPose() {
    VisionPose pose;
    waitForSettledPose(0, pose);
    return pose;
}

namespace {
    bool turnToHeading(int target, int tolerance, bool (*contactDetected)(),
                       bool completeAction = false) {
        constexpr unsigned long coastMs = 100;
        constexpr unsigned long finalSettleMs = 250;
        constexpr int minimumPulseMs = 10;
        const int targetHeading = normalizeAngle(target);
        int lastError = 0;
        int lastPulseMs = 0;
        int pulseLimitMs = 100;

        brakeMoving();
        VisionPose pose;
        if (!waitForSettledPose(0, pose, contactDetected)) return false;
        while (true) {
            if (contactDetected && contactDetected()) return false;
            int error = angleError(targetHeading, pose.heading);
            if (abs(error) <= tolerance) {
                if (completeAction) {
                    if (!confirmStoppedPose(pose, contactDetected)) return false;
                } else if (lastPulseMs > 0) {
                    if (!waitForSettledPose(finalSettleMs - coastMs, pose, contactDetected)) return false;
                }
                error = angleError(targetHeading, pose.heading);
                if (abs(error) <= tolerance) {
                    if (contactDetected && contactDetected()) return false;
                    Serial.print("[TURN] Settled heading: ");
                    Serial.println(pose.heading);
                    return true;
                }
            }

            const int magnitude = abs(error);
            const bool crossed = error * lastError < 0 && abs(lastError) + magnitude < 180;
            if (crossed) pulseLimitMs = max(minimumPulseMs, lastPulseMs / 2);

            int pulseMs = magnitude <= 10 ? 20 : magnitude <= 25 ? 40 : 100;
            if (lastPulseMs == 0) pulseMs = min(50, pulseMs);
            if (lastPulseMs > 0 && abs(error - lastError) <= 1) {
                // Increase the pulse if friction prevents movement at the previous duration.
                pulseLimitMs = min(100, max(pulseLimitMs, lastPulseMs + 10));
                pulseMs = max(pulseMs, lastPulseMs + 10);
            }
            pulseMs = min(pulseMs, pulseLimitMs);
            lastError = error;
            lastPulseMs = pulseMs;

            const int speed = error > 0 ? TURN_SPEED : -TURN_SPEED;
            setMotors(-speed, speed);
            runMotorPulse(pulseMs, contactDetected);
            stopMoving();
            if (contactDetected && contactDetected()) return false;
            if (!waitForSettledPose(coastMs, pose, contactDetected)) return false;
        }
    }
}

bool rotateTo(int targetDegrees, int maxErrorDeg) {
    return turnToHeading(targetDegrees, maxErrorDeg, nullptr, true);
}

bool rotate(int degrees) {
    return rotateTo(waitForVisionPose().heading + degrees);
}

bool rotateCW90() {
    return rotate(-90);
}

bool rotateCCW90() {
    return rotate(90);
}

bool rotateCW45() {
    return rotate(-45);
}

bool rotateCCW45() {
    return rotate(45);
}

void moveForward() {
    setMotors(DRIVE_SPEED, DRIVE_SPEED);
}

void moveBackward() {
    setMotors(-DRIVE_SPEED, -DRIVE_SPEED);
}

void moveForwardAtFullPower() {
    setMotors(FULL_DRIVE_SPEED, FULL_DRIVE_SPEED);
}

namespace {
    bool driveToTarget(float x, float y, int heading, bool backwards,
                       int maxHeadingErrorDeg, bool pulseOnly, bool correctCrossTrack,
                       float stopTolerance = LONGITUDINAL_TOLERANCE_M,
                       bool (*contactDetected)() = nullptr) {
        const float radians = heading * (PI / 180.0f);
        const float travelSign = backwards ? -1.0f : 1.0f;
        const float directionX = cosf(radians) * travelSign;
        const float directionY = sinf(radians) * travelSign;
        constexpr int minimumPulseMs = 10;
        constexpr int maximumPulseMs = 150;
        bool drivingContinuously = false;
        bool hasDriven = false;
        bool checkingSettledPose = false;
        bool lastDriveBackwards = false;
        int lastPulseMs = 0;
        int pulseLimitMs = maximumPulseMs;
        VisionPose lastPulseStart{};
        VisionPose pose;
        if (!waitForSettledPose(0, pose, contactDetected)) return false;

        while (true) {
            if (contactDetected && contactDetected()) {
                brakeMoving();
                return false;
            }

            const float dx = x - pose.x;
            const float dy = y - pose.y;
            const float remaining = dx * directionX + dy * directionY;
            const float crossTrack = dy * directionX - dx * directionY;
            const bool correctCourse = correctCrossTrack && fabsf(crossTrack) > POSITION_TOLERANCE_M;
            int desiredHeading = heading;
            bool driveBackwards = backwards != (remaining < 0.0f);

            if (correctCourse) {
                const int bearing = normalizeAngle(lroundf(atan2f(dy, dx) * (180.0f / PI)));
                driveBackwards = abs(angleError(bearing, heading)) > 90;
                desiredHeading = normalizeAngle(bearing + (driveBackwards ? 180 : 0));
            }

            const bool aligned = abs(angleError(desiredHeading, pose.heading)) <= maxHeadingErrorDeg;
            if (drivingContinuously && (remaining <= BRAKE_APPROACH_DISTANCE_M || !aligned)) {
                brakeMoving();
                if (!waitForSettledPose(BRAKE_VISION_SETTLE_MS, pose, contactDetected)) return false;
                drivingContinuously = false;
                continue;
            }

            const bool reachedPosition = fabsf(remaining) <= stopTolerance && !correctCourse;
            // A generic axis move already in tolerance need not turn in place.
            const bool requiresHeading = correctCrossTrack || hasDriven;
            if (reachedPosition && (aligned || !requiresHeading)) {
                if (checkingSettledPose) return true;
                if (!confirmStoppedPose(pose, contactDetected)) return false;
                checkingSettledPose = true;
                continue;
            }
            checkingSettledPose = false;

            if (!aligned) {
                if (!turnToHeading(desiredHeading, min(3, maxHeadingErrorDeg), contactDetected)) return false;
                if (!waitForSettledPose(0, pose, contactDetected)) return false;
                continue;
            }

            if (!pulseOnly && remaining > BRAKE_APPROACH_DISTANCE_M) {
                if (driveBackwards) moveBackward();
                else moveForward();
                hasDriven = true;
                delay(10);
                drivingContinuously = readVisionPose(pose);
                if (!drivingContinuously) {
                    brakeMoving();
                    if (!waitForSettledPose(BRAKE_VISION_SETTLE_MS, pose, contactDetected)) return false;
                }
                continue;
            }

            const float distance = correctCourse ? hypotf(dx, dy) : fabsf(remaining);
            int pulseMs = distance > 0.10f ? 100 : distance > 0.05f ? 50 : 20;
            if (lastPulseMs > 0 && driveBackwards != lastDriveBackwards) {
                pulseLimitMs = max(minimumPulseMs, lastPulseMs / 2);
            } else if (lastPulseMs > 0 && hypotf(pose.x - lastPulseStart.x, pose.y - lastPulseStart.y) < 0.003f) {
                pulseLimitMs = min(maximumPulseMs, max(pulseLimitMs, lastPulseMs + 10));
                pulseMs = max(pulseMs, lastPulseMs + 10);
            }
            pulseMs = min(pulseMs, pulseLimitMs);
            lastPulseMs = pulseMs;
            lastPulseStart = pose;
            lastDriveBackwards = driveBackwards;

            if (driveBackwards) moveBackward();
            else moveForward();
            hasDriven = true;
            runMotorPulse(pulseMs, contactDetected);
            brakeMoving();
            if (contactDetected && contactDetected()) return false;
            if (!waitForSettledPose(BRAKE_VISION_SETTLE_MS, pose, contactDetected)) return false;
        }
    }
}

bool moveToWaypoint(float x, float y, int heading, bool (*contactDetected)()) {
    brakeMoving();
    const float tolerance = contactDetected ? PAYLOAD_CONTACT_APPROACH_TOLERANCE_M
                                            : LONGITUDINAL_TOLERANCE_M;
    return driveToTarget(x, y, heading, false, PAYLOAD_DRIVE_HEADING_ERROR_DEG,
                         true, true, tolerance, contactDetected);
}

bool moveTo(float x, float y, bool backwards, bool correctLateralDrift,
            int maxHeadingErrorDeg, bool pulseOnly) {
    brakeMoving();
    if (x == -1 && y == -1) return true;

    const VisionPose start = waitForVisionPose();
    const bool xOnly = y == -1;
    const bool yOnly = x == -1;
    int heading = start.heading;
    if (xOnly) {
        y = start.y;
        heading = (x >= start.x) != backwards ? 0 : 180;
    } else if (yOnly) {
        x = start.x;
        heading = (y >= start.y) != backwards ? 90 : 270;
    }

    return driveToTarget(x, y, heading, backwards, maxHeadingErrorDeg, pulseOnly,
                         correctLateralDrift && (xOnly || yOnly));
}

bool moveAlongAxisTo(float x, float y, int heading, int maxHeadingErrorDeg, float positionToleranceM) {
    brakeMoving();
    const VisionPose start = waitForVisionPose();
    return driveToTarget(x == -1 ? start.x : x, y == -1 ? start.y : y, heading,
                         false, maxHeadingErrorDeg, false, false, positionToleranceM);
}

void driveFullSpeedToX(float goalX, VisionPose pose) {
    uint32_t lastSequence = Enes100.poseSequence();
    unsigned long lastPoseMs = millis();

    while (true) {
        if (pose.x >= goalX) {
            brakeMoving();
            confirmStoppedPose(pose);
            if (pose.x >= goalX) return;
            lastSequence = Enes100.poseSequence();
            lastPoseMs = millis();
        }

        moveForwardAtFullPower();
        delay(5);

        const uint32_t sequence = Enes100.poseSequence();
        if (sequence != lastSequence && readVisionPose(pose)) {
            lastSequence = sequence;
            lastPoseMs = millis();
        } else if (millis() - lastPoseMs >= maxPoseAgeMs) {
            // Keep driving through brief occlusions; brake if tracking stays unavailable.
            brakeMoving();
            pose = waitForVisionPose();
            lastSequence = Enes100.poseSequence();
            lastPoseMs = millis();
        }
    }
}
