#include <math.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"

namespace {
    struct Pose { float x, y, heading; }; // meters, meters, degrees
    Pose pose = {FALLBACK_START_X_M, FALLBACK_START_Y_M, FALLBACK_START_HEADING_DEG};

    int leftCommand = 0, rightCommand = 0;
    int leftDirection = 0, rightDirection = 0;

    unsigned long lastUpdateMs = 0;
    unsigned long runStartTime = 0;
    bool sawVision = false;
    uint32_t lastPoseSequence = 0;
    unsigned long lastVisionMs = 0;

    int signOf(int value) {
        return (value > 0) - (value < 0);
    }

    float wrapDegrees(float degrees) {
        while (degrees >= 180.0f)
            degrees -= 360.0f;
        while (degrees < -180.0f)
            degrees += 360.0f;
        
        return degrees;
    }

    bool validVision() {
        if (!USE_VISION_FEEDBACK || !Enes100.isConnected() || !Enes100.isVisible())
            return false;
        
        const float x = Enes100.getX();
        const float y = Enes100.getY();
        const float theta = Enes100.getTheta();

        return isfinite(x) && isfinite(y) && isfinite(theta) &&
               x >= 0 && x <= ARENA_LENGTH_M &&
               y >= 0 && y <= ARENA_WIDTH_M;
    }

    // Estimate movement from commanded PWM between camera observations.
    // When there is no camera this becomes calibrated, timed dead-reckoning.
    void updatePose() {
        const unsigned long now = millis();
        
        if (lastUpdateMs != 0) {
            const float dt = (now - lastUpdateMs) / 1000.0f;
            const float speed = (leftCommand + rightCommand) * 0.5f /
                                    CALIBRATION_PWM * FALLBACK_DRIVE_M_PER_S;
            const float turnRate = (rightCommand - leftCommand) * 0.5f /
                                    CALIBRATION_PWM * FALLBACK_TURN_DEG_PER_S;
            const float middleHeading = (pose.heading + turnRate * dt * 0.5f) * PI / 180.0f;
            pose.x += speed * dt * cosf(middleHeading);
            pose.y += speed * dt * sinf(middleHeading);
            pose.heading = wrapDegrees(pose.heading + turnRate * dt);
        }
        lastUpdateMs = now;

        if (validVision()) {
            const uint32_t sequence = Enes100.poseSequence();
            if (sequence != 0 && (!sawVision || sequence != lastPoseSequence)) {
                const float x = Enes100.getX();
                const float y = Enes100.getY();
                const float theta = Enes100.getTheta();
                // Reject a pose read while the network task was changing it.
                if (sequence == Enes100.poseSequence() &&
                    isfinite(x) && isfinite(y) && isfinite(theta) &&
                    x >= 0 && x <= ARENA_LENGTH_M &&
                    y >= 0 && y <= ARENA_WIDTH_M) {
                    pose = {x, y, wrapDegrees(theta * 180.0f / PI)};
                    lastPoseSequence = sequence;
                    lastVisionMs = now;
                    sawVision = true;
                }
            }
        }
    }

    // Wait for a frame received AFTER a completed turn pulse.
    // Retry once; a disconnected or unresponsive camera never blocks movement.
    void waitForNextFrame(uint32_t previousSequence) {
        for (int attempt = 0; attempt < 2; ++attempt) {
            const unsigned long start = millis();
            while (millis() - start < 450UL) {
                updatePose();
                if (lastPoseSequence != previousSequence) return;
                if (!Enes100.isConnected() || !Enes100.isVisible()) return;
                delay(10);
            }
        }
    }

    // A fast initial pivot, then lower PWM and shorter pulses near the target.
    void turnPulse(float degreesRemaining) {
        const float fraction = min(1.0f, fabsf(degreesRemaining) / 60.0f);
        const int pwm = constrain((int)lroundf(MIN_TURN_PWM +
            (TURN_SPEED - MIN_TURN_PWM) * fraction), 0, 255);
        const float rate = max(1.0f, FALLBACK_TURN_DEG_PER_S * pwm / CALIBRATION_PWM);
        const int pulseMs = constrain(
            (int)(0.65f * fabsf(degreesRemaining) * 1000.0f / rate),
            30, 160);
        if (degreesRemaining > 0)
            setMotors(-pwm, pwm);  // counterclockwise
        else
            setMotors(pwm, -pwm);  // clockwise
        delay(pulseMs);
        stopMoving();

        if (USE_VISION_FEEDBACK && Enes100.isConnected() && Enes100.isVisible()) {
            updatePose();
            waitForNextFrame(lastPoseSequence);
        } else {
            delay(25); // Small settling time for timed fallback.
        }
    }
}

void startRunTimer() { runStartTime = millis(); }

int getDriveSpeed() {
    return millis() - runStartTime >= RUN_DURATION_MS - HIGH_SPEED_WINDOW_MS
        ? FAST_DRIVE_SPEED : DRIVE_SPEED;
}

bool visionUsable() {
    updatePose();
    return validVision() && sawVision && millis() - lastVisionMs <= 850UL;
}
float getRobotX() { updatePose(); return pose.x; }
float getRobotY() { updatePose(); return pose.y; }
int getThetaDegrees() { updatePose(); return normalizeAngle(lroundf(pose.heading)); }

int normalizeAngle(int angle) { return (angle % 360 + 360) % 360; }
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
    analogWrite(LEFT_MOTORS_PWM_PIN, 0);
    analogWrite(RIGHT_MOTORS_PWM_PIN, 0);
    digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
    digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);
    lastUpdateMs = millis();
}

void setMotors(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);
    if (leftSpeed == leftCommand && rightSpeed == rightCommand) return;
    updatePose(); // Integrate the PREVIOUS motor command before changing it.

    if (leftSpeed == 0 && rightSpeed == 0) {
        // L298N: enabled + equal IN inputs = active brake. Apply only briefly,
        // then release to avoid holding current through the four motors.
        analogWrite(LEFT_MOTORS_PWM_PIN, 0);
        analogWrite(RIGHT_MOTORS_PWM_PIN, 0);
        digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
        digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);
        if (USE_ACTIVE_BRAKE) {
            analogWrite(LEFT_MOTORS_PWM_PIN, 255);
            analogWrite(RIGHT_MOTORS_PWM_PIN, 255);
            delay(BRAKE_DURATION_MS);
            analogWrite(LEFT_MOTORS_PWM_PIN, 0);
            analogWrite(RIGHT_MOTORS_PWM_PIN, 0);
        }
        leftCommand = rightCommand = 0;
        leftDirection = rightDirection = 0;
        return;
    }

    turnFanOff();
    const int leftSign = signOf(leftSpeed);
    const int rightSign = signOf(rightSpeed);
    const bool directionChange =
        (leftSign && leftSign != leftDirection) ||
        (rightSign && rightSign != rightDirection);
    const bool starting = leftCommand == 0 && rightCommand == 0;

    if (directionChange || starting) {
        // Disable BOTH sides before updating either direction or restarting.
        analogWrite(LEFT_MOTORS_PWM_PIN, 0);
        analogWrite(RIGHT_MOTORS_PWM_PIN, 0);
        if (leftSign && leftSign != leftDirection) {
            digitalWrite(LEFT_MOTORS_IN1_PIN, leftSign > 0 ? HIGH : LOW);
            digitalWrite(LEFT_MOTORS_IN2_PIN, leftSign > 0 ? LOW : HIGH);
        }
        if (rightSign && rightSign != rightDirection) {
            digitalWrite(RIGHT_MOTORS_IN1_PIN, rightSign > 0 ? HIGH : LOW);
            digitalWrite(RIGHT_MOTORS_IN2_PIN, rightSign > 0 ? LOW : HIGH);
        }
        if (directionChange && !starting) delay(3); // Brief neutral time on reversal.
    }

    // Back-to-back PWM writes; the two physical motors need not accelerate equally.
    analogWrite(LEFT_MOTORS_PWM_PIN, abs(leftSpeed));
    analogWrite(RIGHT_MOTORS_PWM_PIN, abs(rightSpeed));
    leftCommand = leftSpeed;
    rightCommand = rightSpeed;
    if (leftSign) leftDirection = leftSign;
    if (rightSign) rightDirection = rightSign;
}

void stopMoving() { setMotors(0, 0); }
void moveForward() { setMotors(getDriveSpeed(), getDriveSpeed()); }
void moveBackward() { setMotors(-getDriveSpeed(), -getDriveSpeed()); }

bool rotateTo(int targetDegrees) {
    targetDegrees = normalizeAngle(targetDegrees);
    const unsigned long start = millis();
    while (millis() - start < TURN_TIMEOUT_MS) {
        const int remaining = angleError(targetDegrees, getThetaDegrees());
        if (abs(remaining) <= HEADING_TOLERANCE_DEG) {
            stopMoving();
            return true;
        }
        turnPulse((float)remaining);
    }
    stopMoving();
    return false;
}

// Track cumulative rotation so +180 and -180 keep the requested direction.
bool rotate(int degrees) {
    if (degrees == 0) return true;
    const unsigned long start = millis();
    float turned = 0.0f;
    float previous = (float)getThetaDegrees();
    while (millis() - start < TURN_TIMEOUT_MS) {
        const float remaining = degrees - turned;
        if (fabsf(remaining) <= HEADING_TOLERANCE_DEG) {
            stopMoving();
            return true;
        }
        turnPulse(remaining);
        const float heading = (float)getThetaDegrees();
        turned += wrapDegrees(heading - previous);
        previous = heading;
    }
    stopMoving();
    return false;
}

bool rotateCW90() { return rotate(-90); }
bool rotateCCW90() { return rotate(90); }
bool rotateCW45() { return rotate(-45); }
bool rotateCCW45() { return rotate(45); }

void driveHeading(int headingDegrees, bool backwards, int speed) {
    if (speed <= 0) speed = getDriveSpeed();
    const int error = angleError(headingDegrees, getThetaDegrees());
    const int correction = constrain(error * 2, -70, 70);
    const int base = backwards ? -speed : speed;
    setMotors(base - correction, base + correction);
}

bool moveTo(float x, float y, bool backwards, bool (*stopCondition)()) {
    stopMoving();
    const float startX = getRobotX(), startY = getRobotY();
    const float pathX = x - startX, pathY = y - startY;
    const float totalDistance2 = pathX * pathX + pathY * pathY;
    if (totalDistance2 <= POSITION_TOLERANCE_M * POSITION_TOLERANCE_M)
        return true;

    const unsigned long start = millis();
    while (millis() - start < MOVE_TIMEOUT_MS) {
        if (stopCondition && stopCondition()) {
            stopMoving();
            return true;
        }

        const float dx = x - getRobotX(), dy = y - getRobotY();
        const float distance = sqrtf(dx * dx + dy * dy);
        // Arrival or crossing the target plane near the route's centerline.
        const float progress = (getRobotX() - startX) * pathX +
                               (getRobotY() - startY) * pathY;
        const float cross = fabsf((getRobotX() - startX) * pathY -
                                  (getRobotY() - startY) * pathX);
        if (distance <= POSITION_TOLERANCE_M ||
            (progress >= totalDistance2 && cross < 0.08f * sqrtf(totalDistance2))) {
            stopMoving();
            return true;
        }

        const int heading = normalizeAngle(lroundf(atan2f(dy, dx) * 180.0f / PI)
                          + (backwards ? 180 : 0));
        if (abs(angleError(heading, getThetaDegrees())) > 35) {
            stopMoving();
            if (!rotateTo(heading)) return false;
        } else {
            int speed = getDriveSpeed();
            if (distance < 0.18f) speed = min(speed, 160);
            driveHeading(heading, backwards, speed);
            delay(40);
        }
    }
    stopMoving();
    return false;
}