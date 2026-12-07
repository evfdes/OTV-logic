#include <math.h>
#include <Enes100.h>
#include "config.h"
#include "drive.h"
#include "mission.h"

namespace {
    int leftLastPWM = 0, rightLastPWM = 0;
    int leftLastDirection = 0, rightLastDirection = 0;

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

    analogWrite(LEFT_MOTORS_PWM_PIN, 0);
    analogWrite(RIGHT_MOTORS_PWM_PIN, 0);

    digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
    digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
    digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);
}

void setMotors(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    if (leftSpeed == leftLastPWM &&
        rightSpeed == rightLastPWM)
        return;

    if (leftSpeed == 0 && rightSpeed == 0) {
        analogWrite(LEFT_MOTORS_PWM_PIN, 0);
        analogWrite(RIGHT_MOTORS_PWM_PIN, 0);

        digitalWrite(LEFT_MOTORS_IN1_PIN, LOW);
        digitalWrite(LEFT_MOTORS_IN2_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN1_PIN, LOW);
        digitalWrite(RIGHT_MOTORS_IN2_PIN, LOW);

        leftLastPWM = rightLastPWM = 0;
        leftLastDirection = rightLastDirection = 0;

        return;
    }

    const int leftSign = signOf(leftSpeed);
    const int rightSign = signOf(rightSpeed);

    const bool directionChange =
        (leftSign && leftSign != leftLastDirection) ||
        (rightSign && rightSign != rightLastDirection);

    const bool starting =
        leftLastPWM == 0 && rightLastPWM == 0;

    if (directionChange || starting) {
        // Disable both sides before changing direction.
        analogWrite(LEFT_MOTORS_PWM_PIN, 0);
        analogWrite(RIGHT_MOTORS_PWM_PIN, 0);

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

bool rotateTo(int targetDegrees) {

    targetDegrees = normalizeAngle(targetDegrees);
    int remaining = angleError(targetDegrees, getThetaDegrees());

    const int initialRemaining = remaining > 0 ? 1 : -1;
    bool firstPulse = true;
    bool overshot = false;

    Enes100.println("Rotating to " + String(targetDegrees) + " degrees, remaining: " + String(remaining) + " degrees");

    while (true) {
        remaining = angleError(targetDegrees, getThetaDegrees());

        // Detect overshoot.
        if (remaining * initialRemaining < 0) {
            overshot = true;
            Enes100.println("Overshot target angle.");
        }

        // Accept 1 degree normally, or 5 degrees after overshooting.
        if (abs(remaining) <= (overshot ? MAX_HEADING_TOLERANCE_DEG : IDEAL_HEADING_TOLERANCE_DEG)) {
            stopMoving();
            Enes100.println("Turn complete");
            return true;
        }

        // Determine pulse duration.
        int pulseMs;

        if (abs(remaining) <= MAX_HEADING_TOLERANCE_DEG)
            pulseMs = 100;
        else if (firstPulse)
            pulseMs = 150;
        else
            pulseMs = 130;

        // Turn toward target.
        if (remaining > 0) {
            Enes100.println("Turning CCW");
            setMotors(-255, 255);  // CCW
        } else {
            Enes100.println("Turning CW");
            setMotors(255, -255);  // CW
        }

        delay(pulseMs);
        stopMoving();
        delay(200);

        firstPulse = false;
    }
}

bool rotate(int degrees) {
    return rotateTo(getThetaDegrees() + degrees);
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


bool moveTo(float x, float y, bool backwards) {
    stopMoving();

    const float startX = getX();
    const float startY = getY();

    const bool xOnly = x != -1 && y == -1;
    const bool yOnly = y != -1 && x == -1;

    const int xDirection = (x > startX) - (x < startX);
    const int yDirection = (y > startY) - (y < startY);

    const String primaryAxis = xOnly ? "X" : "Y";
    const String lateralAxis = xOnly ? "Y" : "X";

    // Determine intended cardinal heading.
    int intendedHeading = getThetaDegrees();

    if (xOnly && xDirection != 0)
        intendedHeading = xDirection > 0 ? 0 : 180;
    else if (yOnly && yDirection != 0)
        intendedHeading = yDirection > 0 ? 90 : 270;

    if ((xOnly && xDirection != 0) ||
        (yOnly && yDirection != 0)) {
        if (backwards)
            intendedHeading = normalizeAngle(intendedHeading + 180);
    }

    // Movement summary.
    Enes100.println("");
    Enes100.println("========== MOVEMENT START ==========");
    Enes100.println("");

    Enes100.println(
        String("Mode: ") + (backwards ? "BACKWARD" : "FORWARD") +
        " | " + (xOnly ? "X-axis" : yOnly ? "Y-axis" : "Both axes")
    );

    Enes100.println("Start: X=" + String(startX, 3) +
        ", Y=" + String(startY, 3) + " m");

    String goalX = x == -1
        ? "Maintain X=" + String(startX, 3)
        : String("X ") + (xDirection > 0 ? ">= " :
                          xDirection < 0 ? "<= " : "= ") + String(x, 3);

    String goalY = y == -1
        ? "Maintain Y=" + String(startY, 3)
        : String("Y ") + (yDirection > 0 ? ">= " :
                          yDirection < 0 ? "<= " : "= ") + String(y, 3);

    Enes100.println("Goal:  " + goalX + " m | " + goalY + " m");

    Enes100.println("Heading: " + String(getThetaDegrees()) +
        " deg (intended: " + String(intendedHeading) + " deg)");

    Enes100.println("");

    bool continuousMovement = false;

    while (true) {
        const float currentX = getX();
        const float currentY = getY();

        const float dx = x == -1 ? 0 : max(0.0f, (x - currentX) * xDirection);
        const float dy = y == -1 ? 0 : max(0.0f, (y - currentY) * yDirection);

        // Target coordinates reached or crossed.
        if (dx == 0 && dy == 0) {
            stopMoving();
            continuousMovement = false;

            // No lateral correction for diagonal movements.
            if (!xOnly && !yOnly) {
                Enes100.println("\n[CHECK] Both coordinates | PASS");
                Enes100.println("========== MOVEMENT COMPLETE ==========");
                Enes100.println("Final: X=" + String(getX(), 3) + ", Y=" + String(getY(), 3) + " m");
                return true;
            }
            delay(300);

            // Recheck primary coordinate after stopping.
            const float primaryPosition = xOnly ? getX() : getY();
            const float primaryRemaining = xOnly ? (x - primaryPosition) * xDirection : (y - primaryPosition) * yDirection;

            if (primaryRemaining > 0) {
                Enes100.println("\n[CHECK] " + primaryAxis + "=" + String(primaryPosition, 3) + " m | FAIL (" + String(primaryRemaining * 100, 1) + " cm left)");
                continue;
            }

            Enes100.println("[CHECK] " + primaryAxis + "=" + String(primaryPosition, 3) + " m | PASS");

            // Calculate lateral displacement.
            const float lateralPosition = xOnly ? getY() : getX();
            const float lateralError = xOnly ? startY - lateralPosition : startX - lateralPosition;
            const bool lateralSatisfied = fabsf(lateralError) <= POSITION_TOLERANCE_M;

            Enes100.println("[CHECK] " + lateralAxis + "=" + String(lateralPosition, 3) + " m | " + (lateralSatisfied ? "PASS" : "FAIL") + " (" + String(fabsf(lateralError) * 100, 1) + " cm drift)");

            if (lateralSatisfied) {
                Enes100.println("\n========== MOVEMENT COMPLETE ==========");
                Enes100.println("Final: X=" + String(getX(), 3) + ", Y=" + String(getY(), 3) + " m");
                return true;
            }

            Enes100.println("\n---------- LATERAL CORRECTION ----------\n");

            const int lateralDirection = lateralError > 0 ? 1 : -1;

            // Turn toward the original lateral coordinate.
            const int correctionHeading = xOnly ? (lateralDirection > 0 ? 90 : 270) : (lateralDirection > 0 ? 0 : 180);

            Enes100.println("[TURN] Face " + String(correctionHeading) + " deg (" + (lateralDirection > 0 ? "+" : "-") + lateralAxis + ")");

            rotateTo(correctionHeading);

            // Pulse forward until the original coordinate is crossed.
            while (true) {
                const float remaining = xOnly ? (startY - getY()) * lateralDirection : (startX - getX()) * lateralDirection;

                if (remaining <= 0) {
                    Enes100.println("[FIX " + lateralAxis + "] Original " + lateralAxis + " crossed");
                    break;
                }
                const int pulseMs = remaining <= 0.05f ? 120 : 150;

                moveForward();
                delay(pulseMs);
                stopMoving();

                Enes100.println("[FIX " + lateralAxis + "] " + String(pulseMs) + " ms pulse | " + String(remaining * 100, 1) + " cm left");
                delay(300);
            }

            // Restore intended heading.
            Enes100.println("\n[TURN] Restore heading to " + String(intendedHeading) + " deg");

            rotateTo(intendedHeading);

            Enes100.println("\n---------- VERIFY POSITION ----------\n");

            // Recheck both primary position and lateral displacement.
            continue;
        }

        const float distance = sqrtf(dx * dx + dy * dy);

        if (distance <= 0.40f) {
            const int pulseMs = distance <= 0.15f ? 120 : 150;

            backwards ? moveBackward() : moveForward();

            delay(pulseMs);
            stopMoving();

            Enes100.println("[DRIVE] " + String(pulseMs) + " ms pulse | " + String(distance * 100, 1) + " cm left");
            
            delay(300);
            continuousMovement = false;

        } else {
            if (!continuousMovement) {
                Enes100.println("[DRIVE] Continuous | " + String(distance * 100, 1) + " cm left");
                continuousMovement = true;
            }

            backwards ? moveBackward() : moveForward();
            delay(10);
        }
    }
}