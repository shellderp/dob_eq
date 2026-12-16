#include <AccelStepper.h>

constexpr int STEP_PIN = 18;
constexpr int DIR_PIN = 19;
constexpr int ENABLE_PIN = 21;
constexpr int BUTTON_PIN = 0; // Built-in BOOT button

constexpr int FULL_STEPS = 200;
constexpr int MICROSTEPS = 64;

// Tracking settings
constexpr float ROLLER_DIAMETER_MM = 8.0f;
constexpr float TRACKING_RPM = 0.085f * (8.0f / ROLLER_DIAMETER_MM);
constexpr float REWIND_RPM = 5.0f;

constexpr float SPEED_ADJUSTMENT = 1.0f;
constexpr bool REVERSE_DIRECTION = false;

constexpr float DIRECTION = REVERSE_DIRECTION ? -1.0f : 1.0f;

constexpr float TRACKING_SPEED =
    TRACKING_RPM * FULL_STEPS * MICROSTEPS
    / 60.0f * SPEED_ADJUSTMENT * DIRECTION;

constexpr float REWIND_SPEED =
    -REWIND_RPM * FULL_STEPS * MICROSTEPS
    / 60.0f * DIRECTION;

AccelStepper motor(
    AccelStepper::DRIVER,
    STEP_PIN,
    DIR_PIN
);

void setup() {
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, HIGH);

    motor.setMaxSpeed(5000);
    motor.setMinPulseWidth(3);
    motor.setSpeed(TRACKING_SPEED);

    digitalWrite(ENABLE_PIN, LOW);
}

void loop() {
    bool rewinding = digitalRead(BUTTON_PIN) == LOW;

    if (rewinding) {
        motor.setSpeed(REWIND_SPEED);
    } else {
        motor.setSpeed(TRACKING_SPEED);
    }

    motor.runSpeed();
}
