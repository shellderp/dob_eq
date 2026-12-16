#include <AccelStepper.h>

constexpr int STEP_PIN = 18;
constexpr int DIR_PIN = 19;
constexpr int ENABLE_PIN = 21;
constexpr int BUTTON_PIN = 0; // Built-in BOOT button
constexpr unsigned long DEBOUNCE_MS = 30;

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

constexpr float SPEED_CYCLE[] = {0.0f, TRACKING_SPEED, 0.0f, REWIND_SPEED};
constexpr size_t CYCLE_LENGTH = sizeof(SPEED_CYCLE) / sizeof(SPEED_CYCLE[0]);
size_t cycleIndex = 0;

AccelStepper motor(
    AccelStepper::DRIVER,
    STEP_PIN,
    DIR_PIN
);

bool buttonPressed() {
    const bool pressed = digitalRead(BUTTON_PIN) == LOW;
    const unsigned long now = millis();
    static bool lastReading = pressed;
    static bool stablePressed = pressed;
    static unsigned long changedAt = 0;

    if (pressed != lastReading) {
        lastReading = pressed;
        changedAt = now;
    }

    if (pressed != stablePressed && now - changedAt >= DEBOUNCE_MS) {
        stablePressed = pressed;
        return pressed;
    }
    return false;
}

void setup() {
    // Preload the active-low enable pin so the driver stays off during setup.
    digitalWrite(ENABLE_PIN, HIGH);
    pinMode(ENABLE_PIN, OUTPUT);
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    motor.setMaxSpeed(5000);
    motor.setMinPulseWidth(3);
    motor.setSpeed(SPEED_CYCLE[cycleIndex]);
}

void loop() {
    if (buttonPressed()) {
        cycleIndex = (cycleIndex + 1) % CYCLE_LENGTH;
        // Keep the TMC2209 enabled at zero speed so it can hold position.
        digitalWrite(ENABLE_PIN, LOW);
        motor.setSpeed(SPEED_CYCLE[cycleIndex]);
    }

    motor.runSpeed();
}
