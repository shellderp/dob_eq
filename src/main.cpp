#include <AccelStepper.h>

constexpr int STEP_PIN = 18;
constexpr int DIR_PIN = 19;
constexpr int ENABLE_PIN = 21;
constexpr int BOOT_BUTTON_PIN = 0; // Built-in button to GND
constexpr int EXTERNAL_BUTTON_PIN = 5; // Normally open button to GND
#ifdef LED_BUILTIN
constexpr int LED_PIN = LED_BUILTIN;
#else
constexpr int LED_PIN = 2; // Generic esp32dev assumes an active-high LED on GPIO2.
#endif
constexpr unsigned long DEBOUNCE_MS = 30;

constexpr int FULL_STEPS = 200;
constexpr int MICROSTEPS = 64;

// Tracking settings
constexpr float ROLLER_DIAMETER_MM = 8.75f;
constexpr float TRACKING_RPM = 0.085f * (8.0f / ROLLER_DIAMETER_MM);
constexpr float REWIND_RPM = 20.0f;

constexpr float SPEED_ADJUSTMENT = 1.0f;
constexpr bool REVERSE_DIRECTION = false;

constexpr float DIRECTION = REVERSE_DIRECTION ? -1.0f : 1.0f;

constexpr float TRACKING_SPEED =
    TRACKING_RPM * FULL_STEPS * MICROSTEPS
    / 60.0f * SPEED_ADJUSTMENT * DIRECTION;

constexpr float REWIND_SPEED =
    -REWIND_RPM * FULL_STEPS * MICROSTEPS
    / 60.0f * DIRECTION;

enum class LedPattern { Off, Steady, FastBlink };

struct MotorState {
    float speed;
    LedPattern led;
};

constexpr MotorState CYCLE[] = {
    {TRACKING_SPEED, LedPattern::Steady},
    {REWIND_SPEED, LedPattern::FastBlink},
    {0.0f, LedPattern::Off}, // Tracking next
};
constexpr size_t CYCLE_LENGTH = sizeof(CYCLE) / sizeof(CYCLE[0]);
size_t nextState = 0;
LedPattern ledPattern = LedPattern::Off;
unsigned long stateStartedAt = 0;

AccelStepper motor(
    AccelStepper::DRIVER,
    STEP_PIN,
    DIR_PIN
);

bool buttonPressed(unsigned long now) {
    // Treat overlapping presses as one action until both buttons are released.
    const bool pressed = digitalRead(BOOT_BUTTON_PIN) == LOW ||
                         digitalRead(EXTERNAL_BUTTON_PIN) == LOW;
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

void updateLed(unsigned long now) {
    const bool on = ledPattern == LedPattern::Steady ||
        (ledPattern == LedPattern::FastBlink && (now - stateStartedAt) % 250 < 125);

    static bool wasOn = false;
    if (on != wasOn) {
        digitalWrite(LED_PIN, on ? HIGH : LOW);
        wasOn = on;
    }
}

void setup() {
    // Preload the active-low enable pin so the driver stays off during setup.
    digitalWrite(ENABLE_PIN, HIGH);
    pinMode(ENABLE_PIN, OUTPUT);
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
    pinMode(EXTERNAL_BUTTON_PIN, INPUT_PULLUP);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    motor.setMaxSpeed(5000);
    motor.setMinPulseWidth(3);
    motor.setSpeed(0.0f);
}

void loop() {
    const unsigned long now = millis();
    if (buttonPressed(now)) {
        const MotorState& state = CYCLE[nextState];
        nextState = (nextState + 1) % CYCLE_LENGTH;
        // Keep the TMC2209 enabled at zero speed so it can hold position.
        digitalWrite(ENABLE_PIN, LOW);
        motor.setSpeed(state.speed);
        ledPattern = state.led;
        stateStartedAt = now;
    }

    motor.runSpeed();
    updateLed(now);
}
