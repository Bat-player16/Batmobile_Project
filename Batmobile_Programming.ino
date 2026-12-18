#include <Arduino.h>
#include <Servo.h>

#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/interrupt.h>

// =====================================================
// 1. PIN DEFINITIONS
// =====================================================

// Button inputs
const uint8_t SLEEP_BUTTON_PIN = 2;

const uint8_t REVERSE_BUTTON_1 = 3;
const uint8_t REVERSE_BUTTON_2 = 4;

const uint8_t FORWARD_BUTTON_1 = A0;
const uint8_t FORWARD_BUTTON_2 = A1;

// Outputs
const uint8_t FORWARD_PWM_PIN = 5;
const uint8_t REVERSE_PWM_PIN = 6;

const uint8_t SERVO_SIGNAL_PIN = A5;

// Horn pins
const uint8_t HORN_BUTTON_PIN = 8; // PB0, physical pin 12
const uint8_t HORN_OUTPUT_PIN = A4; // PC4, physical pin 27

// Joystick
const int JOYSTICK_ADC_PIN = 6; // ADC6, physical pin 19


// =====================================================
// 2. BUTTON DEBOUNCING
// =====================================================

const unsigned long DEBOUNCE_MS = 25;

class DebouncedButton {

private:
    uint8_t pin;

    bool stablePressed = false;
    bool lastRawPressed = false;
    bool justPressed = false;

    unsigned long lastChangeTime = 0;

public:

    DebouncedButton(uint8_t buttonPin) {
        pin = buttonPin;
    }

    void begin() {
        pinMode(pin, INPUT_PULLUP);

        bool initialState = (digitalRead(pin) == LOW);

        stablePressed = initialState;
        lastRawPressed = initialState;

        lastChangeTime = millis();
    }

    void update() {
        justPressed = false;

        bool rawPressed = (digitalRead(pin) == LOW);

        if (rawPressed != lastRawPressed) {
            lastRawPressed = rawPressed;
            lastChangeTime = millis();
        }

        if ((millis() - lastChangeTime >= DEBOUNCE_MS)
            && (rawPressed != stablePressed)) {

            stablePressed = rawPressed;

            if (stablePressed) {
                justPressed = true;
            }
        }
    }

    bool isPressed() const {
        return stablePressed;
    }

    bool wasJustPressed() const {
        return justPressed;
    }
};


// Initialize button objects

DebouncedButton sleepButton(SLEEP_BUTTON_PIN);

DebouncedButton reverseButton1(REVERSE_BUTTON_1);
DebouncedButton reverseButton2(REVERSE_BUTTON_2);

DebouncedButton forwardButton1(FORWARD_BUTTON_1);
DebouncedButton forwardButton2(FORWARD_BUTTON_2);


// =====================================================
// 3. HORN CONTROL
// =====================================================

void initializeHornPins() {
    pinMode(HORN_BUTTON_PIN, INPUT_PULLUP);
    pinMode(HORN_OUTPUT_PIN, OUTPUT);

    digitalWrite(HORN_OUTPUT_PIN, LOW);
}

bool hornWasPressed = false;

void updateHorn() {

    // Button is active LOW.
    // Horn output is HIGH while pressed.

    bool hornPressed = (digitalRead(HORN_BUTTON_PIN) == LOW);

    digitalWrite(HORN_OUTPUT_PIN, hornPressed ? HIGH : LOW);

    // Print only when button is pressed.

    if (hornPressed && !hornWasPressed) {
        Serial.println("HORN PRESSED");
    }

    hornWasPressed = hornPressed;
}


// =====================================================
// 4. DRIVE CONTROL
// =====================================================

enum DriveDirection {
    DRIVE_STOPPED,
    DRIVE_FORWARD,
    DRIVE_REVERSE
};

DriveDirection driveDirection = DRIVE_STOPPED;

uint8_t drivePWM = 0;

// Acceleration settings

const uint8_t RAMP_STEP = 4;
const unsigned long RAMP_INTERVAL_MS = 10;

unsigned long lastRampUpdate = 0;


// Immediately stop both outputs

void stopDriveImmediately() {

    drivePWM = 0;
    driveDirection = DRIVE_STOPPED;

    analogWrite(FORWARD_PWM_PIN, 0);
    analogWrite(REVERSE_PWM_PIN, 0);
}


// Apply PWM to selected direction

void applyDriveOutputs() {

    uint8_t forwardValue = 0;
    uint8_t reverseValue = 0;

    if (driveDirection == DRIVE_FORWARD) {
        forwardValue = drivePWM;
    }
    else if (driveDirection == DRIVE_REVERSE) {
        reverseValue = drivePWM;
    }

    analogWrite(FORWARD_PWM_PIN, forwardValue);
    analogWrite(REVERSE_PWM_PIN, reverseValue);
}


// Update driving logic

void updateDrive() {

    bool forwardRequested =
        forwardButton1.isPressed() &&
        forwardButton2.isPressed();

    bool reverseRequested =
        reverseButton1.isPressed() &&
        reverseButton2.isPressed();


    // Both directions requested:
    // Immediately stop.

    if (forwardRequested && reverseRequested) {

        stopDriveImmediately();

        lastRampUpdate = millis();

        return;
    }


    // Determine requested direction

    DriveDirection requestedDirection = DRIVE_STOPPED;

    if (forwardRequested) {
        requestedDirection = DRIVE_FORWARD;
    }
    else if (reverseRequested) {
        requestedDirection = DRIVE_REVERSE;
    }


    unsigned long now = millis();


    if (now - lastRampUpdate >= RAMP_INTERVAL_MS) {

        lastRampUpdate = now;


        // Direction change:
        // Ramp down before switching.

        if (requestedDirection != driveDirection) {

            if (drivePWM > RAMP_STEP) {
                drivePWM -= RAMP_STEP;
            }
            else {
                drivePWM = 0;
                driveDirection = requestedDirection;
            }
        }


        // No command: gradually decelerate.

        else if (requestedDirection == DRIVE_STOPPED) {

            if (drivePWM > RAMP_STEP) {
                drivePWM -= RAMP_STEP;
            }
            else {
                drivePWM = 0;
            }
        }


        // Active command: accelerate.

        else {

            if (drivePWM < (255 - RAMP_STEP)) {
                drivePWM += RAMP_STEP;
            }
            else {
                drivePWM = 255;
            }
        }
    }


    applyDriveOutputs();
}


// =====================================================
// 5. JOYSTICK / SERVO CONTROL
// =====================================================

Servo steeringServo;

// Joystick settings

const int JOYSTICK_CENTER_ADC = 512;
const int JOYSTICK_DEADBAND = 8;

// Servo settings

const int SERVO_MIN_US = 1000;
const int SERVO_MAX_US = 2000;

// Mechanical neutral calibration
const int SERVO_CENTER_ANGLE = 100;

// Separate swing limits for each side.
// The center stays fixed; only the left/right maximums differ.
const int SERVO_LEFT_SWING  = 80;  // degrees left of center (reference side)
const int SERVO_RIGHT_SWING = 60;  // degrees right of center
                                   // (lower this until the right max matches the left max)

const unsigned long SERVO_UPDATE_MS = 20;

unsigned long lastServoUpdate = 0;

int lastServoAngle = SERVO_CENTER_ANGLE;

int filteredJoystickADC = JOYSTICK_CENTER_ADC;

int joystickDirection = 0;
// -1 = left, 0 = center, 1 = right


void updateSteering() {

    if (millis() - lastServoUpdate < SERVO_UPDATE_MS) {
        return;
    }

    lastServoUpdate = millis();


    // Read and lightly smooth the joystick.

    int rawADC = analogRead(JOYSTICK_ADC_PIN);

    filteredJoystickADC =
        (filteredJoystickADC * 3 + rawADC) / 4;

    int joystick = constrain(filteredJoystickADC, 0, 1023);


    // Determine joystick direction.

    int newDirection = 0;

    if (joystick < JOYSTICK_CENTER_ADC - JOYSTICK_DEADBAND) {
        newDirection = -1;
    }
    else if (joystick > JOYSTICK_CENTER_ADC + JOYSTICK_DEADBAND) {
        newDirection = 1;
    }
    else {
        joystick = JOYSTICK_CENTER_ADC;
    }


    // Print only when joystick changes direction.

    if (newDirection != joystickDirection) {

        if (newDirection == -1) {
            Serial.println("JOYSTICK LEFT");
        }
        else if (newDirection == 1) {
            Serial.println("JOYSTICK RIGHT");
        }
        else {
            Serial.println("JOYSTICK CENTER");
        }

        joystickDirection = newDirection;
    }


    // Convert joystick position to servo angle.
    // Each side is mapped separately so the center stays fixed
    // while the left and right limits can differ.

    if (joystick < JOYSTICK_CENTER_ADC) {
        lastServoAngle = map(
            joystick,
            0,
            JOYSTICK_CENTER_ADC,
            SERVO_CENTER_ANGLE - SERVO_LEFT_SWING,
            SERVO_CENTER_ANGLE
        );
    }
    else {
        lastServoAngle = map(
            joystick,
            JOYSTICK_CENTER_ADC,
            1023,
            SERVO_CENTER_ANGLE,
            SERVO_CENTER_ANGLE + SERVO_RIGHT_SWING
        );
    }

    lastServoAngle = constrain(lastServoAngle, 0, 180);
    steeringServo.write(lastServoAngle);
}


// =====================================================
// 6. SLEEP / WAKE CONTROL
// =====================================================

void wakeISR() {

    // Disable INT0 to prevent repeated interrupts.

    EIMSK &= ~_BV(INT0);
}


void enterRestMode() {

    // Stop motors immediately.

    stopDriveImmediately();


    // Turn horn off.

    digitalWrite(HORN_OUTPUT_PIN, LOW);


    // Detach servo.

    if (steeringServo.attached()) {
        steeringServo.detach();
    }


    // Wait for sleep button release.

    while (digitalRead(SLEEP_BUTTON_PIN) == LOW) {
        delay(5);
    }

    delay(DEBOUNCE_MS);


    // Disable ADC during sleep.

    power_adc_disable();


    // Configure power-down mode.

    set_sleep_mode(SLEEP_MODE_PWR_DOWN);


    // Configure INT0 for LOW-level wake.

    attachInterrupt(
        digitalPinToInterrupt(SLEEP_BUTTON_PIN),
        wakeISR,
        LOW
    );


    // Enter sleep.

    noInterrupts();

    sleep_enable();

    if (digitalRead(SLEEP_BUTTON_PIN) == HIGH) {

        interrupts();

        sleep_cpu();
    }
    else {
        interrupts();
    }


    // Execution resumes after wake.

    sleep_disable();


    detachInterrupt(
        digitalPinToInterrupt(SLEEP_BUTTON_PIN)
    );


    // Restore ADC.

    power_adc_enable();

    delay(2);


    // Wait for wake button release.

    while (digitalRead(SLEEP_BUTTON_PIN) == LOW) {
        delay(5);
    }

    delay(DEBOUNCE_MS);


    // Restore servo at its calibrated position.

    steeringServo.attach(
        SERVO_SIGNAL_PIN,
        SERVO_MIN_US,
        SERVO_MAX_US
    );

    steeringServo.write(lastServoAngle);


    // Reset timing references.

    lastServoUpdate = millis();
    lastRampUpdate = millis();
}


// =====================================================
// 7. SETUP
// =====================================================

void setup() {

    Serial.begin(9600);


    // Initialize drive outputs.

    pinMode(FORWARD_PWM_PIN, OUTPUT);
    pinMode(REVERSE_PWM_PIN, OUTPUT);

    stopDriveImmediately();


    // Initialize horn pins.

    initializeHornPins();


    // Initialize remaining buttons.

    sleepButton.begin();

    reverseButton1.begin();
    reverseButton2.begin();

    forwardButton1.begin();
    forwardButton2.begin();


    // Initialize joystick ADC.

    power_adc_enable();

    analogReference(EXTERNAL);

    analogRead(JOYSTICK_ADC_PIN);


    // Initialize servo.

    steeringServo.attach(
        SERVO_SIGNAL_PIN,
        SERVO_MIN_US,
        SERVO_MAX_US
    );

    steeringServo.write(SERVO_CENTER_ANGLE);


    // Initialize timing.

    lastRampUpdate = millis();
    lastServoUpdate = millis();
}


// =====================================================
// 8. MAIN LOOP
// =====================================================

void loop() {

    // Update button states.

    sleepButton.update();

    reverseButton1.update();
    reverseButton2.update();

    forwardButton1.update();
    forwardButton2.update();


    // Check sleep button event.

    if (sleepButton.wasJustPressed()) {

        enterRestMode();

        return;
    }


    // Update horn.

    updateHorn();


    // Update driving.

    updateDrive();


    // Update steering.

    updateSteering();
}