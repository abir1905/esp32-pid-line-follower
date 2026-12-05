/**
 * @file line_follower_pid.ino
 * @brief Closed-loop PID Line-Following Robot Firmware for ESP32 DevKit V1
 *
 * Competition Context:
 *   3rd Place — Robotrail at Trajectory 2025
 *   Department of Mechanical Engineering, Jadavpur University (April 2025)
 *
 * Hardware Stack:
 *   - MCU:          ESP32 DevKit V1 (3.3V logic, onboard LED on GPIO 2)
 *   - Sensor Array: Pololu QTR-8RC (8-channel digital IR reflectance, powered at 3.3V)
 *   - Motor Driver: L298N Dual H-Bridge (powered by 3S LiPo 11.1V-12.6V; 5V-EN jumper installed)
 *   - Actuators:    2x N20 Micro Metal Gear DC Motors (300-600 RPM)
 *
 * Dependencies:
 *   - Pololu QTRSensors library (install via Arduino Library Manager or PlatformIO)
 *   - Arduino-ESP32 board core (provides LEDC-backed analogWrite on 0-255 scale)
 */

#include <QTRSensors.h>

// ============================================================================
// Hardware Pin Definitions (ESP32 DevKit V1)
// ============================================================================

// L298N Dual H-Bridge Motor Driver Pins
constexpr uint8_t ENA_PIN = 14; // Left motor PWM speed control
constexpr uint8_t IN1_PIN = 27; // Left motor direction A
constexpr uint8_t IN2_PIN = 26; // Left motor direction B

constexpr uint8_t ENB_PIN = 25; // Right motor PWM speed control
constexpr uint8_t IN3_PIN = 33; // Right motor direction A
constexpr uint8_t IN4_PIN = 32; // Right motor direction B

// Pololu QTR-8RC 8-Channel Digital IR Array (Leftmost D1 -> Rightmost D8)
constexpr uint8_t SENSOR_COUNT = 8;
const uint8_t QTR_PINS[SENSOR_COUNT] = {13, 12, 15, 4, 5, 18, 19, 21};

// Onboard ESP32 Status LED
constexpr uint8_t STATUS_LED_PIN = 2;

// ============================================================================
// PID Controller & Speed Parameters (Tuned for 6m Track w/ 90-deg Turns)
// ============================================================================

constexpr float KP = 0.08f;   // Proportional gain: reacts to immediate line offset
constexpr float KI = 0.0001f; // Integral gain: corrects steady-state drift
constexpr float KD = 0.55f;   // Derivative gain: dampens oscillation & overshoot

constexpr int TARGET_POSITION = 3500; // Centerline across 8 sensors (0 to 7000)
constexpr int BASE_SPEED      = 170;  // Nominal forward cruising PWM (0 - 255)
constexpr int MAX_SPEED       = 255;  // Maximum 8-bit PWM saturation limit

// Anti-windup limit for the integral accumulator to prevent corner overshoot
constexpr long INTEGRAL_MAX = 10000;

// Startup calibration duration: 250 samples * 20 ms = 5.0 seconds
constexpr uint16_t CALIBRATION_ITERATIONS = 250;
constexpr uint16_t CALIBRATION_DELAY_MS   = 20;

// ============================================================================
// Global State
// ============================================================================

QTRSensors qtr;
uint16_t sensorValues[SENSOR_COUNT];

int  lastError = 0;
long integral  = 0;

// ============================================================================
// Helper Functions
// ============================================================================

/**
 * @brief Drives a single L298N motor channel with signed PWM speed.
 *
 * Positive speeds drive forward; negative speeds reverse H-bridge polarity
 * to apply active reverse braking/pivoting on sharp 90-degree turns.
 *
 * @param pwmPin  L298N Enable pin (ENA or ENB)
 * @param inAPin  L298N Direction input A (IN1 or IN3)
 * @param inBPin  L298N Direction input B (IN2 or IN4)
 * @param speed   Signed PWM duty cycle in range [-MAX_SPEED, MAX_SPEED]
 */
void setMotorChannel(uint8_t pwmPin, uint8_t inAPin, uint8_t inBPin, int speed) {
  int clampedSpeed = constrain(speed, -MAX_SPEED, MAX_SPEED);

  if (clampedSpeed >= 0) {
    digitalWrite(inAPin, HIGH);
    digitalWrite(inBPin, LOW);
    analogWrite(pwmPin, clampedSpeed);
  } else {
    digitalWrite(inAPin, LOW);
    digitalWrite(inBPin, HIGH);
    analogWrite(pwmPin, -clampedSpeed);
  }
}

/**
 * @brief Applies differential speeds to left and right N20 drive motors.
 *
 * @param leftSpeed   Left motor signed PWM (-255 to +255)
 * @param rightSpeed  Right motor signed PWM (-255 to +255)
 */
void driveMotors(int leftSpeed, int rightSpeed) {
  setMotorChannel(ENA_PIN, IN1_PIN, IN2_PIN, leftSpeed);
  setMotorChannel(ENB_PIN, IN3_PIN, IN4_PIN, rightSpeed);
}

/**
 * @brief Coast-stops both motors and disables PWM outputs.
 */
void stopMotors() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
  analogWrite(ENA_PIN, 0);
  analogWrite(ENB_PIN, 0);
}

/**
 * @brief Runs a 5-second automated sensor calibration sweep.
 *
 * Keep the onboard blue LED (GPIO 2) lit while manually sweeping the QTR-8RC
 * sensor bar side-to-side across both the black track line and white surface.
 */
void calibrateSensors() {
  Serial.println("[CAL] Starting 5-second QTR-8RC calibration. Sweep over line...");
  digitalWrite(STATUS_LED_PIN, HIGH);

  for (uint16_t i = 0; i < CALIBRATION_ITERATIONS; i++) {
    qtr.calibrate();
    delay(CALIBRATION_DELAY_MS);
  }

  digitalWrite(STATUS_LED_PIN, LOW);
  Serial.println("[CAL] Calibration complete.");
}

// ============================================================================
// Arduino Entry Points
// ============================================================================

void setup() {
  Serial.begin(115200);

  // Configure QTR-8RC digital RC sensor array
  qtr.setTypeRC();
  qtr.setSensorPins(QTR_PINS, SENSOR_COUNT);

  // Configure L298N motor driver pins
  pinMode(ENA_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(STATUS_LED_PIN, OUTPUT);
  stopMotors();

  // Calibrate min/max IR reflectance thresholds before starting the run
  calibrateSensors();
}

void loop() {
  // Weighted line position: 0 = far left (D1), 3500 = center, 7000 = far right (D8)
  uint16_t position = qtr.readLineBlack(sensorValues);
  int error = static_cast<int>(position) - TARGET_POSITION;

  // Integral update with anti-windup clamping
  integral = constrain(integral + error, -INTEGRAL_MAX, INTEGRAL_MAX);

  // Derivative term dampens rapid error transitions on 90-degree corners
  int derivative = error - lastError;
  lastError = error;

  // Compute closed-loop PID steering correction
  float pidOutput = (KP * error) + (KI * integral) + (KD * derivative);
  int correction = static_cast<int>(pidOutput);

  // Differential drive mixing: positive error (line to the right) turns right
  int leftSpeed  = constrain(BASE_SPEED + correction, -MAX_SPEED, MAX_SPEED);
  int rightSpeed = constrain(BASE_SPEED - correction, -MAX_SPEED, MAX_SPEED);

  driveMotors(leftSpeed, rightSpeed);
}
