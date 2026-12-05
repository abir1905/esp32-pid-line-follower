#include <QTRSensors.h>

// Initialize QTR-8RC Sensor Array
QTRSensors qtr;
const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount];

// L298N Motor Driver Pins (ESP32 GPIOs)
#define ENA 14
#define IN1 27
#define IN2 26
#define ENB 25
#define IN3 33
#define IN4 32

// PID Constants (Tuned for N20 motors)
float Kp = 0.08;   // Proportional: reacts to current line offset
float Ki = 0.0001; // Integral: corrects steady-state drift
float Kd = 0.55;   // Derivative: dampens oscillation on sharp turns

int lastError = 0;
int integral = 0;

// Speed Settings (0 - 255 PWM)
const int baseSpeed = 170;
const int maxSpeed  = 255;

void setup() {
  Serial.begin(115200);

  // Configure QTR-8RC digital pins (Leftmost to Rightmost)
  qtr.setTypeRC();
  qtr.setSensorPins((const uint8_t[]){13, 12, 15, 4, 5, 18, 19, 21}, SensorCount);

  // Configure Motor Driver Pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  // Calibration Phase (5 seconds): Sweep robot side-to-side over the black line
  pinMode(2, OUTPUT); // Onboard ESP32 blue LED
  digitalWrite(2, HIGH);
  for (uint16_t i = 0; i < 250; i++) {
    qtr.calibrate();
    delay(20);
  }
  digitalWrite(2, LOW); // Calibration complete
}

void loop() {
  // Read line position (0 = far left, 3500 = dead center, 7000 = far right)
  uint16_t position = qtr.readLineBlack(sensorValues);
  int error = position - 3500;

  // Compute PID correction
  integral += error;
  int derivative = error - lastError;
  int correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  // Apply differential speed to left and right N20 motors
  int leftSpeed  = constrain(baseSpeed + correction, -maxSpeed, maxSpeed);
  int rightSpeed = constrain(baseSpeed - correction, -maxSpeed, maxSpeed);

  driveMotors(leftSpeed, rightSpeed);
}

void driveMotors(int leftSpeed, int rightSpeed) {
  // Left Motor Control
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, leftSpeed);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -leftSpeed);
  }

  // Right Motor Control
  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rightSpeed);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -rightSpeed);
  }
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
}