/*
 * colt_frimware – Copyright (c) 2025 Steven Sharp
 *
 * Licensed under the Non-Commercial AGPLv3.
 * You may use, modify, and share this code freely for non-commercial purposes.
 *
 * Commercial use requires a separate paid license.
 * Contact: stevensharp6@gmail.com
 */





#include <Servo.h>
#include <AccelStepper.h>

// ---------------- CONFIG ----------------
#define NUM_LEGS 4

// Servo pins (knees)
const int servoPins[NUM_LEGS] = {2, 3, 4, 5};

// Stepper pins (actuators) - DIR, STEP pairs
const int stepPins[NUM_LEGS]  = {6, 8, 10, 12};
const int dirPins[NUM_LEGS]   = {7, 9, 11, 13};

// Geometry (in inches)
const float L1 = 8.0;   // thigh length
const float L2 = 8.0;   // shank length
const float NEUTRAL_ACTUATOR = 15.0; // neutral actuator length

// Servo angle calibration
const int SERVO_MIN = 500;   // us pulse
const int SERVO_MAX = 2500;  // us pulse
const float SERVO_RANGE_DEG = 180.0;

// ---------------- OBJECTS ----------------
Servo knees[NUM_LEGS];
AccelStepper actuators[NUM_LEGS] = {
  AccelStepper(AccelStepper::DRIVER, stepPins[0], dirPins[0]),
  AccelStepper(AccelStepper::DRIVER, stepPins[1], dirPins[1]),
  AccelStepper(AccelStepper::DRIVER, stepPins[2], dirPins[2]),
  AccelStepper(AccelStepper::DRIVER, stepPins[3], dirPins[3])
};

// Current actuator target lengths (inches)
float actuatorTargets[NUM_LEGS];

// ---------------- INVERSE KINEMATICS ----------------
// IK for 2-link planar leg
void ik_2link(float x, float y, float &theta1, float &theta2) {
  float D = (x*x + y*y - L1*L1 - L2*L2) / (2*L1*L2);
  if (D > 1.0) D = 1.0;
  if (D < -1.0) D = -1.0;

  theta2 = -acos(D); // backward (horse style) knee
  float k1 = L1 + L2 * cos(theta2);
  float k2 = L2 * sin(theta2);
  theta1 = atan2(y, x) - atan2(k2, k1);
}

// Convert theta1/theta2 to servo angle + actuator length
void jointToCommands(float theta1, float theta2, int &servoAngle, float &actuatorLength) {
  // Map theta2 (radians) to servo angle (deg)
  float kneeDeg = theta2 * 180.0 / M_PI;
  servoAngle = constrain((int)(90 + kneeDeg), 0, 180); // offset to center

  // Very simplified actuator mapping: scale with shoulder angle
  // In real robot you must measure geometry (see earlier derivation)
  actuatorLength = NEUTRAL_ACTUATOR + (theta1 * 5.0); // crude approx
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  // Attach knee servos
  for (int i = 0; i < NUM_LEGS; i++) {
    knees[i].attach(servoPins[i], SERVO_MIN, SERVO_MAX);
  }

  // Init actuators
  for (int i = 0; i < NUM_LEGS; i++) {
    actuators[i].setMaxSpeed(1000);
    actuators[i].setAcceleration(500);
  }

  Serial.println("Robot IK test ready. Send CSV lines: x1,y1,x2,y2,x3,y3,x4,y4");
}

// ---------------- LOOP ----------------
void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    float x[NUM_LEGS], y[NUM_LEGS];

    // Parse CSV (simple, blocking)
    int lastIndex = 0;
    for (int i = 0; i < NUM_LEGS; i++) {
      int comma = line.indexOf(',', lastIndex);
      if (comma == -1) break;
      x[i] = line.substring(lastIndex, comma).toFloat();
      lastIndex = comma + 1;

      comma = line.indexOf(',', lastIndex);
      if (comma == -1) comma = line.length();
      y[i] = line.substring(lastIndex, comma).toFloat();
      lastIndex = comma + 1;
    }

    // Process each leg
    for (int i = 0; i < NUM_LEGS; i++) {
      float theta1, theta2;
      ik_2link(x[i], y[i], theta1, theta2);

      int servoAngle;
      float actuatorLength;
      jointToCommands(theta1, theta2, servoAngle, actuatorLength);

      // Command servo
      knees[i].write(servoAngle);

      // Convert actuator length (inches) to steps
      // Assume 200 steps/rev, 16x microstepping, 2mm pitch belt pulley
      float stepsPerInch = (200.0 * 16.0) / (0.07874); // ~40640 steps/inch
      long targetSteps = actuatorLength * stepsPerInch;

      actuators[i].moveTo(targetSteps);
    }
  }

  // Run steppers
  for (int i = 0; i < NUM_LEGS; i++_
