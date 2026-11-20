/*
 * 5R Planar Robot - Dual Stepper Controller (Arduino Nano + 2x TB6600)
 * 
 * Receives target angles or step counts over Serial from ROS 2:
 * Format: "A:<stepA>,B:<stepB>\n"
 */

#include <AccelStepper.h>

// --- Pin Definitions for TB6600 Drivers ---
// Motor A (Left Actuator)
#define STEP_PIN_A 2
#define DIR_PIN_A  3
#define EN_PIN_A   4

// Motor B (Right Actuator)
#define STEP_PIN_B 5
#define DIR_PIN_B  6
#define EN_PIN_B   7

// Configure AccelStepper instances (Driver mode = 1)
AccelStepper stepperA(AccelStepper::DRIVER, STEP_PIN_A, DIR_PIN_A);
AccelStepper stepperB(AccelStepper::DRIVER, STEP_PIN_B, DIR_PIN_B);

void setup() {
  Serial.begin(115200);

  // Optional: Enable pins (TB6600 EN is active LOW on most boards)
  pinMode(EN_PIN_A, OUTPUT);
  pinMode(EN_PIN_B, OUTPUT);
  digitalWrite(EN_PIN_A, LOW);
  digitalWrite(EN_PIN_B, LOW);

  // Set maximum speeds and acceleration
  stepperA.setMaxSpeed(4000.0);       // steps/sec
  stepperA.setAcceleration(2000.0);   // steps/sec^2
  stepperB.setMaxSpeed(4000.0);
  stepperB.setAcceleration(2000.0);

  // Zero position at startup (assuming robot starts at calibrated home)
  stepperA.setCurrentPosition(0);
  stepperB.setCurrentPosition(0);

  Serial.println("5R Planar Stepper Controller Ready.");
}

void loop() {
  // Check for incoming serial commands: "A:<val>,B:<val>\n"
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    int idxA = input.indexOf("A:");
    int idxB = input.indexOf("B:");

    if (idxA != -1 && idxB != -1) {
      int comma = input.indexOf(',');
      long targetA = input.substring(idxA + 2, comma).toInt();
      long targetB = input.substring(idxB + 2).toInt();

      stepperA.moveTo(-targetA);
      stepperB.moveTo(targetB);

      Serial.print("ACK: ");
      Serial.print(targetA);
      Serial.print(", ");
      Serial.println(targetB);
    }
  }

  // Continuously step motors towards targets
  stepperA.run();
  stepperB.run();
}
