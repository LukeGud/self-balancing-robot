#include <Arduino.h>
#include "config.h"
#include "test_motor.h"

// Pins und stepsPerRev kommen aus config.h
const int stepDelayUs = 600;

void setupMotorTest() {
  pinMode(enPin, OUTPUT);
  pinMode(stepR, OUTPUT);
  pinMode(dirR, OUTPUT);
  pinMode(stepL, OUTPUT);
  pinMode(dirL, OUTPUT);
  digitalWrite(enPin, LOW);
}

void spin(int stepPin, int dirPin, bool forward, int steps) {
  digitalWrite(dirPin, forward ? HIGH : LOW);
  for (int i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(stepDelayUs);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(stepDelayUs);
  }
}

void loopMotorTest() {
  spin(stepR, dirR, true,  stepsPerRev);
  delay(500);
  spin(stepR, dirR, false, stepsPerRev);
  delay(1000);

  spin(stepL, dirL, true,  stepsPerRev);
  delay(500);
  spin(stepL, dirL, false, stepsPerRev);
  delay(1000);
}