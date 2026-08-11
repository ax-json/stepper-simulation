#include "stepper_control.h"

#include <Arduino.h>

void StepperControl::begin() {
  stepper_.setMaxSpeed(kMaxSpeedStepsPerS);
  stepper_.setAcceleration(kAccelStepsPerS2);
}

void StepperControl::service() {
  stepper_.run();
}

void StepperControl::moveToAngleDeg(float degrees) {
  const long targetSteps = lroundf(degrees * kStepsPerDeg);
  Serial.printf("-> moving to %.2f deg (%ld steps, from %.2f deg)\n",
                degrees, targetSteps, currentAngleDeg());
  stepper_.moveTo(targetSteps);
}

float StepperControl::currentAngleDeg() {
  return static_cast<float>(stepper_.currentPosition()) / kStepsPerDeg;
}

float StepperControl::targetAngleDeg() {
  return static_cast<float>(stepper_.targetPosition()) / kStepsPerDeg;
}

bool StepperControl::isMoving() {
  return stepper_.distanceToGo() != 0;
}
