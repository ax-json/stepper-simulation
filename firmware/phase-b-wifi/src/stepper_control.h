#pragma once
#include <AccelStepper.h>

// A4988 wired for 1/16 microstepping (MS1..MS3 high) -> 3200 steps/rev, 0.1125 deg/step.
class StepperControl {
 public:
  void begin();
  void service();  // call every loop() iteration
  void moveToAngleDeg(float degrees);
  float currentAngleDeg();
  float targetAngleDeg();
  bool isMoving();

 private:
  static constexpr int kPinStep = 26;
  static constexpr int kPinDir = 25;
  static constexpr float kStepsPerRev = 3200.0f;
  static constexpr float kStepsPerDeg = kStepsPerRev / 360.0f;
  static constexpr float kMaxSpeedStepsPerS = 4000.0f;
  static constexpr float kAccelStepsPerS2 = 8000.0f;

  AccelStepper stepper_{AccelStepper::DRIVER, kPinStep, kPinDir};
};
