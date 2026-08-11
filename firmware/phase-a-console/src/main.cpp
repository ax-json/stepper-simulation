// Phase A: type an angle (degrees) into the serial console, the stepper moves there.
// A4988 wired for 1/16 microstepping (MS1..MS3 high) -> 3200 steps/rev, 0.1125 deg/step.
#include <Arduino.h>
#include <AccelStepper.h>

namespace {
constexpr int PIN_STEP = 26;
constexpr int PIN_DIR = 25;
constexpr float STEPS_PER_REV = 3200.0f;
constexpr float STEPS_PER_DEG = STEPS_PER_REV / 360.0f;
constexpr float MAX_SPEED_STEPS_PER_S = 4000.0f;
constexpr float ACCEL_STEPS_PER_S2 = 8000.0f;
}  // namespace

AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);
String inputLine;
bool wasMoving = false;

float currentAngleDeg() {
  return static_cast<float>(stepper.currentPosition()) / STEPS_PER_DEG;
}

void moveToAngleDeg(float degrees) {
  const long targetSteps = lroundf(degrees * STEPS_PER_DEG);
  Serial.printf("-> moving to %.2f deg (%ld steps, from %.2f deg)\n",
                degrees, targetSteps, currentAngleDeg());
  stepper.moveTo(targetSteps);
}

void handleConsoleLine(String line) {
  line.trim();
  if (line.isEmpty()) {
    return;
  }
  char *parseEnd = nullptr;
  const float degrees = strtof(line.c_str(), &parseEnd);
  if (parseEnd == line.c_str() || *parseEnd != '\0') {
    Serial.printf("!! not an angle: '%s' — type a number in degrees, e.g. 90 or 45.5\n",
                  line.c_str());
    return;
  }
  moveToAngleDeg(degrees);
}

void pollConsole() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleConsoleLine(inputLine);
      inputLine = "";
    } else {
      inputLine += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  stepper.setMaxSpeed(MAX_SPEED_STEPS_PER_S);
  stepper.setAcceleration(ACCEL_STEPS_PER_S2);
  Serial.println("\nStepper console ready. Type an angle in degrees and press Enter.");
  Serial.println("Angles are absolute: 90 -> 90deg, 450 -> one extra full turn.");
}

void loop() {
  pollConsole();
  stepper.run();

  const bool isMoving = stepper.distanceToGo() != 0;
  if (wasMoving && !isMoving) {
    Serial.printf("== reached %.2f deg\n", currentAngleDeg());
  }
  wasMoving = isMoving;
}
