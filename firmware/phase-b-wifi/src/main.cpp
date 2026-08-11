// Phase B: same stepper as phase A, but ros2_control on the host picks the angle.
// Peer: the stepper_hardware/StepperSystem plugin, UDP server on <host>:8899.
#include <Arduino.h>

#include "stepper_control.h"
#include "udp_link.h"

namespace {
// Wokwi: host.wokwi.internal resolves to the machine running the simulator.
// Real ESP32: put your WiFi credentials here and the Mac's LAN IP as kRosHost.
constexpr const char *kWifiSsid = "Wokwi-GUEST";
constexpr const char *kWifiPassword = "";
constexpr const char *kRosHost = "host.wokwi.internal";
constexpr uint16_t kRosPort = 8899;
constexpr uint32_t kStatePeriodMs = 50;
constexpr float kCommandEpsilonDeg = 0.01f;
}  // namespace

StepperControl stepper;
UdpLink link;
bool isLinkUp = false;
uint32_t lastStateSentMs = 0;
String consoleLine;

// Serial console still accepts angles — handy as a debug override.
void handleConsoleLine(String line) {
  line.trim();
  if (line.isEmpty()) {
    return;
  }
  char *parseEnd = nullptr;
  const float degrees = strtof(line.c_str(), &parseEnd);
  if (parseEnd == line.c_str() || *parseEnd != '\0') {
    Serial.printf("!! not an angle: '%s'\n", line.c_str());
    return;
  }
  stepper.moveToAngleDeg(degrees);
}

void pollConsole() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleConsoleLine(consoleLine);
      consoleLine = "";
    } else {
      consoleLine += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  stepper.begin();
  isLinkUp = link.begin(kWifiSsid, kWifiPassword, kRosHost, kRosPort);
  if (isLinkUp) {
    Serial.println("link up — streaming state, waiting for ros2_control commands");
  } else {
    Serial.println("!! link down — serial console still works as a fallback");
  }
}

void loop() {
  stepper.service();
  pollConsole();
  if (!isLinkUp) {
    return;
  }

  float commandDeg = 0.0f;
  if (link.pollCommand(commandDeg) &&
      fabsf(commandDeg - stepper.targetAngleDeg()) > kCommandEpsilonDeg) {
    stepper.moveToAngleDeg(commandDeg);
  }

  const uint32_t nowMs = millis();
  if (nowMs - lastStateSentMs >= kStatePeriodMs) {
    lastStateSentMs = nowMs;
    link.sendState(stepper.currentAngleDeg(), stepper.targetAngleDeg(), stepper.isMoving());
  }
}
