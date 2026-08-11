#pragma once
#include <WiFi.h>
#include <WiFiUdp.h>

// ESP32 side of the stepper <-> ros2_control UDP protocol.
// Outgoing: "S <pos_deg> <target_deg> <moving 0|1>"   Incoming: "C <target_deg>"
// The ESP32 always initiates traffic, so the host never needs to reach through NAT.
class UdpLink {
 public:
  bool begin(const char *ssid, const char *password, const char *host, uint16_t hostPort);
  void sendState(float positionDeg, float targetDeg, bool isMoving);
  bool pollCommand(float &targetDeg);  // drains the queue, keeps only the latest command

 private:
  static constexpr uint16_t kLocalPort = 8898;
  static constexpr uint32_t kWifiTimeoutMs = 20000;
  static constexpr int kDnsRetries = 5;

  WiFiUDP udp_;
  IPAddress hostIp_;
  uint16_t hostPort_ = 0;
};
