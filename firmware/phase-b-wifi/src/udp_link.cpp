#include "udp_link.h"

#include <Arduino.h>

bool UdpLink::begin(const char *ssid, const char *password, const char *host,
                    uint16_t hostPort) {
  hostPort_ = hostPort;
  WiFi.mode(WIFI_STA);
  // Channel 6 is where Wokwi-GUEST lives; naming it speeds up association in the sim.
  WiFi.begin(ssid, password, 6);
  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startMs > kWifiTimeoutMs) {
      Serial.println("!! WiFi connect timed out");
      return false;
    }
    delay(250);
  }
  Serial.printf("WiFi up, ip=%s\n", WiFi.localIP().toString().c_str());

  for (int attempt = 1; attempt <= kDnsRetries; ++attempt) {
    if (WiFi.hostByName(host, hostIp_) == 1) {
      break;
    }
    Serial.printf("!! DNS lookup of %s failed (attempt %d/%d)\n", host, attempt, kDnsRetries);
    if (attempt == kDnsRetries) {
      return false;
    }
    delay(1000);
  }
  Serial.printf("ROS host %s -> %s\n", host, hostIp_.toString().c_str());
  return udp_.begin(kLocalPort) == 1;
}

void UdpLink::sendState(float positionDeg, float targetDeg, bool isMoving) {
  udp_.beginPacket(hostIp_, hostPort_);
  udp_.printf("S %.4f %.4f %d", positionDeg, targetDeg, isMoving ? 1 : 0);
  udp_.endPacket();
}

bool UdpLink::pollCommand(float &targetDeg) {
  bool received = false;
  while (udp_.parsePacket() > 0) {
    char buffer[64];
    const int len = udp_.read(buffer, sizeof(buffer) - 1);
    if (len <= 0) {
      continue;
    }
    buffer[len] = '\0';
    float value = 0.0f;
    if (sscanf(buffer, "C %f", &value) == 1) {
      targetDeg = value;
      received = true;
    }
  }
  return received;
}
