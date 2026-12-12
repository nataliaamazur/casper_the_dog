#include <Arduino.h>
#include "state_machine.h"

/* The old one-motor test and the kinematics test are in Git history (commit 1e116f1).
 * The kinematics check is still available from the serial console: "k <x> <y>". */
/*
void setup() {
    Serial.begin(115200);
    delay(1000);
    sm_init();
}

void loop() {
    sm_update();     //note: avoid the use of delay() anywhere below this: the steppers need constant run() calls 
}

*/

#include <Arduino.h>
#include <WiFi.h>
#include "config.h"
#include "soil_sensor.h"

namespace {
constexpr const char* AP_SSID = "ESP32S3-Soil";
constexpr const char* AP_PASS = "soil12345";  // At least 8 characters

WiFiServer server(COMMS_PORT);
WiFiClient active_client;
}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1000);

  soil_sensor_init();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  IPAddress ap_ip = WiFi.softAPIP();
  Serial.print("AP SSID: ");
  Serial.println(AP_SSID);
  Serial.print("AP IP: ");
  Serial.println(ap_ip);

  server.begin();
  Serial.printf("TCP server listening on port %d\n", COMMS_PORT);
}

void loop() {
  if (!active_client || !active_client.connected()) {
    WiFiClient new_client = server.accept();
    if (new_client) {
      active_client = new_client;
      active_client.println("Connected to ESP32-S3 AP. Type a command and press Enter.");
    }
  }

  if (active_client && active_client.connected() && active_client.available() > 0) {
    String cmd = active_client.readStringUntil('\n');
    cmd.trim();

    if (cmd.length() > 0) {
      send_moisture_reading(active_client);
    }
  }
}