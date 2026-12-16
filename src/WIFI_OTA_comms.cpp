#include "WIFI_OTA_comms.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <WiFi.h>

#include "config.h"
#include "probe_servo.h"
#include "soil_sampling.h"
#include "soil_sensor.h"

namespace {
constexpr const char* AP_SSID = "ESP32S3-Soil";
constexpr const char* AP_PASS = "soil12345";     // At least 8 characters
constexpr const char* OTA_HOSTNAME = "esp32s3-soil";
constexpr const char* OTA_PASSWORD = "ota12345";  // Change as needed

WiFiServer server(COMMS_PORT);
WiFiClient active_client;
String line_buffer;

void setup_ota() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    String type = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
    Serial.println("[OTA] Start updating " + type);
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("\n[OTA] Update complete. Rebooting...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("[OTA] Progress: %u%%\r", (progress * 100U) / total);
  });

  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[OTA] Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed");
  });

  ArduinoOTA.begin();
  Serial.printf("[OTA] Ready as %s (192.168.4.1)\n", OTA_HOSTNAME);
}

void send_formatted_dump(WiFiClient& client) {
  File f = LittleFS.open("/log.csv", FILE_READ);
  if (!f) {
    client.print("No log file found.\r\n");
    return;
  }

  client.print("# | Raw ADC | Moisture (%)\r\n");
  client.print("--+---------+-------------\r\n");

  int entry_num = 1;
  String row = "";
  while (f.available()) {
    char ch = static_cast<char>(f.read());
    if (ch == '\n') {
      row.trim();
      if (row.length() > 0) {
        int c1 = row.indexOf(',');
        int c2 = row.indexOf(',', c1 + 1);
        if (c1 > 0 && c2 > c1) {
          String raw = row.substring(c1 + 1, c2);
          String pct = row.substring(c2 + 1);
          String idx = String(entry_num++);
          client.printf("%-2s | %-7s | %s%%\r\n", idx.c_str(), raw.c_str(), pct.c_str());
        } else {
          client.print(row);
          client.print("\r\n");
        }
      }
      row = "";
    } else if (ch != '\r') {
      row += ch;
    }
  }
  f.close();
}

void clear_log(WiFiClient& client) {
  if (!LittleFS.exists("/log.csv")) {
    client.print("No past measurements to delete.\r\n");
    return;
  }

  if (LittleFS.remove("/log.csv")) {
    client.print("Past measurements deleted.\r\n");
  } else {
    client.print("Failed to delete measurements.\r\n");
  }
}

void process_command(const String& cmd, WiFiClient& client) {
  if (cmd == "send") {
    send_moisture_reading(client);
  } else if (cmd == "dump") {
    send_formatted_dump(client);
  } else if (cmd == "clear" || cmd == "delete") {
    clear_log(client);
  } else if (cmd == "lower") {
    // New branch: starts lowering the probe
    probe_servo_lower();
    client.print("Lowering probe...\r\n");
  } else if (cmd == "raise") {
    // New branch: starts raising the probe
    probe_servo_raise();
    client.print("Raising probe...\r\n");
  } else if (cmd == "sample") {
    // New branch: starts the full sampling sequence
    soil_sampling_start();
    client.print("Starting full sampling sequence...\r\n");
  }
}

void handle_tcp_stream(WiFiClient& client) {
  while (client.available() > 0) {
    char c = static_cast<char>(client.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      line_buffer.trim();
      if (line_buffer.length() > 0) {
        process_command(line_buffer, client);
      }
      line_buffer = "";
    } else {
      line_buffer += c;
    }
  }
}
}  // namespace

void comms_init() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress ap_ip = WiFi.softAPIP();
  Serial.print("AP SSID: ");
  Serial.println(AP_SSID);
  Serial.print("AP IP: ");
  Serial.println(ap_ip);

  setup_ota();

  server.begin();
  Serial.printf("TCP server listening on port %d\n", COMMS_PORT);

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
  }
}

void comms_update() {
  ArduinoOTA.handle();

  if (!active_client || !active_client.connected()) {
    WiFiClient new_client = server.accept();
    if (new_client) {
      active_client = new_client;
      line_buffer = "";
      active_client.print("Connected to ESP32-S3 AP. Type a command and press Enter.\r\n");
    }
  }

  if (active_client && active_client.connected()) {
    handle_tcp_stream(active_client);
  }
}