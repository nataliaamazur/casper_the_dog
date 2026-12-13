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
#include <LittleFS.h> //the filing system, that writes to the EEPROM of the ESP32

#include "config.h"
#include "soil_sensor.h"


namespace {
constexpr const char* AP_SSID = "ESP32S3-Soil";
constexpr const char* AP_PASS = "soil12345";  // At least 8 characters

WiFiServer server(COMMS_PORT);
WiFiClient active_client;
String line_buffer;

void send_formatted_dump(WiFiClient &client) {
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

void clear_log(WiFiClient &client) {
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

void process_command(const String &cmd, WiFiClient &client) {
  if (cmd == "send") {
    send_moisture_reading(client);
  } else if (cmd == "dump") {
    send_formatted_dump(client);
  } else if (cmd == "clear" || cmd == "delete") {
    clear_log(client);
  }
}

void handle_tcp_stream(WiFiClient &client) {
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

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
  }
}

void loop() {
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