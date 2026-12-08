// 03_WiFi: the 02_StepDir robot, but the app connects over Wi-Fi (TCP port
// 5757) instead of USB. docs/ARDUINO_API.md explains it all.
//
// 1. Copy wifi_secrets.example.h to wifi_secrets.h (a new tab in the Arduino
//    IDE) and put your network's name and password in it. wifi_secrets.h is
//    git-ignored: never commit a password.
// 2. Upload, then open the Serial Monitor at 115200 baud. The board says
//    "# wifi: connected; connect the app to 192.168.1.42:5757".
// 3. In the app, connect to that address.
//
// Anyone on the network can connect (protocol v0 has no password): use a
// network you trust. One computer at a time.

#include <RoboSim.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#include "wifi_secrets.example.h"  // placeholders: the board says "no network name"
#endif

void setup() {
  robot.addJoint("base", StepDir(26, 27, 25));
  robot.beginWiFi(WIFI_SSID, WIFI_PASSWORD);  // TCP port 5757
}

void loop() { robot.update(); }
