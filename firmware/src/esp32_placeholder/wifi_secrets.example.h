// Wi-Fi settings for the esp32_placeholder_wifi build: an EXAMPLE.
//
// Copy this file to wifi_secrets.h in the same folder and put your network's
// name and password in the copy (from firmware/src/esp32_placeholder/):
//
//   cp wifi_secrets.example.h wifi_secrets.h
//
// wifi_secrets.h is git-ignored (firmware/.gitignore), so the password never
// goes into the repository. Without it, the build uses this file, and the
// board says "# wifi: no credentials" on its serial monitor instead of
// connecting. Use a network you trust: there is no password on the device
// itself in protocol v0 (ADR-0010, docs/SAFETY.md).
#pragma once

#define ROBOSIM_WIFI_SSID "your-ssid"
#define ROBOSIM_WIFI_PASSWORD "your-password"
