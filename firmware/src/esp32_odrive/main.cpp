// PLACEHOLDER (P5-T1): the ESP32 → CAN → ODrive app is P5-T11's
// (docs/PLAN-phase-5.md, ADR-0014). Until then this env builds the generic
// ESP32 placeholder app, unchanged, so CI proves the env, its platform and
// (with ROBOSIM_CAN_MCP2515) the pinned MCP2515 library build.
//
//   pio run -e esp32_odrive -d firmware            TWAI back end (the default)
//   pio run -e esp32_odrive_mcp2515 -d firmware    MCP2515 back end
//
// Never flashed by an agent.
#include <can/ICanBus.h>  // the interface P5-T11 implements: compiled here on the ESP32

#if defined(ROBOSIM_CAN_MCP2515)
#include <mcp2515.h>  // autowp-mcp2515, pinned in platformio.ini
#endif

#include "../esp32_placeholder/main.cpp"
