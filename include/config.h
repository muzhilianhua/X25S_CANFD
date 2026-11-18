#pragma once
#include <cstdint>

namespace config {
#ifdef VAXOR_DIAGNOSTIC_RX
constexpr bool DIAGNOSTIC_RX = true; // All IDs/64-byte RX, no enable or motion commands.
#else
constexpr bool DIAGNOSTIC_RX = false;
#endif
// ESP32-S3 N32R16 example wiring. Change to match the actual carrier board.
constexpr int SCK = 12;
constexpr int MOSI = 11;
constexpr int MISO = 13;
constexpr int CS = 10;
constexpr int INT = 9;
// Optional diagnostic jumper: module CLKO -> GPIO4 (not SCK). Used only by
// meter/receiver firmware's "clock" command; remove jumper after diagnosis.
constexpr int CLOCK_MEASURE_PIN = 4;
// Optional normally-closed stop switch to GND: LOW = closed/ready,
// HIGH = switch open or wire broken => inhibit/stop. -1 disables this input.
constexpr int STOP_NC_PIN = -1;
constexpr uint8_t NODE = 1;  // Manufacturer range 1..60; NOT a Damiao CAN ID.
constexpr uint32_t OSCILLATOR_MHZ = 20; // User-confirmed MCP2518FD module, 20 MHz crystal.
// Bench limits, in MANUAL PROTOCOL units = rotor side. 2026-11-18 hand test:
// ~45 deg at output -> ~2288 protocol deg (~50.8:1), consistent with UZ50 = 50:1.
// Output-side equivalents below assume 50:1.
constexpr double MAX_TARGET_DELTA_DEG = 900.0;  // ~18 deg at output
constexpr double MAX_TRAVEL_DEG = 3600.0;       // ~72 deg at output; covers speed 240 rpm x 2 s
constexpr double MAX_COMMAND_RPM = 300.0;       // ~6 rpm at output
// Breakaway/stick-slip spikes exceed the command near low speed; 1.5x top command.
constexpr double MAX_FEEDBACK_RPM = 450.0;
constexpr double MAX_FEEDFORWARD_A = 0.10;
constexpr double MAX_FEEDBACK_A = 0.50;
constexpr double MAX_KP = 0.008;
constexpr double MAX_KD = 1.0;
constexpr uint32_t MAX_TEST_MS = 3000;
constexpr uint32_t SESSION_MS = 10000;
constexpr uint32_t FEEDBACK_TIMEOUT_MS = 150;
constexpr uint32_t TRANSITION_TIMEOUT_MS = 600;
constexpr uint32_t PERIOD_MS = 5; // 200 Hz command, NOT verified closed-loop rate.
}
