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
// 25-30mm: manufacturer range 1..60, NOT a Damiao CAN ID. 16-20mm: fixed IDs, unused.
constexpr uint8_t NODE = 1;
constexpr uint32_t OSCILLATOR_MHZ = 20; // User-confirmed MCP2518FD module, 20 MHz crystal.
#ifdef VAXOR_FAMILY_1620
// ---- VAXOR X20S/X20L-UZ50-MH-2 (16-20mm family, env esp32s3-x20) ----
// Basis: VAXOR X20 catalog (motor): rated speed <=2000 rpm, no-load <=3500 rpm,
// continuous stall phase current 0.7 A, max stall current 1.5 A (16 V),
// Kt 29.5 mN*m/A, supply 12-16 V; 50:1 gear efficiency 64% max / 58% at stall.
// Same proportions as the X25S limits. Rotor-side protocol units.
// FREE-OUTPUT BENCH VALUES: reduce travel/target to the joint's range in the hand.
constexpr const char *MOTOR_NAME = "x20";
constexpr const char *NVS_NAMESPACE = "x20"; // never load X25S-tuned params
constexpr double MAX_COMMAND_RPM = 2000.0;      // rated speed; 40 rpm at output
constexpr double MAX_FEEDBACK_RPM = 2500.0;     // 125% of rated
constexpr uint32_t MAX_TEST_MS = 3000;
constexpr double MAX_TARGET_DELTA_DEG = 3600.0; // 72 deg at output
constexpr double MAX_TRAVEL_DEG = 42000.0;      // covers 2000 rpm x 3 s = 36000 deg
// Leaves lim.fb_a >= lim.ff_a + 0.1; the friction/cogging share is not yet measured.
constexpr double MAX_FEEDFORWARD_A = 0.40;
// ~83% of continuous stall current, as for the X25S; ~0.51 N*m at output.
constexpr double MAX_FEEDBACK_A = 0.58;
constexpr double MAX_KP = 0.008; // Manual's recommended starting value (same drive law).
constexpr double MAX_KD = 1.0;
// Protocol speed field limit (+/-3000 rpm); the 3500 rpm no-load speed is not encodable.
constexpr double RATED_RPM = 3000.0, CONTINUOUS_STALL_A = 0.7;
// Runtime parameter defaults. 0.0295 * 50 * 0.6 = 0.885 N*m output per amp.
// Friction and cogging models are zero until this motor is characterized on the bench;
// its pole/slot count is not in the catalog, so the cogging orders may differ too.
constexpr double MOTOR_RATIO = 50, MOTOR_KT = 0.0295, MOTOR_EFF = 0.6;
constexpr double COMP_FRIC_C = 0, COMP_FRIC_B = 0;
constexpr double COMP_COG_A[3] = {0, 0, 0};
#else
// ---- VAXOR X25S-UZ50 (25-30mm family) ----
constexpr const char *MOTOR_NAME = "x25s";
constexpr const char *NVS_NAMESPACE = "x25s";
// Bench limits, in MANUAL PROTOCOL units = rotor side. 2026-11-18 hand test:
// ~45 deg at output -> ~2288 protocol deg (~50.8:1), consistent with UZ50 = 50:1.
// Output-side equivalents below assume 50:1.
// Basis: VAXOR X25 catalog (motor): rated speed <=2000 rpm, no-load <=3000 rpm,
// continuous stall phase current 1.2 A, max stall current 3.2 A, Kt 42 mN*m/A.
// FREE-OUTPUT BENCH VALUES. Reduce travel/target to the joint's mechanical range
// before mounting the actuator in the hand.
constexpr double MAX_COMMAND_RPM = 2000.0;      // 50% of rated; ~20 rpm at output
// 75% of rated. Position-mode steps hit ~1940 rpm internally, so large steps
// still trip by design; use small steps until a host-side ramp exists.
constexpr double MAX_FEEDBACK_RPM = 3000.0;
constexpr uint32_t MAX_TEST_MS = 3000;
constexpr double MAX_TARGET_DELTA_DEG = 3600.0; // ~72 deg at output
// Must cover a full-length speed test: 1000 rpm x 3 s = 18000 deg; +10% margin.
constexpr double MAX_TRAVEL_DEG = 42000.0;      // ~396 deg at output
// MIT feedforward cap. Torque/admittance examples need user torque plus friction
// (~0.13 A) plus cogging (~0.25 A peak) compensation; 0.30 A stalled in cogging wells.
constexpr double MAX_FEEDFORWARD_A = 0.60;
// ~83% of continuous stall current (catalog values +/-10%); ~1.15 N*m at output
// with 55% stall-point gear efficiency. Trip threshold only, not a drive limit.
constexpr double MAX_FEEDBACK_A = 1.00;
constexpr double MAX_KP = 0.008; // Manufacturer's recommended starting value.
constexpr double MAX_KD = 1.0;   // Manufacturer's recommended starting value.

constexpr double RATED_RPM = 3000.0, CONTINUOUS_STALL_A = 1.2;
// Bench-fitted on 2026-11-20 (rotor side, see docs/TROUBLESHOOTING.md 2026-11-18).
constexpr double MOTOR_RATIO = 50, MOTOR_KT = 0.042, MOTOR_EFF = 0.6;
constexpr double COMP_FRIC_C = 0.11, COMP_FRIC_B = 0.126;
constexpr double COMP_COG_A[3] = {0.1778, 0.0545, 0.0149};
#endif
static_assert(MAX_FEEDBACK_RPM > MAX_COMMAND_RPM && MAX_FEEDBACK_RPM <= RATED_RPM,
              "feedback rpm trip must sit between command limit and rated speed");
static_assert(MAX_FEEDBACK_A > MAX_FEEDFORWARD_A && MAX_FEEDBACK_A < CONTINUOUS_STALL_A,
              "current trip must exceed feedforward and stay below continuous stall current");
static_assert(MAX_TRAVEL_DEG >= MAX_COMMAND_RPM * 6.0 * MAX_TEST_MS / 1000.0,
              "travel limit would stop a full-speed, full-length speed test");
static_assert(MAX_TRAVEL_DEG > MAX_TARGET_DELTA_DEG, "travel must exceed target range");
constexpr uint32_t SESSION_MS = 10000;
// Live (continuous on-board control) hard caps; runtime params may only go lower.
constexpr uint32_t MAX_LIVE_MS = 300000;       // one live run, then automatic stop
constexpr uint32_t MAX_HOST_TIMEOUT_MS = 2000; // host heartbeat silence before trip
constexpr double MAX_LIVE_STEP_DEG = 60;       // p_des change per period (2000 rpm x 5 ms)
static_assert(MAX_LIVE_STEP_DEG >= MAX_COMMAND_RPM * 6.0 * 0.005, "live slew must allow full command speed");
constexpr uint32_t FEEDBACK_TIMEOUT_MS = 150;
constexpr uint32_t TRANSITION_TIMEOUT_MS = 600;
constexpr uint32_t PERIOD_MS = 5; // 200 Hz command, NOT verified closed-loop rate.
}
