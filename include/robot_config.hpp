#pragma once

#include <cstdint>

// ============================================================================
//  ROBOT TUNING - change speeds and feel here
//  Speeds are percent of full power (0-100). Directions are handled in code.
// ============================================================================
namespace cfg {

// ---- Lift ----
constexpr float LIFT_RAISE_PCT = 100.0f;     // L1 held: raise
constexpr float LIFT_SCORE_PCT = 33.0f;      // L2: lower slowly while scoring
constexpr float LIFT_HOME_FAST_PCT = 100.0f; // R2: lower until the slow zone
constexpr float LIFT_HOME_SLOW_PCT = 50.0f;  // R2: in the slow zone, until stuck

constexpr float LIFT_SLOWDOWN_DEG = 200.0f;   // slow zone starts this many motor degrees above zero
constexpr float LIFT_STALL_RPM = 2.0f;        // slower than this while homing counts as stuck
constexpr uint32_t LIFT_STALL_MS = 1000;      // stuck this long = at the bottom, set zero
constexpr uint32_t LIFT_STALL_GRACE_MS = 300; // ignore "stuck" right after homing starts
constexpr float LIFT_ZERO_TOL_DEG = 5.0f;     // scoring stops within this of zero

// ---- Claw ----
constexpr float CLAW_INTAKE_PCT = 100.0f;       // R1 held
constexpr float CLAW_HOLD_IN_PCT = 25.0f;       // after releasing R1, keeps the piece in
constexpr float CLAW_OPEN_PCT = 100.0f;         // R1 click while holding in
constexpr float CLAW_SCORE_OPEN_PCT = 100.0f;   // R1 while lift is scoring
constexpr uint32_t CLAW_HOLD_MS = 250;          // R1 pressed longer than this = hold, not click

// ---- Rollers ----
constexpr float ROLLER_PCT = 100.0f; // B held

// ---- Driving (stick deadzones, joystick units 0-127) ----
constexpr float MOVE_DEADZONE = 10.0f;   // left stick forward/back
constexpr float STRAFE_DEADZONE = 30.0f; // left stick sideways
constexpr float TURN_DEADZONE = 10.0f;   // right stick turning

// Percent (0-100) to motor millivolts (0-12000)
constexpr float pctToMv(float pct) { return pct * 120.0f; }

} // namespace cfg
