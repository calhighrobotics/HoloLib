#pragma once

#include "pros/motor_group.hpp"
#include <cstdint>
#include <initializer_list>

/**
 * @brief Robot lift as a state machine. Call update() once per control loop.
 *
 * Positions are in motor degrees relative to the zero position. The zero
 * position re-calibrates itself: whenever the lift is RESTING, zero is set to
 * the current position.
 */
class Lift {
public:
    enum class State {
        RAISING,  // driving up at full power
        HOLDING,  // motors hold their current position
        RESTING,  // power cut, zero follows the lift
        LOWERING, // homing back to zero, slows down near the bottom
        SCORING   // slowly lowering for scoring
    };

    // ---- Tuning (motor degrees / millivolts) ----
    static constexpr float RAISE_MV = 12000.0f;     // full speed up
    static constexpr float SCORE_MV = 4000.0f;      // ~33% speed down while scoring
    static constexpr float HOME_FAST_MV = 8000.0f;  // ~66% homing speed until the slow zone
    static constexpr float HOME_SLOW_MV = 3000.0f;  // homing speed near zero
    static constexpr float SLOWDOWN_DEG = 200.0f;   // start slowing this far above zero
    static constexpr float ZERO_TOL_DEG = 5.0f;     // counts as "at zero" within this
    static constexpr float STALL_RPM = 5.0f;        // below this while homing = stalled
    static constexpr uint32_t STALL_MS = 200;       // stalled this long = at the bottom
    static constexpr uint32_t STALL_GRACE_MS = 300; // ignore stall right after homing starts

    Lift(std::initializer_list<std::int8_t> ports, pros::MotorGears gearset);

    void raise(); // -> RAISING
    void hold();  // -> HOLDING at the current position
    void score(); // -> SCORING
    void home();  // -> LOWERING (back to zero, then RESTING)
    void rest();  // -> RESTING

    void update();

    State getState() const { return state; }
    float getPosition() const; // degrees above zero

private:
    pros::MotorGroup motors;
    State state = State::RESTING;
    float zero = 0.0f;
    uint32_t homeStartTime = 0;
    uint32_t stallStartTime = 0;
    bool stalling = false;

    float rawPosition() const;
    float averageVelocity() const;
};
