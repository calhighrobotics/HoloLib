#pragma once

#include "pros/motor_group.hpp"
#include "robot_config.hpp"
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

    // Tuning lives in robot_config.hpp
    static constexpr float RAISE_MV = cfg::pctToMv(cfg::LIFT_RAISE_PCT);
    static constexpr float SCORE_MV = cfg::pctToMv(cfg::LIFT_SCORE_PCT);
    static constexpr float HOME_FAST_MV = cfg::pctToMv(cfg::LIFT_HOME_FAST_PCT);
    static constexpr float HOME_SLOW_MV = cfg::pctToMv(cfg::LIFT_HOME_SLOW_PCT);
    static constexpr float SLOWDOWN_DEG = cfg::LIFT_SLOWDOWN_DEG;
    static constexpr float ZERO_TOL_DEG = cfg::LIFT_ZERO_TOL_DEG;
    static constexpr float STALL_RPM = cfg::LIFT_STALL_RPM;
    static constexpr uint32_t STALL_MS = cfg::LIFT_STALL_MS;
    static constexpr uint32_t STALL_GRACE_MS = cfg::LIFT_STALL_GRACE_MS;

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
