#include "lift.hpp"
#include "pros/rtos.hpp"
#include <cmath>

Lift::Lift(std::initializer_list<std::int8_t> ports, pros::MotorGears gearset)
    : motors(ports, gearset, pros::MotorUnits::degrees) {}

float Lift::rawPosition() const {
    auto positions = motors.get_position_all();
    if (positions.empty())
        return 0.0f;
    double total = 0.0;
    for (double p : positions)
        total += p;
    return static_cast<float>(total / positions.size());
}

float Lift::averageVelocity() const {
    auto velocities = motors.get_actual_velocity_all();
    if (velocities.empty())
        return 0.0f;
    double total = 0.0;
    for (double v : velocities)
        total += v;
    return static_cast<float>(total / velocities.size());
}

float Lift::getPosition() const { return rawPosition() - zero; }

void Lift::raise() {
    if (state == State::RAISING)
        return;
    state = State::RAISING;
    motors.move_voltage(RAISE_MV);
}

void Lift::hold() {
    state = State::HOLDING;
    motors.set_brake_mode_all(pros::MotorBrake::hold);
    motors.brake();
}

void Lift::score() {
    if (state == State::SCORING)
        return;
    state = State::SCORING;
    motors.move_voltage(-SCORE_MV);
}

void Lift::home() {
    if (state == State::LOWERING || state == State::RESTING)
        return;
    state = State::LOWERING;
    homeStartTime = pros::millis();
    stalling = false;
}

void Lift::rest() {
    state = State::RESTING;
    motors.set_brake_mode_all(pros::MotorBrake::coast);
    motors.brake(); // coast brake = no power
    zero = rawPosition();
}

void Lift::update() {
    switch (state) {
    case State::RAISING:
        motors.move_voltage(RAISE_MV);
        break;

    case State::HOLDING:
        // The motors' built-in hold brake keeps the position.
        break;

    case State::RESTING:
        // Power is off; keep zero locked to wherever the lift is sitting.
        zero = rawPosition();
        break;

    case State::SCORING:
        if (getPosition() <= ZERO_TOL_DEG) {
            rest(); // reached the bottom without a score
        } else {
            motors.move_voltage(-SCORE_MV);
        }
        break;

    case State::LOWERING: {
        float pos = getPosition();
        uint32_t now = pros::millis();

        // Stall detection: if the lift stops moving while homing, it is on the
        // hard stop even if the encoder disagrees, so treat that as zero.
        if (now - homeStartTime > STALL_GRACE_MS && std::abs(averageVelocity()) < STALL_RPM) {
            if (!stalling) {
                stalling = true;
                stallStartTime = now;
            } else if (now - stallStartTime >= STALL_MS) {
                rest();
                break;
            }
        } else {
            stalling = false;
        }

        if (pos <= ZERO_TOL_DEG) {
            rest();
        } else {
            motors.move_voltage(pos < SLOWDOWN_DEG ? -HOME_SLOW_MV : -HOME_FAST_MV);
        }
        break;
    }
    }
}
