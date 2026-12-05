#include "subsystems/claw.h"

namespace {
enum class ClawState {
    IDLE,         // start of the program, motor off
    CLOSING,      // closing, rollers running, no piece seen
    CLOSED_PIECE, // piece inside, rollers stopped, bands keep it closed
    OPENING,      // opening at full power until it stalls at the end
    OPEN_HOLD     // fully open, low power hold
};

ClawState state = ClawState::IDLE;
uint32_t state_start = 0;
bool brake_set = false;

// +1 or -1: motor direction that closes the claw
int close_sign() { return CLAW_FORWARD_OPENS ? -1 : 1; }

void enter(ClawState s) {
    state = s;
    state_start = pros::millis();
}

bool stalled() {
    return pros::millis() - state_start >= CLAW_STALL_CHECK_MS &&
           std::abs(claw_motor.get_actual_velocity()) < CLAW_STALL_SPEED_RPM;
}
}  // namespace

void claw_update(bool toggle_pressed) {
    if (!brake_set) {
        claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        brake_set = true;
    }

    if (toggle_pressed) {
        if (state == ClawState::CLOSING || state == ClawState::CLOSED_PIECE) {
            enter(ClawState::OPENING);
        } else {
            enter(ClawState::CLOSING);
        }
    }

    switch (state) {
        case ClawState::IDLE:
            claw_motor.move(0);
            break;
        case ClawState::CLOSING:
            claw_motor.move(close_sign() * CLAW_CLOSE_POWER);
            if (stalled()) enter(ClawState::CLOSED_PIECE);
            break;
        case ClawState::CLOSED_PIECE:
            claw_motor.move(0);
            break;
        case ClawState::OPENING:
            claw_motor.move(-close_sign() * CLAW_OPEN_POWER);
            if (stalled()) enter(ClawState::OPEN_HOLD);
            break;
        case ClawState::OPEN_HOLD:
            claw_motor.move(-close_sign() * CLAW_HOLD_POWER);
            break;
    }
}
