#include "subsystems/claw.h"
#include <atomic>

namespace {
enum class ClawState {
    IDLE,         // start of the program, motor off
    CLOSING,      // closing, rollers running, no piece seen
    CLOSED_PIECE, // piece inside, rollers stopped, bands keep it closed
    OPENING,      // opening at full power until it stalls at the end
    OPEN_HOLD     // fully open, low power hold
};

enum class Request { NONE, CLOSE, OPEN, TOGGLE };

// Only the claw task touches state. Everything else just leaves a request here.
ClawState state = ClawState::IDLE;
uint32_t state_start = 0;
std::atomic<Request> request{Request::NONE};
std::atomic<bool> task_started{false};

// +1 or -1: motor direction that closes the claw
int close_sign() { return CLAW_FORWARD_OPENS ? -1 : 1; }

void enter(ClawState s) {
    state = s;
    state_start = pros::millis();
}

bool is_closing_or_closed() {
    return state == ClawState::CLOSING || state == ClawState::CLOSED_PIECE;
}

bool stalled() {
    return pros::millis() - state_start >= CLAW_STALL_CHECK_MS &&
           std::abs(claw_motor.get_actual_velocity()) < CLAW_STALL_SPEED_RPM;
}

// One pass of the state machine. Runs every 10 ms from the claw task.
void step() {
    switch (request.exchange(Request::NONE)) {
        case Request::CLOSE:
            if (!is_closing_or_closed()) enter(ClawState::CLOSING);
            break;
        case Request::OPEN:
            if (state != ClawState::OPENING && state != ClawState::OPEN_HOLD) enter(ClawState::OPENING);
            break;
        case Request::TOGGLE:
            if (is_closing_or_closed()) {
                enter(ClawState::OPENING);
            } else {
                enter(ClawState::CLOSING);
            }
            break;
        case Request::NONE:
            break;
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

void claw_loop(void*) {
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    while (true) {
        step();
        pros::delay(10);
    }
}
}  // namespace

void claw_init() {
    if (task_started.exchange(true)) return;  // already running
    new pros::Task(claw_loop, nullptr, "claw");
}

void claw_close() {
    claw_init();
    request.store(Request::CLOSE);
}

void claw_open() {
    claw_init();
    request.store(Request::OPEN);
}

void claw_update(bool toggle_pressed) {
    claw_init();
    if (toggle_pressed) request.store(Request::TOGGLE);
}
