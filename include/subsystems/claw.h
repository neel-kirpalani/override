#pragma once
#include "main.h"
#include "globals.h"

// ===== CLAW SETTINGS (edit these) =====
constexpr int8_t CLAW_PORT = 5;                                  // smart port of the claw motor
constexpr pros::MotorGearset CLAW_GEARSET = pros::MotorGearset::green;  // UNKNOWN: set to red / green / blue to match the cartridge
constexpr bool CLAW_FORWARD_OPENS = true;                        // true: motor forward opens the claw. Flip if it runs the wrong way
constexpr int CLAW_CLOSE_POWER = 127;                            // roller/close power, -127 to 127 (always positive here)
constexpr int CLAW_OPEN_POWER = 127;                             // power while opening
constexpr int CLAW_HOLD_POWER = 15;                              // low power that keeps it open at the end of travel
constexpr double CLAW_STALL_SPEED_RPM = 10.0;                    // below this speed the motor counts as stalled (tune on the robot)
constexpr uint32_t CLAW_STALL_CHECK_MS = 300;                    // ignore stalls this long after a press (motor still speeding up)
// ======================================

// The claw runs its own background task (checks every 10 ms), so the stall
// detection and hold power work in driver control AND while auton drives.
// The task starts itself on the first call to any function below.

// Auton: close the claw (stops the rollers when a piece is inside). Returns immediately.
void claw_close();
// Auton: open the claw (holds open at low power). Returns immediately.
void claw_open();

// Driver control: call every loop. Pass true on the loop where the claw button was newly pressed.
void claw_update(bool toggle_pressed);

// Optional: start the background task early (e.g. in initialize()). Safe to call more than once.
void claw_init();

