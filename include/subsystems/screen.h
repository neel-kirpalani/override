#pragma once
#include "main.h"
#include "globals.h"

// Set up the screen. Call once from initialize().
void screen_init();

// Start the refresh timer. Call once from initialize().
void screen_task();

// Record the result of a wall-reset test so the brain screen can show it.
// name: "BACK", "LEFT" or "RIGHT". axis: the coordinate that was reset
// ('x' or 'y'). moved_in: how far the reset shifted that coordinate, in
// inches (post minus pre). raw_a / raw_b: the raw sensor readings in mm
// (pass raw_b = -1 when there is only one sensor).
void screen_report_reset(const char* name, bool ok, char axis, double moved_in,
                         int raw_a, int raw_b);

// Legacy no-op kept so older main.cpp revisions still link; remove together
// with the call in main.cpp.
void screen_match_start();
