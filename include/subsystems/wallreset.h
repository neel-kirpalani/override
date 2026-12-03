#pragma once
#include "main.h"
#include "globals.h"

// ===== MEASURE AND EDIT THESE (placeholders until measured) =====
constexpr double SENSOR_SPACING_MM        = 200.0;  // PLACEHOLDER: gap between the two rear sensor faces
constexpr double SENSOR_FROM_BACK_EDGE_MM = 10.0;   // PLACEHOLDER: sensor face inset from the back edge
constexpr double CENTER_FROM_BACK_EDGE_MM = 190.0;  // PLACEHOLDER: back edge to the turning center
constexpr double ANGLE_SIGN = 1.0;                  // +1 or -1: flip if the angle comes out with the wrong sign
// ================================================================

// Which field wall the robot's BACK is facing
enum class Wall { NEG_Y, POS_Y, NEG_X, POS_X };

// Call only while the robot is stopped with its back to a wall.
// Returns false and leaves the pose unchanged if a reading is bad.
bool wall_reset_back(Wall wall, bool correct_heading = false);
