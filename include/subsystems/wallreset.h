#pragma once
#include "main.h"
#include "globals.h"

// ===== MEASURE AND EDIT THESE =====
// Rear sensors (measured)
constexpr double SENSOR_SPACING_MM        = 266;  // gap between the two rear sensor faces
constexpr double SENSOR_FROM_BACK_EDGE_MM = 66;   // rear sensor face inset from the back edge
constexpr double CENTER_FROM_BACK_EDGE_MM = 217;  // back edge to the turning center
constexpr double ANGLE_SIGN = 1.0;                // +1 or -1: flip if the rear angle comes out with the wrong sign

// Side sensors (PLACEHOLDERS until measured)
// Sideways distance from the turning center to the sensor face (not from the robot's edge)
constexpr double LEFT_SENSOR_FROM_CENTER_MM  = 150.0;  // PLACEHOLDER
constexpr double RIGHT_SENSOR_FROM_CENTER_MM = 150.0;  // PLACEHOLDER
// ==================================

// Which field wall the sensor is facing
enum class Wall { NEG_Y, POS_Y, NEG_X, POS_X };

// Call only while the robot is stopped with its back to a wall.
// Returns false and leaves the pose unchanged if a reading is bad.
bool wall_reset_back(Wall wall, bool correct_heading = false);

// Call only while stopped with the left (or right) side facing a wall.
// Uses odometry heading to account for small angles; returns false and leaves
// the pose unchanged if a reading is bad or the robot is more than 10 degrees off square.
// Sets only the one coordinate (x or y) that wall fixes.
bool wall_reset_left(Wall wall);
bool wall_reset_right(Wall wall);
