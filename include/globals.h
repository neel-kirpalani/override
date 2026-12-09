#pragma once

#include "api.h"
#include "lemlib/api.hpp"

// Controller
extern pros::Controller controller;

// Drivebase motor groups
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;

// Cascade motor group
extern pros::MotorGroup cascade_motor;


// Optical sensors
extern pros::Optical colorSensor;
extern pros::Optical sortSensor;

// Pneumatics
extern pros::adi::DigitalOut claw_angler;
extern pros::adi::DigitalOut toggle_holder;

// IMU
extern pros::Imu imu;

// Toggle Mech
extern pros::Motor toggle_motor;

// Claw
extern pros::Motor claw_motor;

// Distance Sensors
extern pros::Distance distBackLeft;
extern pros::Distance distBackRight;
extern pros::Distance distLeft;
extern pros::Distance distRight;
