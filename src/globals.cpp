#include "main.h"
#include "pros/motors.h"
#include "pros/optical.h"
#include "pros/adi.h"
#include "pros/imu.h"
#include "globals.h"
#include "subsystems/claw.h"

// Controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Drivebase 
pros::MotorGroup left_motor_group({-13,14}, pros::MotorGearset::blue);
pros::MotorGroup right_motor_group({19, -20}, pros::MotorGearset::blue);

// Toggle Mech
pros::Motor toggle_motor(9);

// Cascade
pros::MotorGroup cascade_motor({3, 8, -7}, pros::MotorGearset::green, pros::MotorUnits::degrees);

// Pneumatics 
pros::adi::DigitalOut claw_angler('A');
pros::adi::DigitalOut toggle_holder('B');

// Claw
pros::Motor claw_motor(CLAW_PORT, CLAW_GEARSET);

// IMU 
pros::Imu imu(17);

// Distance Sensors
pros::Distance distBackLeft(11);   
pros::Distance distBackRight(18);  
pros::Distance distLeft(1); 
pros::Distance distRight(10);
