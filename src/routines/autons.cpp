#include "main.h"
#include "globals.h"
#include "subsystems/drivetrain.h"
#include "routines/autons.h"
#include "subsystems/cascade.h"
#include "subsystems/wallreset.h"

void angular_PID_tune() {
    chassis.setPose(0, 0, 0);
    pros::delay(200);
    chassis.turnToHeading(90, 2000);
    pros::delay(200);
    chassis.turnToHeading(180, 2000);
    pros::delay(200);
    chassis.turnToHeading(0, 2000);   
}


void lateral_PID_tune() {
    chassis.setPose(0, 0, 0);
    pros::delay(500);
    chassis.moveToPoint(0, 24, 10000);
}

void three_pin(){
    
}

void two_wall_pins(){ 

}

void secondary_one_pin(){
    
}

void primary_one_pin(){     
    
}
