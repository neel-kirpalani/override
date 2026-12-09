#include "main.h"
#include "globals.h"
#include "subsystems/drivetrain.h"
#include "routines/autons.h"
#include "subsystems/cascade.h"
#include "subsystems/wallreset.h"

void angular_PID_tune() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(45,2000);
    pros::delay(50);
    chassis.turnToHeading(270, 2000);   
}


void lateral_PID_tune() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 1500);
    pros::delay(5);
    chassis.turnToHeading(45, 980);
}

void three_pin(){
    
}

void two_wall_pins(){ 

}

void secondary_one_pin(){
    
}

void primary_one_pin(){     
    
}
