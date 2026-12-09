#include "main.h"
#include "lemlib/api.hpp"
#include "globals.h"
#include "subsystems/drivetrain.h"
#include "routines/autons.h"
#include "routines/skills.h"
#include "subsystems/cascade.h"
#include "subsystems/screen.h"
#include "subsystems/wallreset.h"
#include "subsystems/claw.h"
#include "mvlib/api.hpp"
#include "mvlib/Optional/lemlib.hpp"


bool claw_angler_state = false;
bool toggle_holder_state = false;


// Live pose readout on the controller screen. The controller LCD is 3 lines
// of about 19 characters, and the link accepts roughly one printed line every
// 50 ms, so this prints one line at a time, spaced out, cycling X, Y, heading.
static void pose_task_fn() {
    uint32_t due = 0;
    int line = 0;
    while (true) {
        if (pros::millis() < due) {
            pros::delay(10);
            continue;
        }
        lemlib::Pose p = chassis.getPose();
        // Display heading as 0..360 only: LemLib's theta is unwrapped, so it
        // goes negative or past 360 as the robot spins.
        double hdg = p.theta;
        while (hdg < 0) hdg += 360;
        while (hdg >= 360) hdg -= 360;
        int32_t r;
        switch (line) {
            case 0:  r = controller.print(0, 0, "X: %.2f   ", p.x);     break;
            case 1:  r = controller.print(1, 0, "Y: %.2f   ", p.y);     break;
            default: r = controller.print(2, 0, "H: %.1f   ", hdg);     break;
        }
        if (r == PROS_ERR) {
            due = pros::millis() + 60;   // line slot busy, retry shortly
        } else {
            line = (line + 1) % 3;
            due = pros::millis() + 120;  // full X/Y/H refresh about 3x a second
        }
        pros::delay(10);
    }
}

void disabled() {

}

void competition_initialize(){

}

void initialize() {
    chassis.calibrate();
    
    left_motor_group.tare_position_all();
    right_motor_group.tare_position_all();
    cascade_motor.tare_position();

    cascade_init();

    left_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    right_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    // Build the brain UI and start refreshing it. Runs in the background so
    // it stays live during disabled, autonomous and driver control.
    screen_init();
    screen_task();


    auto& logger = mvlib::Logger::getInstance();
    mvlib::setOdom(&chassis);
    logger.setRobot({
        .leftDrivetrain = &left_motor_group,
        .rightDrivetrain = &right_motor_group
    });
    logger.start();

    // Start the controller-screen live pose readout (runs in every phase:
    // disabled, autonomous and driver control).
    pros::Task pose_task(pose_task_fn);

}

void autonomous() {
    lateral_PID_tune();
    
}

void opcontrol() {
    // Rumble cues. Match length and the two warning points, in seconds
    // remaining; change a cue time here and nothing else needs touching.
    constexpr int DRIVER_DURATION_S = 105;
    constexpr int CUE_1_REMAINING_S = 35;
    constexpr int CUE_2_REMAINING_S = 15;

    // One flag per cue so each rumble fires on exactly one loop iteration.
    bool cue1_fired = false;
    bool cue2_fired = false;

    left_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    // Match clock for the rumble cues below. Stamped once, here, so the cues
    // are measured from the moment driver control actually starts.
    uint32_t start = pros::millis();

    while (true) {
        // Driver-control rumble cues. Nothing blocks: this reads the clock and
        // only calls rumble() on the single iteration where a cue fires, so it
        // rides the loop's existing 25 ms delay. Signed math keeps the
        // remaining-time comparison sane after the match clock runs past zero.
        int32_t elapsed_s = static_cast<int32_t>((pros::millis() - start) / 1000);
        int32_t remaining_s = DRIVER_DURATION_S - elapsed_s;
        if (!cue1_fired && remaining_s <= CUE_1_REMAINING_S) {
            cue1_fired = true;
            controller.rumble("-");
        }
        if (!cue2_fired && remaining_s <= CUE_2_REMAINING_S) {
            cue2_fired = true;
            controller.rumble("- -");
        }
    
        

        

        
        

        

        // cascade controls
        if (cascade_homing()) {
            // Return-to-bottom is in charge until it finishes
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascade_up();
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cascade_down();
        } else {
            cascade_stop();
        }

        // Pneumatics

        // Claw (motor + rollers), L1 toggles open/close
        claw_update(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1));

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            autonomous();
        }

        //Claw angler (moved from L1 to UP)
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            claw_angler_state = !claw_angler_state;
            claw_angler.set_value(claw_angler_state);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            toggle_holder_state = !toggle_holder_state;
            toggle_holder.set_value(toggle_holder_state);
        }
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            toggle_motor.move_voltage(12000);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            toggle_motor.move_voltage(-12000);
        } else {
            toggle_motor.move_voltage(0);
        }
        

        // drive controls
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        chassis.arcade(leftY, rightX);

        pros::delay(25);

        
    }
}






