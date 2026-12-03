#include "main.h"
#include "lemlib/api.hpp"
#include "globals.h"
#include "subsystems/drivetrain.h"
#include "subsystems/wallreset.h"
#include <cmath>

namespace {
constexpr double PI = 3.14159265358979323846;
constexpr double FIELD_HALF_IN = 72.0;
constexpr double MM_PER_IN = 25.4;
constexpr double MIN_VALID_MM = 20.0;
constexpr double MAX_VALID_MM = 1500.0;
constexpr double MAX_ANGLE_DEG = 20.0;       // rear reset: max angle to the wall
constexpr double MAX_SIDE_ANGLE_DEG = 10.0;  // side reset: max heading error from square
constexpr int SAMPLES = 5;
constexpr int SAMPLE_DELAY_MS = 25;

// Average SAMPLES reads; false if any read is out of range
bool read_avg_mm(pros::Distance& s, double& out) {
    double sum = 0;
    for (int i = 0; i < SAMPLES; i++) {
        double d = s.get();
        if (d < MIN_VALID_MM || d > MAX_VALID_MM) return false;
        sum += d;
        pros::delay(SAMPLE_DELAY_MS);
    }
    out = sum / SAMPLES;
    return true;
}

// Wrap an angle in degrees to [-180, 180)
double wrap180(double a) {
    a = std::fmod(a + 180.0, 360.0);
    if (a < 0) a += 360.0;
    return a - 180.0;
}

// Direction the wall is in, as a LemLib heading (0 = +Y, 90 = +X, clockwise)
double wall_direction(Wall wall) {
    switch (wall) {
        case Wall::POS_Y: return 0;
        case Wall::POS_X: return 90;
        case Wall::NEG_Y: return 180;
        case Wall::NEG_X: return 270;
    }
    return 0;
}

// Shared by left and right. beam_offset_deg: -90 for a left sensor, +90 for a right sensor.
bool side_reset(pros::Distance& sensor, double from_center_mm, double beam_offset_deg, Wall wall) {
    double d;
    if (!read_avg_mm(sensor, d)) return false;

    lemlib::Pose p = chassis.getPose();
    // Angle between the sensor's beam and the wall's straight-on direction
    double beam_heading = p.theta + beam_offset_deg;
    double err_deg = wrap180(beam_heading - wall_direction(wall));
    if (std::fabs(err_deg) > MAX_SIDE_ANGLE_DEG) return false;  // wrong wall, or not square enough

    double dist_in = (d + from_center_mm) * std::cos(err_deg * PI / 180.0) / MM_PER_IN;

    double x = p.x, y = p.y;
    switch (wall) {
        case Wall::NEG_Y: y = -FIELD_HALF_IN + dist_in; break;
        case Wall::POS_Y: y =  FIELD_HALF_IN - dist_in; break;
        case Wall::NEG_X: x = -FIELD_HALF_IN + dist_in; break;
        case Wall::POS_X: x =  FIELD_HALF_IN - dist_in; break;
    }
    chassis.setPose(x, y, p.theta);
    return true;
}
}  // namespace

bool wall_reset_back(Wall wall, bool correct_heading) {
    double dL, dR;
    if (!read_avg_mm(distBackLeft, dL) || !read_avg_mm(distBackRight, dR)) return false;

    double angle = std::atan2(dR - dL, SENSOR_SPACING_MM) * ANGLE_SIGN;  // radians
    if (std::fabs(angle) > MAX_ANGLE_DEG * PI / 180.0) return false;     // too crooked, or not a flat wall

    double avg_mm = (dL + dR) / 2.0;
    double center_offset_mm = CENTER_FROM_BACK_EDGE_MM - SENSOR_FROM_BACK_EDGE_MM;
    double dist_in = (avg_mm + center_offset_mm) * std::cos(angle) / MM_PER_IN;

    lemlib::Pose p = chassis.getPose();
    double x = p.x, y = p.y, theta = p.theta;
    double wall_heading = 0;  // heading when square to the wall, facing away from it
    switch (wall) {
        case Wall::NEG_Y: y = -FIELD_HALF_IN + dist_in; wall_heading = 0;   break;
        case Wall::POS_Y: y =  FIELD_HALF_IN - dist_in; wall_heading = 180; break;
        case Wall::NEG_X: x = -FIELD_HALF_IN + dist_in; wall_heading = 90;  break;
        case Wall::POS_X: x =  FIELD_HALF_IN - dist_in; wall_heading = 270; break;
    }
    if (correct_heading) {
        theta = std::fmod(wall_heading + angle * 180.0 / PI + 360.0, 360.0);
    }
    chassis.setPose(x, y, theta);
    return true;
}

bool wall_reset_left(Wall wall) {
    return side_reset(distLeft, LEFT_SENSOR_FROM_CENTER_MM, -90.0, wall);
}

bool wall_reset_right(Wall wall) {
    return side_reset(distRight, RIGHT_SENSOR_FROM_CENTER_MM, 90.0, wall);
}
