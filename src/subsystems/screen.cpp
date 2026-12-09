#include "main.h"
#include "globals.h"
#include "subsystems/cascade.h"
#include "subsystems/drivetrain.h"
#include "subsystems/screen.h"
#include "liblvgl/lvgl.h"
#include <cstdio>

// =============================================================================
// 936C brain screen - one page of plain text. No tabs, no buttons, nothing
// to scroll: every line is on the screen at once and updates live.
//
//   X / Y / H    odom pose, inches and degrees, refreshed every 50 ms
//   CASCADE      lift position, the same value cascade_go_to() takes
//   RESET        last wall reset: OK with how far it moved the pose, or FAIL
//                with the raw sensor readings
//   SENS         raw distance readings in mm (9999 = sensor sees nothing)
//   MOTORS       "OK" until a motor passes 50 C, then it names the hot one
// =============================================================================

namespace {

constexpr uint32_t COL_BG   = 0x121417;
constexpr uint32_t COL_TEXT = 0xE6E8EC;
constexpr uint32_t COL_DIM  = 0x9BA3AE;
constexpr uint32_t COL_OK   = 0x4CAF87;
constexpr uint32_t COL_WARN = 0xD9A544;
constexpr uint32_t COL_HOT  = 0xD96A5C;

// V5 motors start cutting out around 55 C, so warn before that.
constexpr double TEMP_WARN = 50.0;
constexpr double TEMP_HOT  = 55.0;

lv_obj_t* scr       = nullptr;
lv_obj_t* l_x       = nullptr;
lv_obj_t* l_y       = nullptr;
lv_obj_t* l_h       = nullptr;
lv_obj_t* l_cascade = nullptr;
lv_obj_t* l_reset   = nullptr;
lv_obj_t* l_sens    = nullptr;
lv_obj_t* l_motors  = nullptr;

// Last wall-reset result. screen_report_reset() runs in the driver task, so
// it only writes these plain values; the LVGL timer draws them, keeping all
// LVGL calls in one task.
char     reset_text[48] = "RESET  -";
uint32_t reset_col      = COL_DIM;
bool     reset_dirty    = false;

lv_obj_t* line(int y, const lv_font_t* font, uint32_t col) {
    lv_obj_t* l = lv_label_create(scr);
    lv_label_set_text(l, "-");
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(col), 0);
    lv_obj_set_pos(l, 10, y);
    return l;
}

// Worst temperature across every motor, plus a short name for where it is.
void hottest_motor(char* out, size_t n, double* out_temp) {
    struct Group { const char* name; pros::MotorGroup* g; };
    static const Group groups[] = {
        {"DRIVE L", &left_motor_group},
        {"DRIVE R", &right_motor_group},
        {"CASCADE", &cascade_motor},
    };
    struct Single { const char* name; pros::Motor* m; };
    static const Single singles[] = {
        {"CLAW", &claw_motor},
        {"TOGGLE", &toggle_motor},
    };

    double hottest = -1.0;
    out[0] = '\0';

    for (const Group& gr : groups) {
        std::vector<double> temps = gr.g->get_temperature_all();
        for (size_t k = 0; k < temps.size(); k++) {
            double t = temps[k];
            if (t > 200.0) continue;  // unplugged motor reports garbage
            if (t > hottest) {
                hottest = t;
                snprintf(out, n, "%s #%d", gr.name, (int)k + 1);
            }
        }
    }
    for (const Single& s : singles) {
        double t = s.m->get_temperature();
        if (t > 200.0) continue;
        if (t > hottest) {
            hottest = t;
            snprintf(out, n, "%s", s.name);
        }
    }
    *out_temp = hottest;
}

void screen_step() {
    char buf[48];

    lemlib::Pose p = chassis.getPose();
    snprintf(buf, sizeof(buf), "X  %.1f", p.x);
    lv_label_set_text(l_x, buf);
    snprintf(buf, sizeof(buf), "Y  %.1f", p.y);
    lv_label_set_text(l_y, buf);
    snprintf(buf, sizeof(buf), "H  %.1f", p.theta);
    lv_label_set_text(l_h, buf);

    snprintf(buf, sizeof(buf), "CASCADE  %.0f", cascade_position());
    lv_label_set_text(l_cascade, buf);

    snprintf(buf, sizeof(buf), "SENS  BL %d  BR %d  SL %d  SR %d",
             (int)distBackLeft.get(), (int)distBackRight.get(),
             (int)distLeft.get(), (int)distRight.get());
    lv_label_set_text(l_sens, buf);

    if (reset_dirty) {
        reset_dirty = false;
        lv_label_set_text(l_reset, reset_text);
        lv_obj_set_style_text_color(l_reset, lv_color_hex(reset_col), 0);
    }

    // Temperatures drift slowly; checking twice a second is plenty.
    static uint32_t last_motor = 0;
    uint32_t now = pros::millis();
    if (now - last_motor >= 500) {
        last_motor = now;
        double t;
        char where[24];
        hottest_motor(where, sizeof(where), &t);
        if (t < TEMP_WARN) {
            lv_label_set_text(l_motors, "MOTORS  OK");
            lv_obj_set_style_text_color(l_motors, lv_color_hex(COL_OK), 0);
        } else {
            snprintf(buf, sizeof(buf), "%s  %s  %.0fC",
                     t >= TEMP_HOT ? "MOTOR HOT" : "MOTOR WARM", where, t);
            lv_label_set_text(l_motors, buf);
            lv_obj_set_style_text_color(l_motors,
                lv_color_hex(t >= TEMP_HOT ? COL_HOT : COL_WARN), 0);
        }
    }
}

}  // namespace

void screen_init() {
    // Lay out against the real display height: the V5's LVGL drawable is
    // shorter than the physical 272 px panel, so hard-coding 272 would push
    // the bottom line off the screen.
    int disp_h = 240;
    lv_display_t* d = lv_display_get_default();
    if (d) {
        int h = lv_display_get_vertical_resolution(d);
        if (h > 0) disp_h = h;
    }
    const int lh = disp_h / 8;   // 7 lines, plus a bottom margin

    scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG), 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_screen_load(scr);

    int y = 0;
    l_x = line(y, &lv_font_montserrat_18, COL_TEXT); y += lh;
    l_y = line(y, &lv_font_montserrat_18, COL_TEXT); y += lh;
    l_h = line(y, &lv_font_montserrat_18, COL_TEXT); y += lh;
    l_cascade = line(y, &lv_font_montserrat_14, COL_TEXT); y += lh;
    l_reset = line(y, &lv_font_montserrat_14, COL_DIM); y += lh;
    lv_label_set_text(l_reset, reset_text);
    l_sens = line(y, &lv_font_montserrat_14, COL_DIM); y += lh;
    l_motors = line(y, &lv_font_montserrat_14, COL_OK);
    lv_label_set_text(l_motors, "MOTORS  OK");
}

void screen_task() {
    lv_timer_create([](lv_timer_t*) { screen_step(); }, 50, nullptr);
}

void screen_report_reset(const char* name, bool ok, char axis, double moved_in,
                         int raw_a, int raw_b) {
    if (ok) {
        snprintf(reset_text, sizeof(reset_text), "RESET  %s OK  %c %+.1f in",
                 name, axis, moved_in);
    } else if (raw_b >= 0) {
        snprintf(reset_text, sizeof(reset_text), "RESET  %s FAIL  %d / %d mm",
                 name, raw_a, raw_b);
    } else {
        snprintf(reset_text, sizeof(reset_text), "RESET  %s FAIL  %d mm",
                 name, raw_a);
    }
    reset_col = ok ? COL_OK : COL_HOT;
    reset_dirty = true;
}

// Legacy no-op: main.cpp used to call this to start the match clock, which
// the single-page screen no longer shows. Kept so an intermediate commit
// still builds; delete together with the call in main.cpp.
void screen_match_start() {}
