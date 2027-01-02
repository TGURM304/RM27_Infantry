//
// Created by JJ on 2026/11/15.
//
#include "shoot_task.h"

#include "bsp/time.h"
#include "utils/os.h"
#include "motor/dji.h"
#include "controller/pid.h"
#include "filter/lowpass_filter.h"
#include "rc/dr16.h"
#include "vision/vision.h"
#include "utils/vofa.h"

using namespace motor;
using namespace controller;
using namespace filter;

dji ammo_left("ammo_left", dji::M3508,dji::param_t{.id = 6,.port = E_CAN_1,.mode = dji::CURRENT, .ratio = 1.f});
dji ammo_right("ammo_right", dji::M3508,dji::param_t{.id = 7,.port = E_CAN_1,.mode = dji::CURRENT, .ratio = 1.f});

pid ammo_left_pid(750, 2, 5, 16384, 16384);
pid ammo_right_pid(750, 2, 5, 16384, 16384);

dji trigger_motor("trigger", dji::M2006,dji::param_t{.id = 5,.port = E_CAN_3,.mode = dji::CURRENT});
pid trigger_pid(700, 1, 1, 16384, 16384);
low_pass_filter trigger_filter(30.f, 1000.f);

[[noreturn]] void shoot_task(void *args) {
    ammo_left.init();
    ammo_right.init();
    trigger_motor.init();
    bool ammo_running = false;

    while (true) {
        const auto rc = rc::dr16::state();
        const auto vision_state = vision::state();

        if (rc.valid && bsp_time_get_ms() - rc.timestamp < 100) {
            if (rc.s_r == 1) {
                if (!ammo_running) ammo_left_pid.clear(), ammo_right_pid.clear();
                ammo_left.enable(), ammo_right.enable();
                ammo_left.update(ammo_left_pid(ammo_left.feedback.speed, -666));
                ammo_right.update(ammo_right_pid(ammo_right.feedback.speed, 666));
                ammo_running = true;

                if (vision_state.timestamp != 0 && bsp_time_get_ms() - vision_state.timestamp < 100 &&
                    vision_state.pkg.mode == 2) {
                    trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 15));
                } else {
                    trigger_pid.clear();
                    trigger_motor.update(0);
                }
            } else {
                if (ammo_running) ammo_left_pid.clear(), ammo_right_pid.clear();
                ammo_left.update(ammo_left_pid(ammo_left.feedback.speed, 0));
                ammo_right.update(ammo_right_pid(ammo_right.feedback.speed, 0));
                trigger_motor.update(0);
                ammo_running = false;
            }
        } else {
            if (ammo_running) ammo_left_pid.clear(), ammo_right_pid.clear();
            ammo_left.update(ammo_left_pid(ammo_left.feedback.speed, 0));
            ammo_right.update(ammo_right_pid(ammo_right.feedback.speed, 0));
            trigger_pid.clear();
            trigger_motor.update(0);
            ammo_running = false;
        }

        // vofa::send(E_UART_1, -ammo_left.state().speed, ammo_right.state().speed, ammo_left.output, ammo_right.output);
        // vofa::send(E_UART_1, vision_state.pkg.mode);

        os::task::sleep(1);
    }
}
