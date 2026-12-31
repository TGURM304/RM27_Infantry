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
#include "utils/vofa.h"

using namespace motor;
using namespace controller;
using namespace filter;

dji ammo_left("ammo_left", dji::M3508,dji::param_t{.id = 6,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 1.f);
dji ammo_right("ammo_right", dji::M3508,dji::param_t{.id = 7,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 1.f);

pid ammo_left_pid(750, 20, 5, 16384, 16384);
pid ammo_right_pid(750, 20, 5, 16384, 16384);

dji trigger_motor("trigger", dji::M2006,dji::param_t{.id = 5,.port = E_CAN_3,.mode = dji::CURRENT}, -1);
pid trigger_pid(700, 1, 1, 16384, 16384);
low_pass_filter trigger_filter(30.f, 1000.f);

[[noreturn]] void shoot_task(void *args) {
    ammo_left.init();
    ammo_right.init();
    trigger_motor.init();

    while (true) {
        const auto rc = rc::dr16::state();

        if (rc.valid && bsp_time_get_ms() - rc.timestamp < 100 && (rc.s_r == 1 or rc.s_l == 1)) {
            if (!ammo_left.enabled || !ammo_right.enabled || !trigger_motor.enabled) {
                ammo_left.enable(), ammo_right.enable(), trigger_motor.enable();
            }
            if (rc.s_r == 1) {
                float l = ammo_left_pid(ammo_left.feedback.speed, -550);
                float r = ammo_right_pid(ammo_right.feedback.speed, 550);

                ammo_left.update(l);
                ammo_right.update(r);

                if (rc.s_l == 1) trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 15));
                else {
                    trigger_pid.clear();
                    trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 0));
                }

            } else {
                ammo_left_pid.clear(), ammo_right_pid.clear(), trigger_pid.clear();
                float l = ammo_left_pid(ammo_left.feedback.speed, 0);
                float r = ammo_right_pid(ammo_right.feedback.speed, 0);

                ammo_left.update(l);
                ammo_right.update(r);
                trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 0));
            }
        } else {
            // ammo_left.disable(), ammo_right.disable(), trigger_motor.disable();
            ammo_left_pid.clear(), ammo_right_pid.clear(), trigger_pid.clear();
            float l = ammo_left_pid(ammo_left.feedback.speed, 0);
            float r = ammo_right_pid(ammo_right.feedback.speed, 0);

            ammo_left.update(l);
            ammo_right.update(r);
            trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 0));
        }

        vofa::send(E_UART_1, ammo_left.feedback.speed, ammo_right.feedback.speed, ammo_left.output, ammo_right.output);

        os::task::sleep(1);
    }
}
