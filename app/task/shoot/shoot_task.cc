//
// Created by JJ on 2026/11/15.
//
#include "shoot_task.h"

#include "bsp/uart.h"
#include "utils/os.h"
#include "motor/dji.h"
#include "controller/pid.h"
#include "filter/lowpass_filter.h"
#include "rc/dr16.h"
#include "utils/vofa.h"

using namespace motor;
using namespace controller;
using namespace filter;

dji ammo_left("ammo_left", dji::M3508,dji::param_t{.id = 1,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 1);
dji ammo_right("ammo_right", dji::M3508,dji::param_t{.id = 2,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 1);

pid ammo_left_pid(750, 20, 5, 16384, 16384);
pid ammo_right_pid(750, 20, 5, 16384, 16384);

dji trigger_motor("trigger", dji::M2006,dji::param_t{.id = 5,.port = E_CAN_3,.mode = dji::CURRENT}, -1);
pid trigger_pid(700, 1, 1, 16384, 16384);
low_pass_filter trigger_filter(30.f, 1000.f);

float spd = 0;
[[noreturn]] void shoot_task(void *args) {
    ammo_left.init();
    ammo_right.init();
    trigger_motor.init();
    while (true) {
        ammo_left.update(ammo_left_pid(ammo_left.feedback.speed, -1));
        ammo_right.update(ammo_right_pid(ammo_right.feedback.speed, 1));
        trigger_motor.update(trigger_pid(trigger_filter.update(trigger_motor.feedback.speed), 17));

        os::task::sleep(1);
    }
}