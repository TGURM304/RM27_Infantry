//
// Created by JJ on 2026/10/31.
//
#include "chassis_task.h"
#include "def.h"

#include "bsp/can.h"
#include "bsp/sys.h"
#include "bsp/time.h"
#include "utils/os.h"
#include "motor/dji.h"
#include "controller/pid.h"
#include "utils/msg.h"
#include "utils/vofa.h"

constexpr float SQRT2 = M_SQRT2;
constexpr float fpi = M_PI;

using namespace motor;
using namespace controller;
msg::can_receiver<data_to_chassis, E_CAN_3, 0x311> chassis_rx;
msg::can_sender<data_to_gimbal, E_CAN_3, 0x322> chassis_tx;

dji motor_1("FL", dji::M3508,dji::param_t{.id = 1,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 268.f / 17.f);
dji motor_2("BL", dji::M3508,dji::param_t{.id = 2,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 268.f / 17.f);
dji motor_3("BR", dji::M3508,dji::param_t{.id = 3,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 268.f / 17.f);
dji motor_4("FR", dji::M3508,dji::param_t{.id = 4,.port = E_CAN_1,.mode = dji::CURRENT}, -1, 268.f / 17.f);
pid vx_pid(40, 0.f, 0.9f, 0.f, CHASSIS_MAX_WHEEL_FORCE * 2.f * SQRT2);
pid vy_pid(40, 0.f, 0.9f, 0.f, CHASSIS_MAX_WHEEL_FORCE * 2.f * SQRT2);
pid rotate_pid(6, 0.f, 0.f, 0.f, CHASSIS_MAX_WHEEL_FORCE * 4.f * WHEEL_CENTER_DISTANCE);

pid follow_pid(6.f, 0.f, 0.f, 0.f, 6.f);

chassis_t chassis;
static uint16_t yaw_pos = 0x8000;

// declaration
void chassis_init();
void chassis_disable();
void chassis_safety_check();
void chassis_data_update();
void chassis_console();
void chassis_update(const float &vx, const float &vy, const float &rotate);
// task
[[noreturn]] void chassis_task(void *args) {
    chassis_init();

    bsp_can_set_callback(E_CAN_3, 0x24, [](bsp_can_e, uint32_t, const uint8_t *data, size_t len) {
        if (len != 8) return;
        yaw_pos = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    });
    uint8_t cnt = 0;

    while (true) {
        // 数据更新和离线检测
        chassis_data_update();
        chassis_safety_check();

        if (chassis.chassis_online && ++cnt == 10) {
            auto msg = chassis_tx();
            msg->robot_hp = 0;
            msg->game_state = 0;
            msg->shooter_heat = 0;
            msg->shooter_heat_limit = 0;
            msg->shooter_heat_ps = 0;
            chassis_tx.send();
            cnt = 0;
        }

        if (!chassis.chassis_online) {
            chassis_disable();
        } else {
            chassis_console();
            chassis_update(chassis.vx_cmd, chassis.vy_cmd, chassis.rotate_cmd);
        }
        // vofa::send(E_UART_1, motor_3.feedback.speed, motor_3.feedback.timestamp);
        // vofa::send(E_UART_1, chassis.rc.vx, chassis.rc.vy, static_cast<uint8_t>(chassis.chassis_mode), chassis.yaw_motor_angle, chassis_rx.timestamp);
        os::task::sleep(1);
    }
}

void chassis_init() {
    // motor init
    motor_1.init(), motor_2.init(), motor_3.init(), motor_4.init();
    // msg init
    chassis_rx.init(), chassis_tx.init();
}
void chassis_disable() {
    chassis.vx_cmd = 0, chassis.vy_cmd = 0; chassis.rotate_cmd = 0;
    motor_1.update(0), motor_2.update(0), motor_3.update(0), motor_4.update(0);
    vx_pid.clear(), vy_pid.clear(), rotate_pid.clear();
}
void chassis_safety_check() {
    chassis.chassis_online = bsp_time_get_ms() - chassis_rx.timestamp < 100;
}
void chassis_data_update() {
    auto msg = chassis_rx.state();
    chassis_rx();

    switch (msg.data.chassis_mode) {
        case CHASSIS_DISABLE: chassis.chassis_mode = CHASSIS_DISABLE; break;
        case CHASSIS_FOLLOW: chassis.chassis_mode = CHASSIS_FOLLOW; break;
        case CHASSIS_SPIN: chassis.chassis_mode = CHASSIS_SPIN; break;
        default: chassis.chassis_mode = CHASSIS_DISABLE; break;
    }
    chassis.rc.vx = static_cast<float>(msg.data.vx) / 220.f;
    chassis.rc.vy = static_cast<float>(msg.data.vy) / 220.f;
    chassis.rc.rotate = static_cast<float>(msg.data.rotate) / 110.f;

    chassis.yaw_rc_delta = msg.data.yaw_rc_delta;

    chassis.chassis_rotate_speed = (motor_1.feedback.speed + motor_2.feedback.speed + motor_3.feedback.speed + motor_4.feedback.speed)
            * WHEEL_RADIUS / (4.f * WHEEL_CENTER_DISTANCE);

    chassis.yaw_motor_angle = static_cast<float>(yaw_pos) * (2.f * 3.14159f / UINT16_MAX) - 3.14159f;
}
void chassis_console() {
    switch (chassis.chassis_mode) {
        case CHASSIS_DISABLE : {
            chassis.vx_cmd = 0, chassis.vy_cmd = 0; chassis.rotate_cmd = 0;
            motor_1.update(0), motor_2.update(0), motor_3.update(0), motor_4.update(0);
            vx_pid.clear(), vy_pid.clear(), rotate_pid.clear();

            break;
            }

        case CHASSIS_FOLLOW : {
            if (chassis.last_chassis_mode != CHASSIS_FOLLOW) {
                follow_pid.clear();
            }
            float relative_yaw = remainder(chassis.yaw_motor_angle, 2.f * fpi);
            float yaw_error = (relative_yaw < 0.1f) ? 0.f : static_cast<float>(remainder(chassis.yaw_rc_delta, 2.f * fpi));
            float follow_error = remainder(relative_yaw + yaw_error, 2.f * fpi);

            // 对齐车头或车尾，误差折到(-π/2, π/2]
            // while (follow_error > fpi / 2.f) follow_error -= fpi;
            // while (follow_error <= -fpi / 2.f) follow_error += fpi;

            chassis.vx_cmd = chassis.rc.vx * cos(relative_yaw) - chassis.rc.vy * sin(relative_yaw);
            chassis.vy_cmd = chassis.rc.vx * sin(relative_yaw) + chassis.rc.vy * cos(relative_yaw);
            chassis.rotate_cmd = follow_pid.update(follow_error, 0.f);

            break;
            }
        case CHASSIS_SPIN : {
            float relative_yaw = remainder(chassis.yaw_motor_angle, 2.f * fpi);

            float yaw_lead = relative_yaw - 0.02f * chassis.chassis_rotate_speed;

            chassis.vx_cmd = chassis.rc.vx * cos(yaw_lead) - chassis.rc.vy * sin(yaw_lead);
            chassis.vy_cmd = chassis.rc.vx * sin(yaw_lead) + chassis.rc.vy * cos(yaw_lead);
            chassis.rotate_cmd = chassis.rc.rotate;

            break;
            }
        case CHASSIS_SINGLE :
        default: break;
    }

    chassis.last_chassis_mode = chassis.chassis_mode;
}
void chassis_update(const float &vx, const float &vy, const float &rotate) {
    const float wheel_1_speed = motor_1.feedback.speed * WHEEL_RADIUS;
    const float wheel_2_speed = motor_2.feedback.speed * WHEEL_RADIUS;
    const float wheel_3_speed = motor_3.feedback.speed * WHEEL_RADIUS;
    const float wheel_4_speed = motor_4.feedback.speed * WHEEL_RADIUS;

    const float vx_feedback = (wheel_3_speed + wheel_4_speed - wheel_1_speed - wheel_2_speed) / (2.f * SQRT2);
    const float vy_feedback = (wheel_1_speed + wheel_4_speed - wheel_2_speed - wheel_3_speed) / (2.f * SQRT2);
    const float rotate_feedback = -(wheel_1_speed + wheel_2_speed + wheel_3_speed + wheel_4_speed)
                                  / (4.f * WHEEL_CENTER_DISTANCE);

    const float force_x = vx_pid.update(vx_feedback, vx);
    const float force_y = vy_pid.update(vy_feedback, vy);
    const float torque_z = rotate_pid.update(rotate_feedback, rotate);

    const float wheel_force_1 = (force_y - force_x) / (2.f * SQRT2) - torque_z / (4.f * WHEEL_CENTER_DISTANCE);
    const float wheel_force_2 = (-force_y - force_x) / (2.f * SQRT2) - torque_z / (4.f * WHEEL_CENTER_DISTANCE);
    const float wheel_force_3 = (-force_y + force_x) / (2.f * SQRT2) - torque_z / (4.f * WHEEL_CENTER_DISTANCE);
    const float wheel_force_4 = (force_y + force_x) / (2.f * SQRT2) - torque_z / (4.f * WHEEL_CENTER_DISTANCE);

    constexpr float current_scale = 16384.f / 20.f / CHASSIS_WHEEL_TORQUE_PER_AMP;
    motor_1.update(wheel_force_1 * WHEEL_RADIUS * current_scale);
    motor_2.update(wheel_force_2 * WHEEL_RADIUS * current_scale);
    motor_3.update(wheel_force_3 * WHEEL_RADIUS * current_scale);
    motor_4.update(wheel_force_4 * WHEEL_RADIUS * current_scale);
}
