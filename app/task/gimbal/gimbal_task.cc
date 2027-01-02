//
// Created by JJ on 2026/10/31.
//
#include <algorithm>
#include "def.h"
#include "gimbal_task.h"
#include "vision/vision.h"
#include "SMC/slidingmodec.h"
#include "controller/pid.h"
#include "filter/lowpass_filter.h"
#include "utils/os.h"
#include "motor/dm.h"
#include "utils/msg.h"
#include "rc/dr16.h"
#include "utils/vofa.h"
#include "ins/ins.h"

constexpr float fpi = M_PI;
constexpr float SQRT2 = M_SQRT2;
constexpr float g = 9.80665f;

using namespace motor;
using namespace controller;
using namespace filter;
// DM 4340 位置速度模式
dm fold_pitch_motor("Fold", {.slave_id = 0x03,.master_id = 0x23,.port = E_CAN_2,.mode = dm::MIT,.p_max = 12.5f,.v_max = 30.0f,.t_max = 10.0f});
// DM 4310 MIT 模式
dm pitch_motor("pitch", {.slave_id = 0x05,.master_id = 0x25,.port = E_CAN_2,.mode = dm::MIT,.p_max = 12.5f,.v_max = 30.0f,.t_max = 10.0f});
// DM 4310 MIT 模式
dm yaw_motor("Yaw", {.slave_id = 0x04,.master_id = 0x24,.port = E_CAN_3,.mode = dm::MIT,.p_max = 3.14159f,.v_max = 30.0f,.t_max = 10.0f});

// 滑膜控制算法
smc YawSMC(30.f, 50.f, 0.001f, 21.f, 27.f, 7.f, 0.00030f, 0.f);

//PID
pid pitch_speed(0.7f, 0.015f, 0.0f, 1.5f, 6.0f);
pid pitch_angle(18.0, 0.0, 0.0, 0.0, 6.0);

low_pass_filter vision_yaw_filter{30.f, 1000.f};
low_pass_filter pitch_vel_filter{17.7f, 1000.f};

msg::can_sender<data_to_chassis, E_CAN_3, 0x311> gimbal_tx;
msg::can_receiver<data_to_gimbal, E_CAN_3, 0x322> gimbal_rx;

gimbal_t gimbal;
vision::state_t vision_rx{};

// float I = 0;
// float U = 0;
// float P = 0;
// uint32_t time = 0;

// declaration
void gimbal_init();
void gimbal_safety_check();
void gimbal_mode_set();
void gimbal_data_update();
void gimbal_console();
void gimbal_update();
// task
[[noreturn]] void gimbal_task(void *args) {
    vision::init();
    gimbal_init();

    // bsp_can_set_callback(E_CAN_3, 0x7FF, [](bsp_can_e device, uint32_t id, const uint8_t *data, size_t len) {
    //     // if (len != 8) return;
    //     memcpy(&I, &data[0], 4);
    //     memcpy(&U, &data[4], 4);
    //     time = bsp_time_get_ms();
    // });
    uint8_t cnt = 0;
    while (true) {
        // P = U * I;
        // 数据更新和离线检测
        gimbal_data_update();
        gimbal_safety_check();

        if (!gimbal.gimbal_online) {
            gimbal.last_gimbal_mode = GIMBAL_DISABLE;
            gimbal.yaw_torque = 0.f;
        } else {
            if (++cnt > 10) {
                data_to_chassis msg{};
                switch (gimbal.rc.s_l) {
                    case -1: msg.chassis_mode = CHASSIS_DISABLE; break;
                    case  0: msg.chassis_mode = CHASSIS_FOLLOW;  break;
                    case  1: msg.chassis_mode = CHASSIS_SPIN;    break;
                    default: msg.chassis_mode = CHASSIS_DISABLE; break;
                }
                msg.vx = gimbal.rc.rc_l[0];
                msg.vy = gimbal.rc.rc_l[1];
                msg.rotate = gimbal.rc.reserved;
                msg.yaw_rc_delta = -gimbal.yaw_rc_delta;
                gimbal_tx.send(msg);
                cnt = 0;
            }
            gimbal_mode_set();
            gimbal_console();
            gimbal_update();
        }

        vision::send(1, &ins::data()->q[0], gimbal.ins.yaw * fpi / 180.f, gimbal.ins.yaw_vel * fpi / 180.f, gimbal.ins.pitch * fpi / 180.f, gimbal.ins.pitch_vel * fpi / 180.f);

        // vofa::send(E_UART_1, I, U, P, time);
        // vofa::send(E_UART_1, ins::data()->yaw, ins::data()->roll, ins::data()->pitch, ins::data()->gyro[0], ins::data()->gyro[1], ins::data()->gyro[2]);
        // vofa::send(E_UART_1, vision::last_update_time(), vision::receive()->pitch_target,vision::receive()->yaw_target, vision_rx.timestamp, vision_rx.pkg.yaw_target, vision_rx.pkg.pitch_target);
        os::task::sleep(1);
    }
}

void gimbal_init() {
    // motor init
    fold_pitch_motor.init(), pitch_motor.init(), yaw_motor.init();
    // fold_pitch_motor.reset(), pitch_motor.reset(), yaw_motor.reset();
    // msg init
    gimbal_tx.init(), gimbal_rx.init();
    // variables init
    gimbal.yaw_target = ins::data()->yaw * 180.f / fpi;
    gimbal.yaw_current= ins::data()->yaw * 180.f / fpi;
    
    gimbal.gimbal_online = false;
}
void gimbal_safety_check() {
    gimbal.gimbal_online = bsp_time_get_ms() - gimbal.rc.timestamp < 200;

    if (!gimbal.gimbal_online) {
        fold_pitch_motor.disable(), pitch_motor.disable(), yaw_motor.disable();
    }
}
void gimbal_mode_set() {
    if (gimbal.rc.s_l != -1) {
        if (bsp_time_get_ms() - fold_pitch_motor.feedback.timestamp > 100 or bsp_time_get_ms() - pitch_motor.feedback.timestamp > 100) {
            // ReSharper disable once CppExpressionWithoutSideEffects
            fold_pitch_motor.enable(), pitch_motor.enable();
        }
        if (gimbal.rc.s_r == -1) gimbal.gimbal_mode = GIMBAL_FOLD;
        else if (gimbal.rc.s_r ==  0) gimbal.gimbal_mode = GIMBAL_UNFOLD;
        else if (gimbal.rc.s_r ==  1) gimbal.gimbal_mode = GIMBAL_AUTO_AIM;
    }
    else gimbal.gimbal_mode = GIMBAL_DISABLE;

    if (gimbal.last_gimbal_mode == GIMBAL_DISABLE && gimbal.gimbal_mode != GIMBAL_DISABLE) {
        fold_pitch_motor.enable(), pitch_motor.enable(), yaw_motor.enable();
    }
}
void gimbal_data_update() {
    gimbal.rc = rc::dr16::state();
    vision_rx = vision::state();

    gimbal.ins.pitch = ins::data()->pitch * 180.f / fpi;
    gimbal.ins.pitch_vel = ins::data()->gyro[1] * 180.f / fpi;

    gimbal.ins.yaw = ins::data()->yaw * 180.f / fpi;
    gimbal.ins.yaw_vel = ins::data()->gyro[2] * 180.f / fpi;
}
void gimbal_console() {
    gimbal.yaw_torque = 0.f;
    switch (gimbal.gimbal_mode) {
        case GIMBAL_DISABLE: {
            fold_pitch_motor.disable(), pitch_motor.disable(), yaw_motor.disable();
            gimbal.pitch_torque = 0.f, gimbal.yaw_torque = 0.f;
            break;
            }

        case GIMBAL_FOLD : {
            if (gimbal.last_gimbal_mode != GIMBAL_FOLD) {
                gimbal.yaw_target = gimbal.ins.yaw, gimbal.pitch_target = 0.f;
                pitch_speed.clear(), pitch_angle.clear();
            }
            //fold pitch
            gimbal.fold_motor_target_angle = FOLD_MOTOR_DOWN_LIMIT;
            // yaw
            gimbal.yaw_rc_delta = static_cast<float>(gimbal.rc.rc_r[0]) * 0.5f / 660.f;
            gimbal.yaw_target = remainder(gimbal.yaw_target - gimbal.yaw_rc_delta, 360.f);
            gimbal.yaw_torque = YawSMC.smc_update(gimbal.yaw_target, gimbal.ins.yaw, gimbal.ins.yaw_vel);
            // pitch
            gimbal.pitch_target = 0.f;
            float pitch_spd = pitch_angle.update(gimbal.ins.pitch * fpi / 180.f, 0.f) + fold_pitch_motor.feedback.vel;
            float pitch_feedforward = -GIMBAL_MASS * g * cosf((-gimbal.ins.pitch - 3.11f) * fpi / 180.f) * 0.039;
            gimbal.pitch_torque = pitch_feedforward + pitch_speed.update(pitch_motor.feedback.vel, pitch_spd);

            break;
        }
        case GIMBAL_UNFOLD : {
            if (gimbal.last_gimbal_mode != GIMBAL_UNFOLD) {
                gimbal.yaw_target = gimbal.ins.yaw, gimbal.pitch_target = 0.f;
                pitch_speed.clear(), pitch_angle.clear();
                pitch_vel_filter.clear();
            }
            //fold pitch
            gimbal.fold_motor_target_angle = FOLD_MOTOR_UP_LIMIT;
            // yaw
            gimbal.yaw_rc_delta = static_cast<float>(gimbal.rc.rc_r[0]) * 0.5f / 660.f;
            gimbal.yaw_target = remainder(gimbal.yaw_target - gimbal.yaw_rc_delta, 360.f);
            gimbal.yaw_torque = YawSMC.smc_update(gimbal.yaw_target, gimbal.ins.yaw, gimbal.ins.yaw_vel);
            // pitch
            float pitch_vel = -static_cast<float>(gimbal.rc.rc_r[1]) * 0.0064f; // rad/s
            gimbal.pitch_target += pitch_vel * 0.001f * 180.f / fpi;
            gimbal.pitch_target = std::clamp(gimbal.pitch_target, static_cast<float>(PITCH_MOTOR_UP_LIMIT * 180.f / fpi),
                                                                  static_cast<float>(PITCH_MOTOR_DOWN_LIMIT * 180.f / fpi));
            const float pitch_target = gimbal.pitch_target * fpi / 180.f;
            const float margin = pitch_vel > 0.f ? static_cast<float>(PITCH_MOTOR_DOWN_LIMIT) - pitch_target
                                                 : pitch_target - static_cast<float>(PITCH_MOTOR_UP_LIMIT);
            pitch_vel *= std::clamp(margin / 0.08f, 0.f, 1.f);
            const float pitch_spd =std::clamp(pitch_angle.update(gimbal.ins.pitch * fpi / 180.f, pitch_target) + pitch_vel_filter.update(0.92f * pitch_vel), -6.f, 6.f);
            const float pitch_output = pitch_speed.update(gimbal.ins.pitch_vel * fpi / 180.f, pitch_spd);
            float pitch_feedforward = -GIMBAL_MASS * g * cosf((-gimbal.ins.pitch - 3.11f) * fpi / 180.f) * 0.037;
            gimbal.pitch_torque = pitch_feedforward + pitch_output;

            vofa::send(E_UART_1, gimbal.pitch_target, gimbal.ins.pitch, gimbal.pitch_target - gimbal.ins.pitch,
                pitch_feedforward, pitch_output, gimbal.pitch_torque, pitch_motor.feedback.torque, gimbal.ins.pitch_vel);

            break;
        }
        case GIMBAL_AUTO_AIM : {
            if (gimbal.last_gimbal_mode != GIMBAL_AUTO_AIM) {
                gimbal.yaw_target = gimbal.ins.yaw, gimbal.pitch_target = gimbal.ins.pitch;
                pitch_speed.clear(), pitch_angle.clear();
                pitch_vel_filter.clear();
            }
            //fold pitch
            gimbal.fold_motor_target_angle = FOLD_MOTOR_UP_LIMIT;
            // yaw
            const float yaw = vision_yaw_filter.update(vision_rx.pkg.yaw_target);
            gimbal.yaw_target = remainder(yaw * 180.f / fpi, 360.f);
            gimbal.yaw_torque = YawSMC.smc_update(gimbal.yaw_target, gimbal.ins.yaw, gimbal.ins.yaw_vel);
            // pitch
            gimbal.pitch_target = vision_rx.pkg.pitch_target * 180.f / fpi;
            gimbal.pitch_target = std::clamp(gimbal.pitch_target,static_cast<float>(PITCH_MOTOR_UP_LIMIT * 180.f / fpi),
                                                                     static_cast<float>(PITCH_MOTOR_DOWN_LIMIT * 180.f / fpi));
            const float pitch_target = gimbal.pitch_target * fpi / 180.f;
            float pitch_vel = vision_rx.pkg.pitch_vel; // rad/s
            const float margin = pitch_vel > 0.f ? static_cast<float>(PITCH_MOTOR_DOWN_LIMIT) - pitch_target
                                                 : pitch_target - static_cast<float>(PITCH_MOTOR_UP_LIMIT);
            pitch_vel *= std::clamp(margin / 0.08f, 0.f, 1.f);
            const float pitch_spd = std::clamp(pitch_angle.update(gimbal.ins.pitch * fpi / 180.f, pitch_target)
                + pitch_vel_filter.update(0.92f * pitch_vel), -6.f, 6.f);
            const float pitch_output = pitch_speed.update(gimbal.ins.pitch_vel * fpi / 180.f, pitch_spd);
            float pitch_feedforward = -GIMBAL_MASS * g * cosf((-gimbal.ins.pitch - 3.11f) * fpi / 180.f) * 0.037;

            gimbal.pitch_torque = pitch_feedforward + pitch_output;

            vofa::send(E_UART_1, vision_rx.pkg.mode, gimbal.pitch_target, gimbal.ins.pitch, gimbal.yaw_target, gimbal.ins.yaw, vision_rx.timestamp, bsp_time_get_ms());

            // vision 掉线保护
            // if (bsp_time_get_ms() - vision_timestamp > 100) {
            //     gimbal.yaw_torque = 0.f;
            //     gimbal.pitch_torque = 0.f;
            // }

            break;
            }

        default: break;
    }

    gimbal.last_gimbal_mode = gimbal.gimbal_mode;
}

void gimbal_update() {
     fold_pitch_motor.control(gimbal.fold_motor_target_angle, 0, 80, 10, 0);
     pitch_motor.control(0.f, 0.f, 0.f, 0.f, gimbal.pitch_torque);
     yaw_motor.control(0.f, 0.f, 0.f, 0.f, gimbal.yaw_torque);
}
