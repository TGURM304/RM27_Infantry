//
// Created by JJ on 2026/11/14.
//
#pragma once
#include "stdint.h"
#include "def.h"

#define WHEEL_RADIUS 0.07615f                      // 轮子半径
#define WHEEL_CENTER_DISTANCE 0.258f               // 轮子距底盘中心的距离
#define CHASSIS_WHEEL_TORQUE_PER_AMP 0.24628237f  // M3508 减速箱输出扭矩系数，N·m/A
#define CHASSIS_MAX_WHEEL_FORCE 64.683486f        // 按 C620 20 A 限值和轮半径估算的单轮牵引力上限，N
#define CHASSIS_WHEEL_FRICTION_SPEED 2.f          // 库仑摩擦补偿的线性过渡轮速，rad/s

typedef struct {
    struct {
        float vx;       // 遥控器前后平移指令，坐标变换前，m/s
        float vy;       // 遥控器左右平移指令，坐标变换前，m/s
        float rotate;   // rad/s
    }rc;

    bool chassis_online;
    chassis_mode_e chassis_mode;
    chassis_mode_e last_chassis_mode;

    float yaw_rc_delta;

    float vx_cmd;      // 控制指令 vx
    float vy_cmd;      // 控制指令 vy
    float rotate_cmd;  // 控制指令 rotate

    float ins_yaw_target;    // 云台方位目标值
    float ins_yaw_current;   // 云台当前方位
    float yaw_motor_angle;   // 云台电机角度

    float chassis_rotate_speed;
}chassis_t;

extern chassis_t chassis;
