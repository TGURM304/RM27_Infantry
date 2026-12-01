//
// Created by JJ on 2026/10/31.
//
#pragma once
#include <cstdint>

struct data_to_chassis {
    int8_t s_l;
    bool gimbal_online;
    int16_t vx, vy, rotate;
    float yaw_motor_angle;

    float yaw_rc_delta;
} __attribute__((packed));

struct data_to_gimbal {
    uint16_t robot_hp;          // 血量
    uint8_t game_state;         //
    uint16_t shooter_heat;
    uint16_t shooter_heat_limit;
    uint16_t shooter_heat_ps;
} __attribute__((packed));