//
// Created by JJ on 2026/10/31.
//
#pragma once
#include <cstdint>

enum chassis_mode_e : uint8_t {
    CHASSIS_DISABLE,
    CHASSIS_FOLLOW,
    CHASSIS_SINGLE,
    CHASSIS_SPIN
};

struct data_to_chassis {
    uint8_t chassis_mode;
    int16_t vx, vy, rotate;
    float yaw_rc_delta;
} __attribute__((packed));

struct data_to_gimbal {
    uint16_t robot_hp;          // 血量
    uint8_t game_state;         //
    uint16_t shooter_heat;
    uint16_t shooter_heat_limit;
    uint16_t shooter_heat_ps;
} __attribute__((packed));
