//
// Created by JJ on 2026/11/27.
//

#include "vision.h"

#include <algorithm>

#include "bsp/sys.h"
#include "bsp/time.h"
#include "bsp/uart.h"
#include "utils/crc.h"

using namespace std;
using namespace vision;
using namespace crc16;

PcToGimbal rx_pkg;

uint32_t last_update_time_ms = 0;

void vision::vision_callback(bsp_uart_e device, const uint8_t *data, size_t len) {
    if(len < sizeof rx_pkg) return;
    if(crc16::verify(data, sizeof rx_pkg)) {
        std::copy_n(data, sizeof rx_pkg, reinterpret_cast <uint8_t *> (&rx_pkg));
        last_update_time_ms = bsp_time_get_ms_isr();
    }

}

void vision::init() {
    bsp_uart_set_baudrate(E_UART_10, 1000000);
    bsp_uart_set_callback(E_UART_10, vision::vision_callback);
}
void vision::send(uint8_t mode, const float *q, float yaw, float yaw_vel, float pitch, float pitch_vel) {
    GimbalToPc pkg = {};
    pkg.mode = mode;
    for (int i = 0; i < 4; i++) {
        pkg.q[i] = q[i];
    }
    pkg.yaw = yaw;
    pkg.yaw_vel = yaw_vel;
    pkg.pitch = pitch;
    pkg.pitch_vel = pitch_vel;

    crc16::append(pkg);

    bsp_uart_send(E_UART_10, reinterpret_cast<uint8_t *>(&pkg), sizeof(pkg));
}

vision::state_t vision::state() {
    const unsigned long critical = bsp_sys_enter_critical();
    const state_t copy {
        .pkg = rx_pkg,
        .timestamp = last_update_time_ms,
    };
    bsp_sys_exit_critical(critical);
    return copy;
}

vision::PcToGimbal *vision::receive() {
    return &rx_pkg;
}

uint32_t vision::last_update_time() {
    return last_update_time_ms;
}
