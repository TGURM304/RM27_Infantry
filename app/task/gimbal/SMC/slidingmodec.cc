#include"slidingmodec.h"

float smc::smc_update(float angle_target, float angle_now, float angle_vel,
                      float target_dot, float target_ddot)
{
    angle = angle_now;
    target = angle_target;
    ang_vel = angle_vel;
    error = remainderf(angle - target, 360.f);
    const float error_dot = ang_vel - target_dot;

    if (fabsf(error) < error_eps && target_dot == 0.f && target_ddot == 0.f) {
        output = 0.f;
        return output;
    }

    if (fabsf(error) < 1.f) {
        s = error_dot + C * error;
        output = J * (target_ddot - C * error_dot - epsilon * Sat(s) - K * s);
    } else {
        const float qp = q / p;
        const float e_qp = copysignf(powf(fabsf(error), qp), error);
        s = error_dot + C * e_qp; //smc surface
        ds = -epsilon * Sat(s) - K * s;
        output = J * (target_ddot + ds - C * qp * error_dot * e_qp / error);
    }

    if (output > u_max)
        output = u_max;
    if (output < -u_max)
        output = -u_max;

    return output;
}
