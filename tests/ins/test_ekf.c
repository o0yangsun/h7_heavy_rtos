/* Native test for QuaternionEKF yaw integration decoupled from gravity updates. */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "../../Common/Algorithm/QuaternionEKF/quaternion_ekf.c"

#define DEG2RAD 0.017453292519943295f
#define RAD2DEG 57.29577951308232f

static void run_case(float yaw_deg, float pitch_deg, float roll_deg,
                     float gz_rad_s, float *yaw_end_deg, float *pitch_end_deg,
                     float *roll_end_deg)
{
    float cy = cosf(yaw_deg * DEG2RAD * 0.5f);
    float sy = sinf(yaw_deg * DEG2RAD * 0.5f);
    float cp = cosf(pitch_deg * DEG2RAD * 0.5f);
    float sp = sinf(pitch_deg * DEG2RAD * 0.5f);
    float cr = cosf(roll_deg * DEG2RAD * 0.5f);
    float sr = sinf(roll_deg * DEG2RAD * 0.5f);
    float q0 = cr * cp * cy + sr * sp * sy;
    float q1 = sr * cp * cy - cr * sp * sy;
    float q2 = cr * sp * cy + sr * cp * sy;
    float q3 = cr * cp * sy - sr * sp * cy;
    float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    float gyro[3] = {0.0f, 0.0f, gz_rad_s};
    float accel[3];
    quat_ekf_out_t est;
    int i;

    q0 /= qn;
    q1 /= qn;
    q2 /= qn;
    q3 /= qn;

    accel[0] = 2.0f * (q1 * q3 - q0 * q2) * 9.8f;
    accel[1] = 2.0f * (q0 * q1 + q2 * q3) * 9.8f;
    accel[2] = (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * 9.8f;

    quat_ekf_init(q0, q1, q2, q3, 10.0f, 0.1f, 1000000.0f, 1.0f, 0.0f);

    for (i = 0; i < 20000; i++)
    {
        quat_ekf_update(gyro, accel, 0.001f);
    }

    quat_ekf_get(&est);
    *yaw_end_deg   = est.yaw * RAD2DEG;
    *pitch_end_deg = est.pitch * RAD2DEG;
    *roll_end_deg  = est.roll * RAD2DEG;
}

int main(void)
{
    float yaw;
    float pitch;
    float roll;

    /* 大航向角下静止 20 s，重力更新不得改变 yaw */
    run_case(-124.0f, 0.0f, 0.0f, 0.0f, &yaw, &pitch, &roll);
    assert(fabsf(yaw - (-124.0f)) < 0.05f);
    assert(fabsf(pitch) < 0.05f);
    assert(fabsf(roll) < 0.05f);

    /* 同一航向角下注入已知 yaw 角速度，20 s 后角度误差小于 0.1° */
    run_case(-124.0f, 0.0f, 0.0f, -0.0014f, &yaw, &pitch, &roll);
    {
        float expect = -124.0f + (-0.0014f) * RAD2DEG * 20.0f;

        assert(fabsf(yaw - expect) < 0.1f);
        assert(fabsf(pitch) < 0.05f);
        assert(fabsf(roll) < 0.05f);
    }

    /* 带姿态倾角时静止保持，yaw 不得被重力修正带偏 */
    run_case(-123.9f, 14.49f, -1.56f, 0.0f, &yaw, &pitch, &roll);
    assert(fabsf(yaw - (-123.9f)) < 0.1f);

    printf("PASS: QuaternionEKF yaw hold and gyro integration\n");
    return 0;
}
