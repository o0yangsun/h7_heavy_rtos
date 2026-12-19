#ifndef MOTOR_GUARD_H
#define MOTOR_GUARD_H

#include "dj_motor.h"

/* 接收中断只更新反馈和瞬态故障标记。保护计时、锁存与故障快照归 MotorTask。 */
void dj_guard_decode(dj_motor_type_e type, dj_motor_measure_t *m, const uint8_t data[8]);
void dj_guard_begin(dj_motor_object_t *motor, const dj_motor_measure_t *m, uint32_t now);
int16_t dj_guard_finish(dj_motor_object_t *motor, const dj_motor_measure_t *m,
                        int16_t request, uint32_t now);

/* 对同一批快照完成保护检查、控制回调与最终限幅。结果写入各电机 guard.final_cmd。 */
void dj_guard_step(dj_motor_object_t *motors, const dj_motor_measure_t *samples,
                   uint8_t count, uint32_t now);

#endif
