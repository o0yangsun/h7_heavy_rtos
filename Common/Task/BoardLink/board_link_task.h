/**
  ******************************************************************************
  * @file    board_link_task.h
  * @brief   板间链路线程：按角色周期收发与诊断
  *
  *   上板 1 kHz 下发 0x300，50 Hz 发云台姿态，10 Hz 发握手；
  *   下板 1 kHz 发 0x310，并发送功率、裁判、错误、姿态四条慢速帧。
  ******************************************************************************
  */

#ifndef BOARD_LINK_TASK_H
#define BOARD_LINK_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/** 线程入口 */
void StartBoardLinkTask(void const *argument);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_LINK_TASK_H */
