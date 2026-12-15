/**
  ******************************************************************************
  * @file    referee_task.c
  * @brief   裁判线程：周期汇总裁判数据并打印，10 ms 周期
  *
  *   协议解析在 referee_system 模块，由 UsartTask 的 DMA 空闲回调驱动，本线程不参与收包。
  ******************************************************************************
  */

#include "referee_task.h"
#include "task_common.h"
#include "log_uart.h"
#include "robot.h"
#include "robot_config.h"
#include "referee_system.h"
#include "cmsis_os.h"
#include "main.h"

static task_stat_t s_stat;

void StartRefereeTask(void const *argument)
{
    (void)argument;

    task_stat_init(&s_stat, REFEREE_PERIOD_MS);

#if ENABLE_REFEREE
    log_printf("[REF] up, USART1 115200, 8N1\r\n");
#else
    log_printf("[REF] disabled by ENABLE_REFEREE\r\n");
#endif

    for (;;)
    {
        uint32_t now = HAL_GetTick();

        task_stat_begin(&s_stat, now);

        task_stat_end(&s_stat, HAL_GetTick());
        osDelay(REFEREE_PERIOD_MS);
    }
}
