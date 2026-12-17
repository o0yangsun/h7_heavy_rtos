/**
  ******************************************************************************
  * @file    log_uart.c
  * @brief   UART7 DMA 异步诊断日志
  ******************************************************************************
  */

#include "log_uart.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define LOG_QUEUE_DEPTH  12U

typedef struct
{
    uint8_t data[LOG_BUF_SIZE];
    uint16_t len;
} log_slot_t;

static log_slot_t s_queue[LOG_QUEUE_DEPTH];
static volatile uint8_t s_head;
static volatile uint8_t s_tail;
static volatile uint8_t s_count;
static volatile uint8_t s_active;
static volatile uint8_t s_log_ready;
static volatile uint32_t s_dropped;

static void log_kick_locked(void)
{
    if ((s_active == 0U) && (s_count != 0U) &&
        (HAL_UART_GetState(&huart7) == HAL_UART_STATE_READY))
    {
        if (HAL_UART_Transmit_DMA(&huart7, s_queue[s_head].data,
                                  s_queue[s_head].len) == HAL_OK)
        {
            s_active = 1U;
        }
    }
}

void log_uart_init(void)
{
    s_head = 0U;
    s_tail = 0U;
    s_count = 0U;
    s_active = 0U;
    s_dropped = 0U;
    s_log_ready = 1U;
}

/* 仅供启动阶段 printf 使用；任务中统一调用 log_printf。 */
int __io_putchar(int ch)
{
    uint8_t byte = (uint8_t)ch;

    if (s_log_ready != 0U)
    {
        (void)HAL_UART_Transmit(&huart7, &byte, 1U, 5U);
    }
    return ch;
}

void log_printf(const char *fmt, ...)
{
    char local[LOG_BUF_SIZE];
    va_list ap;
    int len;

    if ((fmt == NULL) || (s_log_ready == 0U))
    {
        return;
    }

    va_start(ap, fmt);
    len = vsnprintf(local, sizeof(local), fmt, ap);
    va_end(ap);

    if (len <= 0)
    {
        return;
    }
    if (len >= (int)sizeof(local))
    {
        len = (int)sizeof(local) - 1;
    }

    taskENTER_CRITICAL();
    if (s_count < LOG_QUEUE_DEPTH)
    {
        memcpy(s_queue[s_tail].data, local, (size_t)len);
        s_queue[s_tail].len = (uint16_t)len;
        s_tail = (uint8_t)((s_tail + 1U) % LOG_QUEUE_DEPTH);
        s_count++;
        log_kick_locked();
    }
    else
    {
        s_dropped++;
    }
    taskEXIT_CRITICAL();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((huart == &huart7) && (s_active != 0U))
    {
        s_active = 0U;
        s_head = (uint8_t)((s_head + 1U) % LOG_QUEUE_DEPTH);
        s_count--;
        log_kick_locked();
    }
}

uint32_t log_uart_dropped_count(void)
{
    return s_dropped;
}
