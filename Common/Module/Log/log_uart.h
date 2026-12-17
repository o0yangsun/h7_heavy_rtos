/**
  ******************************************************************************
  * @file    log_uart.h
  * @brief   printf 重定向到 UART7（PE8，仅发送，115200）
  *
  * syscalls.c 的 _write() 调用 __io_putchar()，本模块提供其实现。
  * log_printf 通过 DMA 队列异步发送，不阻塞调用任务；__io_putchar 只用于启动阶段。
  ******************************************************************************
  */

#ifndef __LOG_UART_H__
#define __LOG_UART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define LOG_BUF_SIZE            160U    /**< 单行格式化缓冲 */

/**
 * @brief 绑定 printf 到 UART7
 * @note  必须在 MX_UART7_Init() 之后调用（main 的 USER CODE 2 里）
 */
void log_uart_init(void);

/**
 * @brief 多任务安全的格式化输出（DMA 队列异步发送，队列满时丢行）
 */
void log_printf(const char *fmt, ...);

/** 返回因发送队列满而丢弃的日志行数 */
uint32_t log_uart_dropped_count(void);

#ifdef __cplusplus
}
#endif

#endif /* __LOG_UART_H__ */
