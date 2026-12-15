/**
 * @file com_uart.h
 * @brief ESP32-S3 纯文本串口（UART0）的收发接口声明
 *
 * 说明: 与 com_uart.c 配套，仅声明初始化与收发 4 个函数，无协议帧、无编码器解析。
 *       串口号（UART0）与 115200 8N1 参数写死在 .c 内，调用方无法通过本接口改串口。
 *       注意: UART0 默认 TX=GPIO43 / RX=GPIO44，多为 USB 日志口，故本库只宜作调试输出；
 *       需要与 STM32 或编码器通信时请用 stm32_link / enc_link_uart，不要共用同一 UART。
 */

#ifndef COM_UART_H
#define COM_UART_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void com_uart_init(void);
void com_send_str(const char *str);
void com_send_printf(const char *fmt, ...);
int com_read_line(char *buf, int max_len);

#ifdef __cplusplus
}
#endif

#endif