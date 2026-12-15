/**
 * @file com_uart.c
 * @brief ESP32-S3 基于 UART0 的纯文本串口收发实现
 *
 * 说明: 固定使用 UART0（ESP32-S3 默认 TX=GPIO43 / RX=GPIO44，即 USB 串口日志口），
 *       115200 8N1、无硬件流控，缓冲 1024 字节，读写均为原始字符串，不做帧解析。
 *       提供初始化、发送字符串、格式化发送、按行读取四个接口；com_read_line()
 *       逐字节读取，遇 '\n'/'\r' 或单字节 100ms 超时即返回，返回实际字符数。
 *       注意: UART0 通常已被 ESP-IDF 日志/控制台占用，本库适合本地调试打印，
 *       不要与 stm32_link（UART1）、舵机（UART2）等业务串口混用。
 */

#include "com_uart.h"
#include "uart_config.h"     /* 串口统一配置: 日志 = UART0 */
#include "driver/uart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#define COM_UART_NUM    UART_LOG_NUM
#define BUF_SIZE        UART_CFG_RX_BUF
#define READ_TIMEOUT_MS 100

void com_uart_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = UART_LOG_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_param_config(COM_UART_NUM, &uart_cfg);
    uart_driver_install(COM_UART_NUM, BUF_SIZE, BUF_SIZE, 0, NULL, 0);
    uart_flush(COM_UART_NUM);
}

void com_send_str(const char *str)
{
    if (str == NULL) return;
    uart_write_bytes(COM_UART_NUM, str, strlen(str));
}

void com_send_printf(const char *fmt, ...)
{
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    com_send_str(buf);
}

int com_read_line(char *buf, int max_len)
{
    if (buf == NULL || max_len <= 1) return 0;

    int idx = 0;
    uint8_t ch;

    while (idx < max_len - 1)
    {
        int len = uart_read_bytes(COM_UART_NUM, &ch, 1, pdMS_TO_TICKS(READ_TIMEOUT_MS));
        if (len == 0) break;
        if (ch == '\n' || ch == '\r') break;
        buf[idx++] = ch;
    }

    buf[idx] = '\0';
    return idx;
}