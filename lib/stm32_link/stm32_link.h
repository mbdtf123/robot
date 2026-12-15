/**
 * @file stm32_link.h
 * @brief ESP32-S3 端 —— 与 STM32 的 UART 文本收发（简单双向消息通道）
 *
 * 用途: 和 STM32 互发普通文本消息（不是编码器帧），用于链路测试。
 *       如果需要编码器数据，请用 lib/enc_link_uart（固定 9 字节帧协议），两者不要同时初始化同一个 UART。
 *
 * 接线（115200 8N1，共地）:
 *   STM32 PA9 (TX)  ->  ESP32 GPIO10 (RX)
 *   STM32 PA10(RX)  <-  ESP32 GPIO11 (TX)
 *   STM32 PA2 (TX)  ->  电脑 USB-TTL（由 STM32 侧负责，ESP32 不参与）
 *   电脑 USB-TTL  ->  STM32 PA3 (RX)
 */

#ifndef STM32_LINK_H
#define STM32_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 UART（建议 UART_NUM_1 + GPIO11/GPIO10）
 */
bool stm32_link_init(int uart_num, int tx_gpio, int rx_gpio, int baud);

/**
 * @brief 发送一段文本（自动长度），返回实际写入字节数，<0 失败
 */
int stm32_link_send(const char *text);

/**
 * @brief 非阻塞接收，返回读到的字节数（0 表示没有数据）
 */
int stm32_link_recv(char *buf, int max_len);

#ifdef __cplusplus
}
#endif

#endif /* STM32_LINK_H */