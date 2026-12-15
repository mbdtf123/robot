/**
 * @file enc_link_uart.h
 * @brief ESP32-S3 端 —— 接收 STM32F103C8T6 上报的编码器帧
 *
 * 用法（在 FOC 初始化后、每 1 ms 控制周期内）:
 *
 *      enc_uart_init(UART_NUM_1, 11, 10, 115200);   // TX=11, RX=10
 *      ...
 *      每周期: enc_uart_poll();                     // 收帧并解析
 *              enc_uart_get_raw(id, &raw);          // 取最新两路角度
 *
 * 设计要点:
 *   - 非阻塞: uart_read_bytes 超时设 0, 不会拖慢 FOC 控制环
 *   - 帧同步: 9 字节滑动窗口 + 帧头 + CRC8 校验, 坏帧自动丢弃并计数
 *   - 容错: 未收到有效帧前 get_raw 返回 false, 上层按"读取失败"处理
 *           (沿用 esp_hw_link 原有的"保持上一角度"策略, 不会突然跳变)
 */

#ifndef ENC_LINK_UART_H_
#define ENC_LINK_UART_H_

#include <stdbool.h>
#include <stdint.h>

#include "enc_link_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 UART 并安装驱动
 * @param uart_num UART 外设编号 (ESP32-S3 推荐 UART_NUM_1)
 * @param tx_gpio  TX 引脚 (接 STM32 的 PA10, 当前可选)
 * @param rx_gpio  RX 引脚 (接 STM32 的 PA9, 必须)
 * @param baud     波特率, 必须与 STM32 一致 (默认 115200)
 * @return true 成功
 */
bool enc_uart_init(int uart_num, int tx_gpio, int rx_gpio, int baud);

/**
 * @brief 非阻塞读取并解析帧, 建议每 1 ms 调一次
 */
void enc_uart_poll(void);

/**
 * @brief 取最新一次有效帧里的原始角度
 * @param id  0 = 编码器 A, 1 = 编码器 B
 * @param raw 输出 0..4095
 * @return false 表示尚无有效帧 / 该路读取失败(raw 为 0xFFFF)
 */
bool enc_uart_get_raw(int id, uint16_t *raw);

/** @brief 最近一帧的 flags (见 ENC_LINK_FLAG_*) */
uint8_t enc_uart_get_flags(void);

/** @brief 最近一帧的序号 (用于统计丢帧) */
uint8_t enc_uart_get_seq(void);

/** @brief 累计收到的好帧数 */
uint32_t enc_uart_frame_count(void);

/** @brief 累计 CRC 错误帧数 */
uint32_t enc_uart_crc_error_count(void);

/** @brief 最后一帧的时间戳 (esp_timer 微秒), 0 表示还没收到过 */
int64_t enc_uart_last_rx_us(void);

#ifdef __cplusplus
}
#endif

#endif /* ENC_LINK_UART_H_ */
