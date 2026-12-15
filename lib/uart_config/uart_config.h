/**
 * @file uart_config.h
 * @brief ESP32-S3 串口集中配置 —— 全工程所有串口分配的唯一权威来源
 *
 * 三路 UART 分工（互不冲突，可同时运行）:
 *   UART0  = 系统日志 console          TX=GPIO43 / RX=GPIO44
 *   UART1  = 与 STM32F103C8T6 通信     TX=GPIO11 / RX=GPIO10
 *   UART2  = 总线舵机                  TX=GPIO12 / RX=GPIO13
 *
 * 使用约定:
 *   1. 任何库/源码需要串口号、引脚、波特率，只 include 本文件，不要再写死数字
 *   2. 同一个 UART 外设只能安装一次驱动:
 *        UART0 由 ESP-IDF 日志系统使用；UART1 归 stm32_link / enc_link_uart；
 *        UART2 归 duoji_control（舵机）；三者互不重叠
 *   3. 透传调试桥 uart_to_com 的"电脑口"在原设计里占 UART1(17/16)，
 *      与 STM32 通信冲突、且 17/16 是电机 1 PWM 引脚，正式架构不启用，
 *      仅临时调试舵机厂商软件时按 UART_BRIDGE_* 接线（与 STM32/电机互斥）
 *
 * 修改此文件即同时改变所有库的串口分配，改完必须重新编译两端验证。
 */

#ifndef UART_CONFIG_H
#define UART_CONFIG_H

/* UART_NUM_0 / 1 / 2 等常量来自 ESP-IDF 驱动头文件 */
#include "driver/uart.h"

/* ==================== 通用参数 ==================== */
#define UART_CFG_BAUD               115200
#define UART_CFG_RX_BUF             1024
#define UART_CFG_TX_BUF             1024

/* ==================== UART0: 系统日志 ==================== */
#define UART_LOG_NUM                UART_NUM_0
#define UART_LOG_TX_GPIO            43
#define UART_LOG_RX_GPIO            44
#define UART_LOG_BAUD               115200

/* ==================== UART1: STM32 通信 ==================== */
#define UART_STM32_NUM              UART_NUM_1
#define UART_STM32_TX_GPIO          11      /* ESP32 TX -> STM32 PA10 */
#define UART_STM32_RX_GPIO          10      /* ESP32 RX <- STM32 PA9  */
#define UART_STM32_BAUD             115200  /* 必须与 STM32 端一致 */

/* ==================== UART2: 总线舵机 ==================== */
#define UART_SERVO_NUM              UART_NUM_2
#define UART_SERVO_TX_GPIO          12
#define UART_SERVO_RX_GPIO          13
#define UART_SERVO_BAUD             115200  /* 按舵机型号可改（STS 常见 1M） */

/* ==================== 可选: 透传调试桥的电脑口 ====================
 * 仅供临时调试舵机厂商 PC 软件时使用（电脑 USB-TTL 接这两根）。
 * ⚠️ 会占用 UART1（与 STM32 通信冲突），且 GPIO17/16 是电机 1 的 PWM 引脚，
 *    因此正式运行时**不要调用** uart_to_com_start_bridge()。
 */
#define UART_BRIDGE_NUM             UART_NUM_1
#define UART_BRIDGE_TX_GPIO         17      /* 与 MOTOR_PHASE_B_GPIO_1 冲突 */
#define UART_BRIDGE_RX_GPIO         16      /* 与 MOTOR_PHASE_A_GPIO_1 冲突 */
#define UART_BRIDGE_BAUD            115200

#endif /* UART_CONFIG_H */
