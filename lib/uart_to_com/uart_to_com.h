/**
 * @file uart_to_com.h
 * @brief ESP32-S3 双 UART 透传桥的引脚/参数配置与接口声明
 *
 * 说明: 集中定义桥接用两路串口：UART1 TX=GPIO17 / RX=GPIO16（接 USB 转串口），
 *       UART2 TX=GPIO12 / RX=GPIO13（接总线舵机等外设），统一 115200、缓冲 256 字节。
 *       并声明 uart_to_com_start_bridge() 及两个可被外部复用的转发任务函数。
 *       注意: UART2 引脚以宏定义(TX:12 / RX:13)为准，@note 中的旧引脚说明已同步更新；
 *       工程规划的另一套分配是 UART0(43/44) 日志、UART1(11/10) STM32、UART2(12/13) 舵机，UART1 引脚需按实际接线核对。
 */

#ifndef UART_TO_COM_H
#define UART_TO_COM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "driver/uart.h" // 包含相关类型定义，如 uart_port_t
#include "uart_config.h" // ★ 串口分配唯一来源, 本文件不再写死引脚

// ==================== 硬件引脚配置 ====================
// 定义UART1的TXD (发送) 和 RXD (接收) 引脚
// 此串口通常连接至电脑的USB转串口芯片
#define UART_TO_COM_UART1_TXD  (UART_BRIDGE_TX_GPIO)  
#define UART_TO_COM_UART1_RXD  (UART_BRIDGE_RX_GPIO)  

// 定义UART2的TXD (发送) 和 RXD (接收) 引脚
// 此串口通常连接至总线舵机或其他外设
// ★ 2026-12-15 改: 11/12 -> 12/13。
//   原因: GPIO11 已被 ESP32<->STM32 通信的 UART1 TX 占用, 不能再用作舵机 TX。
//   现 ESP32 串口分配(三路互不冲突):
//     UART0 (43/44)  = 系统日志
//     UART1 (11/10)  = 与 STM32 通信
//     UART2 (12/13)  = 总线舵机
#define UART_TO_COM_UART2_TXD  (UART_SERVO_TX_GPIO)  
#define UART_TO_COM_UART2_RXD  (UART_SERVO_RX_GPIO)  

// ==================== UART参数配置 ====================
#define UART_TO_COM_BAUD_RATE  (UART_BRIDGE_BAUD)          
#define UART_TO_COM_BUF_SIZE  (UART_CFG_RX_BUF)             

/**
 * @brief 启动UART透传桥接功能
 * 
 * 该函数会初始化UART1和UART2，并创建两个FreeRTOS任务，
 * 实现两个串口之间的双向透明数据传输。
 * 
 * @note 此函数会永久占用UART1(TX:17, RX:16) 和 UART2(TX:12, RX:13)。
 *       波特率为115200。
 */
void uart_to_com_start_bridge(void);

/**
 * @brief FreeRTOS任务：处理UART1到UART2的数据转发
 * 
 * 该任务会持续检查UART1的接收缓冲区，一旦发现数据，
 * 立即将其读取并写入UART2的发送缓冲区，实现U1->U2的数据透传。
 * 
 * 此函数可在库外被调用，以便用户创建自定义的任务。
 * 
 * @param pvParameters 任务参数，此任务未使用，传入NULL
 */
void task_process_uart1_to_uart2(void *pvParameters);

/**
 * @brief FreeRTOS任务：处理UART2到UART1的数据转发
 * 
 * 该任务会持续检查UART2的接收缓冲区，一旦发现数据，
 * 立即将其读取并写入UART1的发送缓冲区，实现U2->U1的数据透传。
 * 
 * 此函数可在库外被调用，以便用户创建自定义的任务。
 * 
 * @param pvParameters 任务参数，此任务未使用，传入NULL
 */
void task_process_uart2_to_uart1(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif // UART_TO_COM_H