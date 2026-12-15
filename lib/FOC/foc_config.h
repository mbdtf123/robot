/**
 * @file foc_config.h
 * @brief FOC 集中配置：双电机/编码器引脚、电机参数与 PID 增益
 *
 * 说明: 纯宏定义，无函数与代码，供 esp_hw_link.c 等模块统一取值，改这里即可换引脚或调参数。
 *       引脚: 0 号电机 A/B/C = GPIO 4/5/6，编码器 SDA/SCL = GPIO 7/15；1 号电机 A/B/C = GPIO 16/17/18，
 *       编码器 SDA/SCL = GPIO 8/3；两片 AS5600 地址均为 0x36，靠各自的 I2C 总线区分。
 *       参数: 母线 VBUS 12V，极对数 POLAR_PAIRS 7，PWM 20kHz，启用 SVPWM 中点注入，编码器分辨率 4096。
 *       PID: 速度环 SPEED_KP/KI/KD = 0.8/0.5/0.001（输出限幅 4V），位置环 ANGLE_*（限幅 10V），
 *       均带积分分离带抗饱和；ELEC_ANGLE_OFFSET = 1.55881 rad 为电角度零位校准，改机械装配后须重标。
 *       ENC_SOURCE_UART = 1 时改用 STM32 经 UART 转发两路角度（GPIO10 收，115200，必须共地）。
 */

#ifndef FOC_CONFIG_H_
#define FOC_CONFIG_H_

#include "uart_config.h"   /* 串口统一配置: STM32 通信口 = UART1/GPIO11/GPIO10 */

// ======== 核心电机参数 ========
#define VBUS                12.0f    // 母线电压 (V)
#define POLAR_PAIRS         7        // 极对数
#define CALI_TORQUE         1.0f

// ======== 硬件引脚定义,这里增加到两个电机。 ========
//0号电机及编码器
#define MOTOR_PHASE_A_GPIO_0    4  //in1
#define MOTOR_PHASE_B_GPIO_0    5  //in2
#define MOTOR_PHASE_C_GPIO_0    6  //in3

#define ENCODER_I2C_SDA_GPIO_0  7
#define ENCODER_I2C_SCL_GPIO_0  15

#define AS5600_I2C_ADDR_0      0x36

//1号电机及编码器
#define MOTOR_PHASE_A_GPIO_1    16
#define MOTOR_PHASE_B_GPIO_1    17
#define MOTOR_PHASE_C_GPIO_1    18
#define ENCODER_I2C_SDA_GPIO_1  8
#define ENCODER_I2C_SCL_GPIO_1  3
#define AS5600_I2C_ADDR_1      0x36

#define ANGLE_RESOLUTION     4096.0f

// ======== 控制频率 ========
#define USE_SVPWM           1        // 启用SVPWM (中点注入法, 比SPWM提高15.47%利用率)
#define PWM_FREQUENCY_HZ     20000
#define FOC_LOOP_FREQ       10000
#define PID_LOOP_FREQ       1000
#define SPEED_UP_FREQ       1000

// ======== 数学常数 ========
#define TWO_PI  6.283185307179586476925286766559
#define _PI     3.14159265359f
#define _PI_2   1.57079632679f
#define _PI_3   1.0471975512f
#define _SQRT3  1.73205080757f
#define _SQRT3_2 0.86602540378f

// ======== PWM参数 ========
#define PWM_DUTY_MAX        1023
#define MAX_DUTY_RATIO      0.95f    // 最大占空比
#define MIN_DUTY_RATIO      0.05f    // 最小占空比 (防止直通)

// ======== PID参数 - 速度环 (电压制式, 输出单位: V) ========
// 2026-11-08 标定后调整: 原 KP=0.2 太弱(目标5rad/s时只出 1V), KI=0.1 积分冻结
// 2026-12-08 曾把 KP 0.8->1.5 / LIMIT 4.0->6.0 试图提高力矩,
//   但后来查出"原地不转"的真因是缺相, 不是力矩不够; 大电压只会让缺相时
//   失控暴冲 + 发热严重, 于 2026-12-09 回退到保守值。
#define SPEED_KP    0.8f
#define SPEED_KI    0.5f
#define SPEED_KD    0.001f
#define SPEED_RAMP  5.0f
#define SPEED_LIMIT         4.0f     // 速度环最大输出电压 (积分钳位为其 0.4 倍)

// ======== PID参数 - 位置环 (电压制式, 输出单位: V) ========
#define ANGLE_KP    1.0f
#define ANGLE_KI    0.1f
#define ANGLE_KD    0.0f
#define ANGLE_RAMP  100.0f
#define ANGLE_LIMIT         10.0f    // 位置环最大输出电压
#define TORQUE_MAX_V        8.0f     // 力矩模式最大电压

// ======== 积分分离带阈值 (Anti-windup) ========
#define SPEED_INT_BAND      0.0f     // 0 = 不启用积分分离(始终积分). 原来 5.0 会导致
                                     // 目标速度 5rad/s 时 |error|=5 不满足 <5, 积分被永久冻结
#define ANGLE_INT_BAND      0.5f     // 位置环: 误差超过此值时暂停积分 (rad)

// ======== 前馈增益 (Feedforward) ========
#define SPEED_FF_GAIN       0.0f     // 速度环前馈 (暂不使用)
#define ANGLE_FF_GAIN       0.01f    // 位置环速度阻尼前馈系数 (先关闭, 调通PID后再开)

// ======== 电角度校准偏移 (rad) ========
// 编码器零位与电机q轴的夹角, 需要根据实际机械安装调整
// 常见值: 0, π/2(1.57), -π/2(-1.57), π(3.14)
// 如果电机不转或抖动, 尝试调整此值
// 2026-11-08 开环标定实测: th0=5.3873rad, PP=7.002 -> OFFSET = π/2 - PP*th0 = 1.5588
#define ELEC_ANGLE_OFFSET   1.55881f

// ======== 编码器数据来源 (2026-12-12 新增) ========
// 0 = ESP32 自己 I2C 直读 AS5600 (原有行为, 默认)
// 1 = 从 STM32F103C8T6 经 UART 接收 (两路角度都由 STM32 采集转发, ESP32 不再碰 I2C 编码器)
//     接线: STM32 PA9(TX) -> ESP32 GPIO10(RX), 必须共地
//     切换前先确认: STM32 已烧录固件并在发帧, 否则编码器全读不到 -> 电机不动
#define ENC_SOURCE_UART     0

// UART 模式参数 (仅 ENC_SOURCE_UART = 1 时生效)
#define ENC_UART_NUM        UART_STM32_NUM
#define ENC_UART_TX_GPIO    UART_STM32_TX_GPIO      // 接 STM32 PA10 (预留, 目前不用)
#define ENC_UART_RX_GPIO    UART_STM32_RX_GPIO      // 接 STM32 PA9 (必须)
#define ENC_UART_BAUD       UART_STM32_BAUD  // 必须与 STM32 端一致

#endif // FOC_CONFIG_H_
