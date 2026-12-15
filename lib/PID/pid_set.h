/**
 * @file pid_set.h
 * @brief PID 参数管理接口：高度自适应调参 + 串口在线调参
 *
 * 说明: PIDValues 保存四个可调参数：速度环 Kp、直立环 Kp、直立环 Kd、机器人位置环 Kp。
 *       heightFit 以 0/75/150mm 三个高度节点线性插值，直接写入全局 PIDvel/PIDstable/PIDx。
 *       注意 heightFit 返回的 PIDValues 目前并未被填充，调用方不要依赖返回值。
 *       uartReceiveUserCommand 从串口读一行 "kp,balance_kp,kd" 或 "kp,robot_kp" 并实时改参数。
 *       clampToRange 为通用限幅函数，pid_control.cpp 的 wheel_control 也在使用。
 *       依赖 pid.h 与 com_uart（com_read_line / com_send_printf），只能在 ESP32 平台编译。
 */

#ifndef PIDSETTING_H
#define PIDSETTING_H

#include "pid.h"

struct PIDValues {
  float linear_vel_kp;
  float linear_balance_kp;
  float linear_PIDstable_kd;
  float linear_robot_kp;
};

void uartReceiveUserCommand(void);  // ← 改 void，不用 String
PIDValues heightFit(int y_height);
float clampToRange(float value, float minVal, float maxVal);

#endif