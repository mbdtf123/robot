/**
 * @file pid_control.h
 * @brief 机器人主控制逻辑（pid_control.cpp）的对外接口声明
 *
 * 说明: 声明速度环 PIDvel、直立环 PIDstable、位置环 PIDx 三个 PID 控制器对象。
 *       对外暴露姿态角（roll/pitch/yaw）、角速度、轮速、力矩输出、高度偏移等全局量，
 *       由 main 或蓝牙任务写入，控制函数读取。
 *       bleParseCommand 解析蓝牙文本命令（H 高度 / V 速度 / S 转向 / B 重心偏置 / PID 调参）。
 *       wheel_control 用速度环 + 直立环串级计算左右轮力矩，legControl 输出左右腿足端目标坐标。
 *       Node 的 x/y 来自 Kms.h，改动腿部坐标量程时要与逆运动学保持一致。
 *       这里只有 extern 声明，变量与对象均在 pid_control.cpp 中定义，不要重复定义。
 */

#ifndef PID_CONTROL_H
#define PID_CONTROL_H

#include "bipedal_data.h"
#include "pid_set.h"
#include "pid.h"
#include "gatt_svc.h"
#include "Kms.h" 



// 全局变量声明
extern float roll_kp, roll_kd;
extern float motor1_vel, motor2_vel;
extern float roll, pitch, yaw;
extern float gyroX, gyroY, gyroZ;
extern float balance_offset;
extern int ZeparamremoteValue;
extern float wheelTorqueTarget1, wheelTorqueTarget2;
extern float remoteBalanceOffset;
extern int speed_limit;

// PID 对象声明
extern PIDController PIDvel;
extern PIDController PIDstable;
extern PIDController PIDx;

// 函数声明
void legControl(Node* left_target, Node* right_target);  
void bleParseCommand(const char *cmd, int len);  // ← 蓝牙命令解析
void wheel_control(void);

#endif