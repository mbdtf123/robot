/**
 * @file Kms.h
 * @brief 双足五连杆腿的运动学接口与机械尺寸常量声明
 *
 * 说明: 对外只暴露 Node(足端 x/y)、JointAngles(四关节角) 两个结构体和逆解/正解两个函数。
 *       机械常量 L1 大腿 70、L2 小腿 120、L3 120、L4 70、L5 62（单位 mm），对应实机装配，改机构须同步修改。
 *       inverse_kinematics() 返回 bool：true = 左右腿均解出，false = 至少一侧无解且输出已清零。
 *       forward_kinematics() 由关节角反推足端坐标，结果写回传入的 Node。
 *       已加 extern "C" 保护，C 与 C++ 均可包含；不依赖硬件头文件，可脱离 ESP32 单独做数值测试。
 */

#ifndef _KMS_H
#define _KMS_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// ==================== 机械参数 ====================
#define L1 70.0f   // 大腿长度 (mm)
#define L2 120.0f  // 小腿长度 (mm)
#define L3 120.0f
#define L4 70.0f
#define L5 62.0f

#ifndef PI
#define PI 3.14159265358979323846f
#endif

typedef struct {
    float x;
    float y;
} Node;

typedef struct {
    float alpha_left;
    float beta_left;
    float alpha_right;
    float beta_right;
} JointAngles;

// [FIX] 改为返回 bool：原为 void，无解时完全不写输出结构体，
//       调用方（main.cpp）会读到未初始化的栈值。
//       true = 左右腿都解出；false = 至少一侧无解，输出已清零。
bool inverse_kinematics(Node *left_target, Node *right_target, JointAngles *joint_angles);
void forward_kinematics(Node *left_target, Node *right_target, JointAngles *joint_angles);

#ifdef __cplusplus
}
#endif

#endif