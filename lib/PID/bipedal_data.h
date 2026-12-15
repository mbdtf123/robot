/**
 * @file bipedal_data.h
 * @brief 双足机器人控制用的纯数据结构定义（电机目标值 / 电机参数 / 运动学参数）
 *
 * 说明: 只包含 typedef 结构体，不含函数实现与硬件依赖，供 pid_control、Kms 等模块共享。
 *       motorstarget 承载六路电机目标值（左右大腿、小腿与左右轮毂电机）。
 *       motorsparam 保存关节角度与四个零位校准值，用于上电对齐。
 *       motionControlParams 汇总腿长、机身宽度、关节角、当前/目标坐标、KP 增益与力矩上限。
 *       结构体成员未做默认初始化，使用前请自行清零；改动字段名须同步检查引用它的源文件。
 */

#ifndef _BIPEDAL_DATA_h
#define _BIPEDAL_DATA_h

// ========== 电机目标值 ==========
typedef struct {
    float motorLeftFront;
    float motorLeftRear;
    float motorRightFront;
    float motorRightRear;
    float wheelmotorLeft;
    float wheelmotorRight;
} motorstarget;

// ========== 电机参数（角度、零点） ==========
typedef struct {
    float motorLeftFrontangle;
    float motorLeftRearangle;
    float motorRightFrontangle;
    float motorRightRearangle;
    
    float motorleftsita0_origin;
    float motorleftsita1_origin;
    float motorrightsita0_origin;
    float motorrightsita1_origin;

    float motorleftsita1;
    float motorleftsita2;
    float motorrightsita1;
    float motorrightsita2;
} motorsparam;

// ========== 运动学控制参数 ==========
typedef struct {
    int l1;     // 大腿长度
    int l2;     // 小腿长度
    int robotl; // 机器人宽度
    
    float sita1, sita2;     // 关节角度
    float x_t, z_t;         // 当前坐标
    float X, Z;             // 目标坐标
    
    float KP_X, KP_Z;       // 控制增益
    float t1_max, t2_max;   // 力矩限制
} motionControlParams;

#endif