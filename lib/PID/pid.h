/**
 * @file pid.h
 * @brief 通用离散 PID 控制器类 PIDController 的声明
 *
 * 说明: 通过重载 operator() 让对象像函数一样使用：输入误差，返回控制量。
 *       构造时传入 P、I、D、ramp（输出变化率上限）与 limit（输出限幅）。
 *       P/I/D/ramp/limit 为公有成员，可在运行中直接赋值实现在线调参。
 *       实现位于 pid.cpp，时间戳取自 ESP-IDF 的 esp_timer，类型为 int64_t 微秒。
 *       一个对象对应一路被控量（速度环、直立环、位置环各一个），状态未加锁不可共享。
 *       本头文件只依赖 stdint.h，不含 ESP-IDF 头文件，便于在主机侧引用声明。
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>  // ← 新增：提供 int64_t 类型定义

class PIDController
{
public:
    /**
     *  构造函数：初始化PID控制器参数
     *  
     * @param P     比例增益
     * @param I     积分增益
     * @param D     微分增益
     * @param ramp  输出变化率上限
     * @param limit 输出绝对值上限
     */
    PIDController(float P, float I, float D, float ramp, float limit);
    ~PIDController() = default;

    // 重载()运算符：输入误差，返回PID控制量
    float operator() (float error);

    // PID参数（可运行时修改）
    float P;           //!< 比例增益
    float I;           //!< 积分增益
    float D;           //!< 微分增益
    float output_ramp; //!< 输出变化率限制
    float limit;       //!< 输出限幅值

protected:
    float error_prev;           //!< 上一次的误差值
    float output_prev;          //!< 上一次的PID输出值
    float integral_prev;        //!< 上一次的积分分量
    int64_t timestamp_prev;     //!< 上一次调用的时间戳（微秒）← 改成 int64_t
};

#endif // PID_H