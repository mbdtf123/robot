/**
 * @file 6050_middle.h
 * @brief MPU6050 姿态/角速度读取的 C 接口声明
 *
 * 说明: 供 C 与 C++ 混合工程使用，已包裹 extern "C"。
 *       mpu6050_init() 完成 GPIO/寄存器初始化、零偏校准并启动采样任务，
 *       只需在上电时调用一次；之后用 get_data / get_current_data 读取
 *       由后台任务维护的最新 roll/pitch/yaw（单位：度），非阻塞；
 *       get_gyro 返回去零偏后的角速度（单位：度/秒）。
 *       若未调用 init 就读数据，得到的只是初值 0。
 */
#ifndef MPU6050_MIDDLE_H
#define MPU6050_MIDDLE_H

#ifdef __cplusplus
extern "C" {
#endif

// 初始化MPU6050
void mpu6050_init(void);

// 获取姿态数据
void mpu6050_get_data(float* roll, float* pitch, float* yaw);

// 获取当前姿态数据（非阻塞）
void mpu6050_get_current_data(float* roll, float* pitch, float* yaw);

void mpu6050_get_data(float* roll, float* pitch, float* yaw);

void mpu6050_get_gyro(float* gx, float* gy, float* gz);

#ifdef __cplusplus
}
#endif

#endif // MPU6050_MIDDLE_H