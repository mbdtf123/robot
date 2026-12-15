/**
 * @file gatt_svc.h
 * @brief BLE 消息服务（FFE0）的 C 接口声明
 *
 * 说明: 已包裹 extern "C"，供 C/C++ 应用层调用。
 *       ble_cmd_init() 需在 NimBLE 主机启动前调用，注册 GATT 服务与
 *       特征值（FFE1 写入 / FFE2 读取与通知）；中断或主循环里
 *       用 ble_cmd_available() 判断、ble_cmd_get() 逐字符或 get_message 整包读取。
 *       ble_cmd_set_callback() 可注册写入回调，消息到达即被调用；
 *       ble_send_response() 向已连接主机 notify 回复，未连接返回 -1。
 *       gatt_svc_gap_event_handler() 由 GAP 层的连接/断开事件调用，
 *       用于更新内部连接句柄并清理接收缓冲。
 */
#ifndef BLE_CMD_H
#define BLE_CMD_H

#include <stdbool.h>
#include <stdint.h>
#include "host/ble_gap.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化函数 */
void ble_cmd_init(void);

/* 检查是否有新消息 */
bool ble_cmd_available(void);

/* 获取一个字符（逐个字符读取） */
char ble_cmd_get(void);

/* 获取完整消息 */
int ble_cmd_get_message(char *buf, int buf_len);

/* 设置消息接收回调 */
typedef void (*ble_cmd_callback_t)(const char *cmd, int len);
void ble_cmd_set_callback(ble_cmd_callback_t callback);

/* 发送响应到客户端 */
int ble_send_response(const char *message, int len);

/* GAP 事件处理（需要在 GAP 回调中调用） */
void gatt_svc_gap_event_handler(struct ble_gap_event *event);

#ifdef __cplusplus
}
#endif

#endif