/**
 * @file gap.h
 * @brief BLE GAP 层（设备地址、设备名、广播）接口声明
 *
 * 说明: 已包裹 extern "C"，可直接被 C/C++ 调用。
 *       gap_init() 初始化 GAP 服务并设置设备名与外观值，应在 NimBLE
 *       主机启动、GATT 服务注册之后调用；adv_init() 推断本机蓝牙地址
 *       并启动可连接广播，通常在 ble_hs 同步回调（on_sync）里调用。
 *       文件内定义的宏为广播字段取值：appearance=0x0200（通用标签）、
 *       URI 前缀 0x17（https）、LE 角色为外设（0x00）。
 */
#ifndef GAP_SVC_H
#define GAP_SVC_H

#include "host/ble_gap.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_GAP_APPEARANCE_GENERIC_TAG 0x0200
#define BLE_GAP_URI_PREFIX_HTTPS 0x17
#define BLE_GAP_LE_ROLE_PERIPHERAL 0x00

/* 公共函数 */
void adv_init(void);
int gap_init(void);

#ifdef __cplusplus
}
#endif

#endif