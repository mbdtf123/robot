/**
 * @file common.h
 * @brief BLE 模块公共头文件：统一引入 STD/ESP/FreeRTOS/NimBLE 依赖与全局宏
 *
 * 说明: gap.c 与 gatt_svc.c 都先包含本文件，避免重复罗列头文件。
 *       已包含 ble_hs / ble_gap / ble_gatt / ble_uuid、nimble_port 及
 *       ble_svc_gap、ble_svc_gatt 服务，另含 nvs_flash（BLE 初始化需先
 *       nvs_flash_init）与 esp_log。
 *       全局宏 TAG 用作日志标签，DEVICE_NAME 为广播的设备名
 *       "ESP32S3_BLE"，如需修改名称只改这里即可。
 */
/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#ifndef COMMON_H
#define COMMON_H

/* STD APIs */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ESP APIs */
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

/* FreeRTOS APIs */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

/* NimBLE stack APIs */
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gatt/ble_svc_gatt.h"
#include "services/gap/ble_svc_gap.h"  /* 添加这行 */

/* Defines */
#define TAG "BLE_Receiver"
#define DEVICE_NAME "ESP32S3_BLE"

#endif // COMMON_H