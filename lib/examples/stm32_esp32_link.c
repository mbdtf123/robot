/**
 * @file stm32_esp32_link.c
 * @brief 示例：ESP32-S3 与 STM32F103C8T6 双向 UART 消息收发
 *
 * 说明:
 *   本文件是独立示例, 不参与当前工程默认编译(根工程 main 是 FOC 标定程序)。
 *   要用它时, 把本文件复制成 src/main.cpp(或把 app_main 内容并入你的工程)。
 *
 * 接线 (115200 8N1, 三端必须共地):
 *   STM32 PA9 (TX)  ->  ESP32 GPIO10 (RX)
 *   STM32 PA10(RX)  <-  ESP32 GPIO11 (TX)
 *   STM32 PA2 (TX)  ->  电脑 USB-TTL RX   (STM32 侧调试输出)
 *   STM32 PA3 (RX)  <-  电脑 USB-TTL TX
 *
 * 现象:
 *   ESP32 日志每 1 秒打印一条:
 *     [TX->STM32] ESP32->STM32 hello #N
 *     [RX<-STM32] STM32->ESP32 hello #M
 *     [HEX ...] 最后一条收到的原始字节
 *
 * 依赖: lib/stm32_link/ (文本收发, UART_NUM_1 + GPIO11/GPIO10)
 */

#include "stm32_link.h"
#include "uart_config.h"   /* 串口统一配置: STM32 = UART1/GPIO11/GPIO10 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <stdint.h>
#include <stdio.h>

static const char *TAG = "STMLINK_EX";

void app_main(void)
{
    char     buf[128];
    uint32_t seq      = 0;
    int64_t  last_send = 0;

    if (!stm32_link_init(UART_STM32_NUM, UART_STM32_TX_GPIO, UART_STM32_RX_GPIO, UART_STM32_BAUD)) {
        ESP_LOGE(TAG, "stm32_link_init 失败 (UART1 TX=11 RX=10)");
        return;
    }

    ESP_LOGW(TAG, "STM32 双向通信示例启动, 1 秒一轮");

    while (1) {
        int64_t now = esp_timer_get_time();

        /* ---- 每 1 秒向 STM32 发一条 ---- */
        if (now - last_send >= 1000000) {
            char msg[64];

            last_send = now;
            snprintf(msg, sizeof(msg), "ESP32->STM32 hello #%lu\r\n",
                     (unsigned long)seq++);
            stm32_link_send(msg);
            ESP_LOGI(TAG, "[TX->STM32] %s", msg);
        }

        /* ---- 收到 STM32 的消息: 打印文本 + 前 16 字节 HEX ---- */
        int n = stm32_link_recv(buf, (int)sizeof(buf) - 1);
        if (n > 0) {
            char hex[64] = { 0 };
            int  k = 0;
            int  i;

            buf[n] = '\0';
            ESP_LOGI(TAG, "[RX<-STM32] %s", buf);

            for (i = 0; i < n && i < 16; i++) {
                k += snprintf(hex + k, sizeof(hex) - (size_t)k,
                              "%02X ", (unsigned char)buf[i]);
                if (k >= (int)sizeof(hex) - 3) {
                    break;
                }
            }
            ESP_LOGI(TAG, "[HEX %d] %s", n, hex);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
