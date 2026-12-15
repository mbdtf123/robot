/**
 * @file stm32_link.c
 * @brief ESP32-S3 端与 STM32 的 UART 文本收发实现
 *
 * 说明: 纯文本通道（不做帧解析），用于和 STM32 互发消息测试。
 *       编码器数据请用 lib/enc_link_uart（固定帧协议），两者不要同时初始化同一个 UART。
 */

#include "stm32_link.h"

#include "driver/uart.h"
#include "esp_log.h"

#include <string.h>

static const char *TAG = "STM32_LINK";

static bool s_inited = false;
static int  s_uart   = -1;

bool stm32_link_init(int uart_num, int tx_gpio, int rx_gpio, int baud)
{
    uart_config_t cfg = { 0 };

    if (s_inited) {
        return true;
    }

    cfg.baud_rate  = baud;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    if (uart_driver_install((uart_port_t)uart_num, 1024, 1024, 0, NULL, 0) != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install 失败 (UART%d)", uart_num);
        return false;
    }

    if (uart_param_config((uart_port_t)uart_num, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config 失败 (UART%d)", uart_num);
        return false;
    }

    if (uart_set_pin((uart_port_t)uart_num, tx_gpio, rx_gpio,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin 失败 TX=%d RX=%d", tx_gpio, rx_gpio);
        return false;
    }

    s_uart   = uart_num;
    s_inited = true;

    ESP_LOGI(TAG, "UART%d 就绪: TX=%d RX=%d @%d 8N1", uart_num, tx_gpio, rx_gpio, baud);
    return true;
}

int stm32_link_send(const char *text)
{
    if (!s_inited || text == NULL) {
        return -1;
    }
    return uart_write_bytes((uart_port_t)s_uart, text, strlen(text));
}

int stm32_link_recv(char *buf, int max_len)
{
    if (!s_inited || buf == NULL || max_len < 1) {
        return 0;
    }
    /* timeout = 0: 非阻塞, 有多少读多少 */
    return uart_read_bytes((uart_port_t)s_uart, (uint8_t *)buf, (uint32_t)max_len, 0);
}