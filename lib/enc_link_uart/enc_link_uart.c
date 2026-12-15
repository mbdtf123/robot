/**
 * @file enc_link_uart.c
 * @brief ESP32-S3 端接收 STM32 编码器帧的实现
 *
 * 解析策略: 9 字节滑动窗口 + 帧头(A5 5A) + CRC8 校验
 *   - 每来一个字节推进一次窗口
 *   - 窗口满 9 字节且帧头/CRC 都对 -> 采用该帧并重置窗口(快速重新同步)
 *   - CRC 错 -> 计数后继续滑动, 自动跳过坏帧
 *
 * 非阻塞: uart_read_bytes 的 timeout 固定为 0, 不会阻塞 FOC 控制环。
 */

#include "enc_link_uart.h"

#include "driver/uart.h"
#include "esp_timer.h"

#include <stdio.h>
#include <string.h>

/* RX 驱动缓冲: 115200 * 9 字节/2ms ≈ 5.6 KB/s, 512 字节约 90 ms 余量 */
#define ENC_UART_RX_BUF     512
#define ENC_UART_READ_CHUNK 64

static int  s_uart_num = -1;
static bool s_inited   = false;

/* 帧同步窗口 */
static uint8_t s_win[ENC_LINK_FRAME_LEN];
static int     s_pos = 0;

/* 最新有效帧 */
static uint16_t s_raw[2]   = { ENC_LINK_RAW_INVALID, ENC_LINK_RAW_INVALID };
static uint8_t  s_flags    = 0u;
static uint8_t  s_seq      = 0u;
static uint32_t s_frames   = 0u;
static uint32_t s_crc_err  = 0u;
static int64_t  s_last_us  = 0;

/* ================= 帧处理 ================= */

static void enc_uart_feed_frame(const uint8_t *f)
{
    /* 与 STM32 端 EncLink_Pack 对应: 角度按小端存放 */
    uint16_t a = (uint16_t)((uint16_t)f[ENC_LINK_OFS_ENC0] |
                            ((uint16_t)f[ENC_LINK_OFS_ENC0 + 1u] << 8));
    uint16_t b = (uint16_t)((uint16_t)f[ENC_LINK_OFS_ENC1] |
                            ((uint16_t)f[ENC_LINK_OFS_ENC1 + 1u] << 8));

    s_raw[0]  = a;
    s_raw[1]  = b;
    s_flags   = f[ENC_LINK_OFS_FLAGS];
    s_seq     = f[ENC_LINK_OFS_SEQ];
    s_frames++;
    s_last_us = esp_timer_get_time();
}

static void enc_uart_push_byte(uint8_t byte)
{
    if (s_pos < (int)ENC_LINK_FRAME_LEN) {
        s_win[s_pos++] = byte;
    } else {
        /* 窗口已满仍未同步: 左移一个字节继续搜帧头 */
        memmove(s_win, s_win + 1, ENC_LINK_FRAME_LEN - 1u);
        s_win[ENC_LINK_FRAME_LEN - 1u] = byte;
    }

    if (s_pos < (int)ENC_LINK_FRAME_LEN) {
        return;
    }

    /* 候选帧: 检查帧头 */
    if (s_win[ENC_LINK_OFS_SOF0] != ENC_LINK_SOF0 ||
        s_win[ENC_LINK_OFS_SOF1] != ENC_LINK_SOF1) {
        return;
    }

    if (EncLink_Crc8(s_win, ENC_LINK_OFS_CRC) != s_win[ENC_LINK_OFS_CRC]) {
        s_crc_err++;
        return;
    }

    enc_uart_feed_frame(s_win);
    s_pos = 0;   /* 好帧之后重新同步, 避免同帧重复识别 */
}

/* ================= 对外接口 ================= */

bool enc_uart_init(int uart_num, int tx_gpio, int rx_gpio, int baud)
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

    if (uart_driver_install((uart_port_t)uart_num, ENC_UART_RX_BUF, 0, 0, NULL, 0) != ESP_OK) {
        printf("ENC UART: driver_install failed\n");
        return false;
    }

    if (uart_param_config((uart_port_t)uart_num, &cfg) != ESP_OK) {
        printf("ENC UART: param_config failed\n");
        return false;
    }

    if (uart_set_pin((uart_port_t)uart_num, tx_gpio, rx_gpio,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        printf("ENC UART: set_pin failed\n");
        return false;
    }

    s_uart_num = uart_num;
    s_inited   = true;

    printf("ENC UART OK: UART%d TX=%d RX=%d @%d\n", uart_num, tx_gpio, rx_gpio, baud);
    return true;
}

void enc_uart_poll(void)
{
    uint8_t chunk[ENC_UART_READ_CHUNK];
    int n;

    if (!s_inited) {
        return;
    }

    /* timeout = 0: 有多少读多少, 绝不阻塞 */
    while ((n = uart_read_bytes((uart_port_t)s_uart_num, chunk,
                                ENC_UART_READ_CHUNK, 0)) > 0) {
        int i;
        for (i = 0; i < n; i++) {
            enc_uart_push_byte(chunk[i]);
        }
    }
}

bool enc_uart_get_raw(int id, uint16_t *raw)
{
    uint8_t ok_bit;

    if (!s_inited || raw == NULL || id < 0 || id > 1 || s_frames == 0u) {
        return false;
    }

    ok_bit = (id == 0) ? ENC_LINK_FLAG_A_OK : ENC_LINK_FLAG_B_OK;
    if ((s_flags & ok_bit) == 0u) {
        return false;
    }

    if (s_raw[id] == ENC_LINK_RAW_INVALID || s_raw[id] > ENC_LINK_MAX_RAW) {
        return false;
    }

    *raw = s_raw[id];
    return true;
}

uint8_t enc_uart_get_flags(void)      { return s_flags; }
uint8_t enc_uart_get_seq(void)        { return s_seq; }
uint32_t enc_uart_frame_count(void)   { return s_frames; }
uint32_t enc_uart_crc_error_count(void) { return s_crc_err; }
int64_t enc_uart_last_rx_us(void)     { return s_last_us; }
