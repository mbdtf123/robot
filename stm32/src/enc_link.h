/**
 * @file enc_link.h
 * @brief STM32F103C8T6 → ESP32-S3 编码器上报协议（纯 C 头文件，双端可复用）
 *
 * 定位: STM32 只负责读两路 AS5600 的 12 位绝对角度, 经 USART1 单向推给 ESP32。
 *       ESP32 端收到后替代原来的 I2C 直读, FOC 与标定参数不用改。
 *
 * 物理层: USART1 @ 115200 8N1
 *          STM32 PA9 (TX) ──→ ESP32 GPIO10 (RX)
 *          STM32 PA10(RX) ←── ESP32 GPIO11 (TX)   (预留, 目前不用)
 *          GND ── GND  (务必共地)
 *
 * 帧格式 (固定 9 字节, 小端):
 *
 *   偏移  字段        说明
 *   0     0xA5        帧头 1 (ENC_LINK_SOF0)
 *   1     0x5A        帧头 2 (ENC_LINK_SOF1)
 *   2     seq         帧序号, 逐帧 +1 回绕, 用于丢帧检测
 *   3     flags       状态位, 见 ENC_LINK_FLAG_*
 *   4-5   enc0_raw    A 编码器角度, u16 LE, 0..4095 (4096 = 一整圈)
 *   6-7   enc1_raw    B 编码器角度, u16 LE, 0..4095
 *   8     crc8        对第 0..7 字节做 CRC-8/ATM (poly 0x07, init 0x00)
 *
 * 角度单位: 与 ESP32 原 FOC 代码一致, 读的是 AS5600 的 ANGLE 寄存器(0x0E),
 *           是 12 位原始值。换算弧度: rad = raw * 2π / 4096。
 *           读取失败时 raw 填 0xFFFF(见 ENC_LINK_RAW_INVALID), ESP32 侧按无效处理。
 *
 * 采样率: 500 Hz (2 ms 一帧), 两路 I2C 各读一次。
 */

#ifndef ENC_LINK_H
#define ENC_LINK_H

#include <stdint.h>

/* ---- 帧结构常量 ---- */
#define ENC_LINK_SOF0           0xA5u
#define ENC_LINK_SOF1           0x5Au
#define ENC_LINK_FRAME_LEN      9u
#define ENC_LINK_CRC_POLY       0x07u
#define ENC_LINK_RAW_INVALID    0xFFFFu
#define ENC_LINK_MAX_RAW        4095u

/* ---- 帧内偏移 ---- */
#define ENC_LINK_OFS_SOF0       0u
#define ENC_LINK_OFS_SOF1       1u
#define ENC_LINK_OFS_SEQ        2u
#define ENC_LINK_OFS_FLAGS      3u
#define ENC_LINK_OFS_ENC0       4u
#define ENC_LINK_OFS_ENC1       6u
#define ENC_LINK_OFS_CRC        8u

/* ---- flags 位定义 ---- */
#define ENC_LINK_FLAG_A_OK      0x01u  /* A 路本次读取成功 */
#define ENC_LINK_FLAG_B_OK      0x02u  /* B 路本次读取成功 */
#define ENC_LINK_FLAG_A_MD      0x04u  /* A 路 AS5600 检测到合适磁铁 */
#define ENC_LINK_FLAG_B_MD      0x08u  /* B 路 AS5600 检测到合适磁铁 */
#define ENC_LINK_FLAG_A_WARN    0x10u  /* A 路磁场偏弱/偏强/无磁铁 */
#define ENC_LINK_FLAG_B_WARN    0x20u  /* B 路磁场偏弱/偏强/无磁铁 */

/* ---- CRC-8/ATM (poly 0x07, init 0x00, 不反射) ---- */
static inline uint8_t EncLink_Crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00u;
    uint8_t i, bit;

    for (i = 0u; i < len; i++) {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ ENC_LINK_CRC_POLY);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ---- 组帧: 填好 9 字节, 返回 0 成功 / -1 参数非法 ---- */
static inline int EncLink_Pack(uint8_t *frame,
                               uint8_t  seq,
                               uint8_t  flags,
                               uint16_t enc0_raw,
                               uint16_t enc1_raw)
{
    if (frame == 0) {
        return -1;
    }

    frame[ENC_LINK_OFS_SOF0]  = ENC_LINK_SOF0;
    frame[ENC_LINK_OFS_SOF1]  = ENC_LINK_SOF1;
    frame[ENC_LINK_OFS_SEQ]   = seq;
    frame[ENC_LINK_OFS_FLAGS] = flags;
    frame[ENC_LINK_OFS_ENC0]  = (uint8_t)(enc0_raw & 0xFFu);          /* 低字节 */
    frame[ENC_LINK_OFS_ENC0 + 1u] = (uint8_t)((enc0_raw >> 8) & 0xFFu); /* 高字节 */
    frame[ENC_LINK_OFS_ENC1]  = (uint8_t)(enc1_raw & 0xFFu);
    frame[ENC_LINK_OFS_ENC1 + 1u] = (uint8_t)((enc1_raw >> 8) & 0xFFu);
    frame[ENC_LINK_OFS_CRC]   = EncLink_Crc8(frame, ENC_LINK_OFS_CRC);

    return 0;
}

#endif /* ENC_LINK_H */
