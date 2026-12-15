/**
 * @file enc_link_proto.h
 * @brief 编码器上报协议（ESP32 端副本）
 *
 * ⚠️ 帧格式常量与 CRC 实现必须与 `stm32/src/enc_link.h` 保持一致（双端共用协议）。
 *    ESP32 只需收帧, 所以这里没有 EncLink_Pack(); 改帧格式时两处同步改, 否则解析错位。
 *
 * 物理层: USART1 @ 115200 8N1
 *          STM32 PA9 (TX) ──→ ESP32 GPIO10 (RX)
 *          STM32 PA10(RX) ←── ESP32 GPIO11 (TX)   (预留, 目前不用)
 *          GND ── GND  (务必共地)
 *
 * 帧格式 (固定 9 字节, 小端):
 *
 *   偏移  字段        说明
 *   0     0xA5        帧头 1
 *   1     0x5A        帧头 2
 *   2     seq         帧序号, 逐帧 +1 回绕, 用于丢帧检测
 *   3     flags       状态位
 *   4-5   enc0_raw    A 编码器角度, u16 LE, 0..4095
 *   6-7   enc1_raw    B 编码器角度, u16 LE, 0..4095
 *   8     crc8        对第 0..7 字节做 CRC-8/ATM (poly 0x07)
 */

#ifndef ENC_LINK_PROTO_H
#define ENC_LINK_PROTO_H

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
#define ENC_LINK_FLAG_A_MD      0x04u  /* A 路检测到合适磁铁 */
#define ENC_LINK_FLAG_B_MD      0x08u  /* B 路检测到合适磁铁 */
#define ENC_LINK_FLAG_A_WARN    0x10u  /* A 路磁场告警 */
#define ENC_LINK_FLAG_B_WARN    0x20u  /* B 路磁场告警 */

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

#endif /* ENC_LINK_PROTO_H */
