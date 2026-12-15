/**
 * @file main.cpp
 * @brief STM32F103C8T6 (BluePill) —— 双路 AS5600 编码器采集前端
 *
 * 职责边界: 只读编码器, 不跑电机控制/不跑 FOC。
 *   两路 AS5600 地址都是 0x36, 利用 F103C8T6 自带的两个独立 I2C 分开挂:
 *     I2C1 (Wire)   PB6=SCL / PB7=SDA   → 编码器 A（0 号电机）
 *     I2C2 (Wire2)  PB10=SCL / PB11=SDA → 编码器 B（1 号电机）
 *
 * 上报: USART1 PA9(TX) @ 115200 8N1 → ESP32 GPIO10(RX)
 *       帧格式固定 9 字节, 定义见 enc_link.h (与 ESP32 端共用)
 *
 * 采样: 500 Hz (2 ms 一帧)。角度读 AS5600 的 ANGLE 寄存器(0x0E),
 *       与 ESP32 原 FOC 代码一致, 因此更换数据来源后 ELEC_ANGLE_OFFSET 标定不用改。
 *       磁铁状态(STATUS 0x0B)每 10 帧读一次, 减少 I2C 占用。
 *
 * 调试: 默认关闭。把 ENC_DEBUG_PRINT 改为 1 后, 会从 USART2 PA2(TX) 打印
 *       启动信息与错误计数(115200 8N1)。该分支默认不编译, 不影响协议口。
 */

#include <Arduino.h>
#include <Wire.h>

#include "enc_link.h"

/* ================= 配置区 ================= */
#define AS5600_ADDR         0x36u
#define AS5600_REG_STATUS   0x0Bu   /* bit5=MD 磁铁检测, bit4=ML 偏弱, bit3=MH 偏强 */
#define AS5600_REG_ANGLE    0x0Eu   /* 12 位角度, 高字节在前, 与 ESP32 原代码一致 */

#define ENC_I2C_HZ          100000u /* 与 ESP32 侧一样用 100 kHz, 长线更稳 */
#define ENC_SAMPLE_HZ       500u
#define ENC_SAMPLE_PERIOD_US (1000000u / ENC_SAMPLE_HZ)

#define ENC_STATUS_EVERY_N  10u     /* 每 10 帧(20 ms)刷新一次磁铁状态 */
#define ENC_DEBUG_PRINT     0       /* 1 = 从 Serial2(PA2) 输出调试信息, 需 platformio.ini 的 ENABLE_HWSERIAL2 */

/* I2C 引脚 (BluePill) */
#define ENC_A_SDA_PIN       PB7
#define ENC_A_SCL_PIN       PB6
#define ENC_B_SDA_PIN       PB11
#define ENC_B_SCL_PIN       PB10

/* ================= 全局状态 ================= */
TwoWire Wire2(ENC_B_SDA_PIN, ENC_B_SCL_PIN);   /* I2C2: 第二路编码器 */

static uint8_t  g_seq       = 0;
static uint32_t g_last_us   = 0;
static uint32_t g_frame_cnt = 0;

/* 静默计数器: 读取失败次数 (调试时能看出接线问题) */
static uint32_t g_err_a = 0;
static uint32_t g_err_b = 0;

/* 磁铁状态缓存 (每 ENC_STATUS_EVERY_N 帧刷新) */
static bool g_md_a    = false;
static bool g_warn_a  = false;
static bool g_md_b    = false;
static bool g_warn_b  = false;

/* ================= 底层读取 ================= */

/**
 * 读一次角度寄存器。成功返回 true, raw 为 0..4095。
 * 失败(raw 保持调用者的 0xFFFF 哨兵值)返回 false。
 */
static bool enc_read_angle(TwoWire &wire, uint16_t *raw)
{
    uint8_t buf[2];

    wire.beginTransmission((uint8_t)AS5600_ADDR);
    wire.write((uint8_t)AS5600_REG_ANGLE);
    if (wire.endTransmission(false) != 0u) {   /* 重复起始, 不释放总线 */
        return false;
    }

    if (wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2u) {
        return false;
    }

    buf[0] = (uint8_t)wire.read();   /* 高字节 */
    buf[1] = (uint8_t)wire.read();   /* 低字节 */
    *raw = (uint16_t)((((uint16_t)buf[0] << 8) | (uint16_t)buf[1]) & 0x0FFFu);

    return true;
}

/**
 * 读一次 STATUS 寄存器, 顺带判定磁铁状态。
 * 返回 false 表示 I2C 无应答, 此时 md/warn 保持原值不变。
 */
static bool enc_read_status(TwoWire &wire, bool *md, bool *warn)
{
    uint8_t st = 0u;

    wire.beginTransmission((uint8_t)AS5600_ADDR);
    wire.write((uint8_t)AS5600_REG_STATUS);
    if (wire.endTransmission(false) != 0u) {
        return false;
    }
    if (wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1u) {
        return false;
    }
    st = (uint8_t)wire.read();

    *md   = ((st & 0x20u) != 0u);                 /* bit5 MD: 检测到合适磁铁 */
    *warn = ((st & 0x18u) != 0u) || !(*md);       /* bit4 ML 偏弱 / bit3 MH 偏强 / 无磁铁 */

    return true;
}

/* ================= 一帧数据 ================= */

static void enc_poll_once(void)
{
    uint16_t raw_a = ENC_LINK_RAW_INVALID;
    uint16_t raw_b = ENC_LINK_RAW_INVALID;
    uint8_t  flags = 0u;

    /* ---- 两路角度: 每帧都读 ---- */
    if (enc_read_angle(Wire, &raw_a)) {
        flags |= ENC_LINK_FLAG_A_OK;
    } else {
        g_err_a++;
        raw_a = ENC_LINK_RAW_INVALID;
    }

    if (enc_read_angle(Wire2, &raw_b)) {
        flags |= ENC_LINK_FLAG_B_OK;
    } else {
        g_err_b++;
        raw_b = ENC_LINK_RAW_INVALID;
    }

    /* ---- 磁铁状态: 低频刷新 ---- */
    if ((g_frame_cnt % ENC_STATUS_EVERY_N) == 0u) {
        enc_read_status(Wire,  &g_md_a, &g_warn_a);
        enc_read_status(Wire2, &g_md_b, &g_warn_b);
    }

    if (g_md_a)   { flags |= ENC_LINK_FLAG_A_MD; }
    if (g_md_b)   { flags |= ENC_LINK_FLAG_B_MD; }
    if (g_warn_a) { flags |= ENC_LINK_FLAG_A_WARN; }
    if (g_warn_b) { flags |= ENC_LINK_FLAG_B_WARN; }

    /* ---- 组帧 + 发送(USART1 有 TX 环形缓冲, 不阻塞) ---- */
    uint8_t frame[ENC_LINK_FRAME_LEN];
    EncLink_Pack(frame, g_seq, flags, raw_a, raw_b);
    g_seq++;
    g_frame_cnt++;

    Serial1.write(frame, ENC_LINK_FRAME_LEN);

#if ENC_DEBUG_PRINT
    /* 只打印异常帧, 避免刷屏 */
    if ((flags & ENC_LINK_FLAG_A_OK) == 0u || (flags & ENC_LINK_FLAG_B_OK) == 0u) {
        Serial2.print("frame ");
        Serial2.print(g_frame_cnt);
        Serial2.print(" errA=");
        Serial2.print(g_err_a);
        Serial2.print(" errB=");
        Serial2.println(g_err_b);
    }
#endif
}

/* ================= 初始化 ================= */

static void enc_bus_begin(void)
{
    /* I2C1: 显式钉死引脚, 不依赖 board variant 的默认值 */
    Wire.setSDA(ENC_A_SDA_PIN);
    Wire.setSCL(ENC_A_SCL_PIN);
    Wire.begin();
    Wire.setClock(ENC_I2C_HZ);

    /* I2C2: 构造时已带上 PB11/PB10 */
    Wire2.begin();
    Wire2.setClock(ENC_I2C_HZ);
}

void setup(void)
{
    /* 协议口: USART1 PA9 = TX */
    Serial1.begin(115200);

#if ENC_DEBUG_PRINT
    Serial2.begin(115200);   /* 调试口: USART2 PA2 = TX */
    Serial2.println("STM32 encoder front-end boot");
#endif

    enc_bus_begin();

#if ENC_DEBUG_PRINT
    Serial2.println("I2C1 PB6/PB7 (enc A) + I2C2 PB10/PB11 (enc B) ready");
#endif

    g_last_us = micros();
}

void loop(void)
{
    uint32_t now = micros();

    if ((uint32_t)(now - g_last_us) < ENC_SAMPLE_PERIOD_US) {
        return;
    }

    /* 用当前时刻做基准而非累加, 避免长时间运行后的相位漂移累积 */
    g_last_us = now;

    enc_poll_once();
}
