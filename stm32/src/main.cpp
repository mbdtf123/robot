/**
 * @file main.cpp
 * @brief STM32F103C8T6 (BluePill) —— 双路 AS5600 编码器采集前端
 *
 * 职责边界: 只读编码器, 不跑电机控制/不跑 FOC。
 *   两路 AS5600 地址都是 0x36, 利用 F103C8T6 自带的两个独立 I2C 分开挂:
 *     I2C1 (Wire)   PB6=SCL / PB7=SDA   → 编码器 A（0 号电机）
 *     I2C2 (Wire2)  PB10=SCL / PB11=SDA → 编码器 B（1 号电机）
 *
 * 上报: USART2 PA2(TX) @ 115200 8N1 → ESP32 GPIO41(RX)
 *       ESP32 GPIO42(TX) → STM32 USART2 PA3(RX) 为预留下行通道
 *       帧格式固定 9 字节, 定义见 enc_link.h
 *       (ESP32 端对应文件 lib/enc_link_uart/enc_link_proto.h, 两边常量和 CRC 必须一致)
 *
 * 采样: 500 Hz (2 ms 一帧)。角度读 AS5600 的 ANGLE 寄存器(0x0E),
 *       与 ESP32 原 FOC 代码一致, 因此更换数据来源后 ELEC_ANGLE_OFFSET 标定不用改。
 *       磁铁状态(STATUS 0x0B)每 10 帧读一次, 减少 I2C 占用。
 *
 * 调试: ENC_DEBUG_PRINT = 0（默认）时完全不占用 USART2，USART2 专供 9 字节协议帧。
 *       改为 1 后从 USART1 PA9(TX) @115200 输出启动信息 + 每秒 1 行统计
 *       (fps / seq / errA / errB / rawA / rawB / MD 位)，需外接 USB-TTL 到 PA9/PA10。
 *       ⚠️ 不要把调试打印放回 USART2：会与协议帧混在一起。
 *       ⚠️ 不要改成"每帧打印": 115200 下一行 40 字符 ≈ 3.5 ms > 2 ms 采样周期,
 *          会把 500 Hz 采样直接拖垮。所以这里刻意做成 1 Hz 低频统计。
 *
 * 测试模式: ENC_TEST_FRAME = 1 时不读 I2C, 每帧固定发预置测试帧 (A=2048, B=1234,
 *           flags=0x03), 专门用来验证 STM32→ESP32 串口链路/协议/CRC; 测完改回 0。
 * 单路模式: ENC_A_ONLY = 1 时只读 A 路(不碰 I2C2/B 路), 帧率 500Hz 不再被 B 的超时拖慢;
 *           两路都接好后再改回 0。
 *
 * 本文件取代了原 stm32/link_encoder_backup.cpp；双串口文本互发测试已移到
 * stm32/examples/uart_text_link.cpp（examples 目录不参与 PlatformIO 编译）。
 */

#include <Arduino.h>
#include <Wire.h>

#include "enc_link.h"

/* ================= 配置区 ================= */
#define AS5600_ADDR         0x36u
#define AS5600_REG_STATUS   0x0Bu   /* bit5=MD 磁铁检测, bit4=ML 偏弱, bit3=MH 偏强 */
#define AS5600_REG_ANGLE    0x0Eu   /* 12 位角度, 高字节在前, 与 ESP32 原代码一致 */

#define ENC_I2C_HZ          100000u /* 与 ESP32 侧一样用 100 kHz, 长线更稳 */
#define ENC_SAMPLE_HZ       500u    /* 上报帧率; ESP32 侧按 500 Hz 设计(每 2 ms 一帧) */
#define ENC_SAMPLE_PERIOD_US (1000000u / ENC_SAMPLE_HZ)

#define ENC_STATUS_EVERY_N  10u     /* 每 10 帧(20 ms)刷新一次磁铁状态 */
#define ENC_DEBUG_PRINT     0       /* 0 = 关闭调试(USART2 只发协议帧); 1 = 从 Serial1(USART1 PA9) 输出, 需外接 USB-TTL */
#define ENC_DEBUG_PERIOD_MS 1000u   /* 调试统计行周期 (仅 ENC_DEBUG_PRINT=1 时有效) */

/* ================= 测试模式 (2026-12-16) =================
 * 1 = 预置测试帧: 不读 I2C(不碰 AS5600), 每帧固定发 A=2048 / B=1234,
 *     flags=A_OK|B_OK —— 专门用来验证 STM32→ESP32 的串口链路/协议/CRC,
 *     把"编码器接线问题"从链路里剥离出去。
 * 0 = 正常模式: 读两路 AS5600 真实角度。
 * 说明: 2026-12-16 已用真实帧验证过链路, 所以默认恢复为 0; 要再测预置帧改成 1 即可。 */
#define ENC_TEST_FRAME      0
#define TEST_RAW_A          2048u   /* 预置 A 路 raw: 2048 → 3.1416 rad (半圈) */
#define TEST_RAW_B          1234u   /* 预置 B 路 raw: 1234 → 1.8930 rad */

/* ================= 单路模式 (2026-12-16) =================
 * 1 = 只采 A 路(0 号电机): 完全不读 B 路 AS5600(I2C2), 帧里 B 填 0xFFFF、B_OK=0。
 *     只接了一路编码器时用这个 —— 否则每帧读 B 都要白等一次 I2C 超时(~100ms),
 *     帧率会从 500 掉到 ~10。
 * 0 = 两路都采 (A+B)。
 * 注意: ESP32 侧不用改 —— 它按帧里的 A_OK/B_OK 逐路判断, B 无效就显示 --。 */
#define ENC_A_ONLY          1   /* 1 = 只读 A 路 (当前只接了一路编码器, 2026-12-29); 两路都接后改回 0 */
#define ENC_I2C_RECOVER_AFTER 5u /* 连续读失败这么多帧后, 自动重新初始化 I2C1 把卡死的总线救回来 */

/* I2C 引脚 (BluePill) */
#define ENC_A_SDA_PIN       PB7
#define ENC_A_SCL_PIN       PB6
#define ENC_B_SDA_PIN       PB11
#define ENC_B_SCL_PIN       PB10

/* ================= 全局状态 ================= */
#if !ENC_TEST_FRAME
TwoWire Wire2(ENC_B_SDA_PIN, ENC_B_SCL_PIN);   /* I2C2: 第二路编码器 */
#endif

static uint8_t  g_seq       = 0;
static uint32_t g_last_us   = 0;
static uint32_t g_frame_cnt = 0;

/* 静默计数器: 读取失败次数 (调试时能看出接线问题) */
static uint32_t g_err_a = 0;
static uint32_t g_err_b = 0;
static uint32_t g_fail_a = 0;       /* A 路连续失败计数(用于触发 I2C 自动恢复) */
static uint32_t g_fail_b = 0;       /* B 路连续失败计数 */
static uint32_t g_recover_cnt = 0;  /* A 路 I2C 自动恢复次数 */
static uint32_t g_recover_b = 0;    /* B 路 I2C 自动恢复次数 */

/* 磁铁状态缓存 (每 ENC_STATUS_EVERY_N 帧刷新) */
static bool g_md_a    = false;
static bool g_warn_a  = false;
static bool g_md_b    = false;
static bool g_warn_b  = false;

#if ENC_DEBUG_PRINT
/* 最近一次成功读到的两路角度, 仅供调试打印 (协议帧里不需要) */
static uint16_t g_last_raw_a = 0u;
static uint16_t g_last_raw_b = 0u;
#endif

/* ================= 底层读取 ================= */
#if !ENC_TEST_FRAME

/**
 * 读一次角度寄存器。成功返回 true, raw 为 0..4095。
 * 失败时 raw 保持不变, 由调用者填 0xFFFF 哨兵值。
 */
static bool enc_read_angle(TwoWire &wire, uint16_t *raw)
{
    uint8_t buf[2];

    wire.beginTransmission((uint8_t)AS5600_ADDR);
    wire.write((uint8_t)AS5600_REG_ANGLE);
    if (wire.endTransmission(false) != 0u) {   /* 重复起始, 不释放总线 */
        return false;
    }

    if (wire.requestFrom((uint8_t)AS5600_ADDR, (size_t)2) != 2u) {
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
    if (wire.requestFrom((uint8_t)AS5600_ADDR, (size_t)1) != 1u) {
        return false;
    }
    st = (uint8_t)wire.read();

    *md   = ((st & 0x20u) != 0u);                 /* bit5 MD: 检测到合适磁铁 */
    *warn = ((st & 0x18u) != 0u) || !(*md);       /* bit4 ML 偏弱 / bit3 MH 偏强 / 无磁铁 */

    return true;
}

/**
 * I2C 自动恢复: A 路(I2C1) / B 路(I2C2) 连续读失败时, 重新初始化对应总线。
 * 目的: 12V/电机干扰可能把 AS5600 的 I2C 状态机打乱、SDA 被拉住,
 *       之后每次读都超时(约 100ms/次); Wire.end()+Wire.begin() 内部会
 *       跑 recoverBus()(SDA 为低时最多打 20 个 SCL 脉冲) 把总线释放出来, 不用手动断电。
 */
static void enc_i2c_recover(void)
{
    Wire.end();
    Wire.setSDA(ENC_A_SDA_PIN);
    Wire.setSCL(ENC_A_SCL_PIN);
    Wire.begin();
    Wire.setClock(ENC_I2C_HZ);
}

#if !ENC_A_ONLY
static void enc_i2c_recover_b(void)
{
    Wire2.end();
    Wire2.setSDA(ENC_B_SDA_PIN);
    Wire2.setSCL(ENC_B_SCL_PIN);
    Wire2.begin();
    Wire2.setClock(ENC_I2C_HZ);
}
#endif
#endif /* !ENC_TEST_FRAME */

/* ================= 一帧数据 ================= */

static void enc_poll_once(void)
{
    uint16_t raw_a = ENC_LINK_RAW_INVALID;
    uint16_t raw_b = ENC_LINK_RAW_INVALID;
    uint8_t  flags = 0u;

#if ENC_TEST_FRAME
    /* ---- 预置测试帧: 不读 I2C, 固定 A=2048 / B=1234, flags=A_OK|B_OK ---- */
    raw_a = TEST_RAW_A;
    raw_b = TEST_RAW_B;
    flags = ENC_LINK_FLAG_A_OK | ENC_LINK_FLAG_B_OK;
#if ENC_DEBUG_PRINT
    g_last_raw_a = raw_a;
    g_last_raw_b = raw_b;
#endif
#else
    /* ---- 两路角度: 每帧都读 ---- */
    if (enc_read_angle(Wire, &raw_a)) {
        flags |= ENC_LINK_FLAG_A_OK;
        g_fail_a = 0;
#if ENC_DEBUG_PRINT
        g_last_raw_a = raw_a;
#endif
    } else {
        g_err_a++;
        raw_a = ENC_LINK_RAW_INVALID;
        /* 连续失败 -> 自动重初始化 I2C1, 把可能被搞乱/拉死的总线救回来 */
        if (++g_fail_a >= ENC_I2C_RECOVER_AFTER) {
            g_fail_a = 0;
            g_recover_cnt++;
            enc_i2c_recover();
        }
    }

#if ENC_A_ONLY
    /* ---- 单路模式: 不读 B 路, 避免每帧等 I2C2 超时; raw_b 保持 0xFFFF, B_OK 不置位 ---- */
    raw_b = ENC_LINK_RAW_INVALID;
#else
    if (enc_read_angle(Wire2, &raw_b)) {
        flags |= ENC_LINK_FLAG_B_OK;
        g_fail_b = 0;
#if ENC_DEBUG_PRINT
        g_last_raw_b = raw_b;
#endif
    } else {
        g_err_b++;
        raw_b = ENC_LINK_RAW_INVALID;
        /* 连续失败 -> 自动重初始化 I2C2 (B 路) */
        if (++g_fail_b >= ENC_I2C_RECOVER_AFTER) {
            g_fail_b = 0;
            g_recover_b++;
            enc_i2c_recover_b();
        }
    }
#endif /* ENC_A_ONLY */

    /* ---- 磁铁状态: 低频刷新 ---- */
    if ((g_frame_cnt % ENC_STATUS_EVERY_N) == 0u) {
        enc_read_status(Wire,  &g_md_a, &g_warn_a);
#if !ENC_A_ONLY
        enc_read_status(Wire2, &g_md_b, &g_warn_b);
#endif
    }

    if (g_md_a)   { flags |= ENC_LINK_FLAG_A_MD; }
    if (g_md_b)   { flags |= ENC_LINK_FLAG_B_MD; }
    if (g_warn_a) { flags |= ENC_LINK_FLAG_A_WARN; }
    if (g_warn_b) { flags |= ENC_LINK_FLAG_B_WARN; }
#endif /* ENC_TEST_FRAME */

    /* ---- 组帧 + 发送(USART2 = 协议口, 带 TX 环形缓冲, 9 字节不会阻塞采样) ---- */
    uint8_t frame[ENC_LINK_FRAME_LEN];
    EncLink_Pack(frame, g_seq, flags, raw_a, raw_b);
    g_seq++;
    g_frame_cnt++;

    Serial2.write(frame, ENC_LINK_FRAME_LEN);
}

#if ENC_DEBUG_PRINT
/**
 * 1 Hz 统计行。刻意低频: 高频打印会占用 >2 ms 而拖垮 500 Hz 采样。
 */
static void enc_debug_stats(void)
{
    static uint32_t last_ms   = 0u;
    static uint32_t last_fcnt = 0u;
    static uint8_t  last_seq  = 0u;

    uint32_t now_ms = millis();
    if ((uint32_t)(now_ms - last_ms) < ENC_DEBUG_PERIOD_MS) {
        return;
    }
    last_ms = now_ms;

    Serial1.print("fps=");
    Serial1.print((unsigned long)(g_frame_cnt - last_fcnt));
    Serial1.print(" seq=");
    Serial1.print((unsigned int)last_seq);
    Serial1.print(" errA=");
    Serial1.print((unsigned long)g_err_a);
    Serial1.print(" errB=");
    Serial1.print((unsigned long)g_err_b);
    Serial1.print(" rawA=");
    Serial1.print((unsigned int)g_last_raw_a);
    Serial1.print(" rawB=");
    Serial1.print((unsigned int)g_last_raw_b);
    Serial1.print(" MD=");
    Serial1.print((int)g_md_a);
    Serial1.print((int)g_md_b);
    Serial1.print(" rec=");
    Serial1.print((unsigned long)g_recover_cnt);
    Serial1.print(" recB=");
    Serial1.println((unsigned long)g_recover_b);

    last_fcnt = g_frame_cnt;
    last_seq  = (uint8_t)(g_seq - 1u);
}
#endif

/* ================= 初始化 ================= */

#if !ENC_TEST_FRAME
static void enc_bus_begin(void)
{
    /* I2C1: 显式钉死引脚, 不依赖 board variant 的默认值 */
    Wire.setSDA(ENC_A_SDA_PIN);
    Wire.setSCL(ENC_A_SCL_PIN);
    Wire.begin();
    Wire.setClock(ENC_I2C_HZ);

    /* I2C2: 构造时已带上 PB11/PB10 (单路模式不初始化, 不碰 B 路引脚) */
#if !ENC_A_ONLY
    Wire2.begin();
    Wire2.setClock(ENC_I2C_HZ);
#endif
}
#endif /* !ENC_TEST_FRAME */

void setup(void)
{
    /* 协议口: USART2 PA2=TX / PA3=RX (2026-12-22 新板) @115200 8N1 → ESP32 GPIO41 */
    Serial2.begin(115200);

#if ENC_DEBUG_PRINT
    Serial1.begin(115200);   /* 调试口: USART1 PA9 = TX（需外接 USB-TTL 到 PA9/PA10） */
    Serial1.println();
    Serial1.println("STM32 encoder front-end boot");
    Serial1.println("[USART2] PA2(TX) -> ESP32 GPIO41(RX), 9-byte frame @ 500 Hz");
    Serial1.println("[USART1] PA9(TX) -> PC serial monitor (debug)");
#if ENC_TEST_FRAME
    Serial1.println("*** TEST FRAME mode: 不读 I2C, 固定发 A=2048 B=1234 flags=0x03 ***");
#else
    Serial1.println("NORMAL mode: reading AS5600 over I2C");
#endif
#endif

#if !ENC_TEST_FRAME
    enc_bus_begin();
#endif
    g_last_us = micros();

#if ENC_DEBUG_PRINT && !ENC_TEST_FRAME
    Serial1.println("I2C1 PB6/PB7 (enc A) + I2C2 PB10/PB11 (enc B) ready");
#endif
}

void loop(void)
{
    uint32_t now = micros();

    /* 用当前时刻做基准而非累加, 避免长时间运行后的相位漂移累积;
       若上一帧超时(比如 I2C 卡住), 这里直接以当前时刻重新起算, 不追帧。 */
    if ((uint32_t)(now - g_last_us) < ENC_SAMPLE_PERIOD_US) {
        return;
    }
    g_last_us = now;

    enc_poll_once();

#if ENC_DEBUG_PRINT
    enc_debug_stats();
#endif
}
