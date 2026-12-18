/**
 * @file main.cpp
 * @brief ESP32-S3：STM32 编码器帧接收 / 匀速旋转
 *
 * 模式由最上面的 MOTOR_ENABLE 决定:
 *   MOTOR_ENABLE = 0 (当前默认): 链路测试 —— 只收 STM32 帧并打印, 不初始化电机/PWM, 电机完全不参与
 *   MOTOR_ENABLE = 1          : 匀速旋转 —— 收帧 → 速度环 → 电机 0, 带断流保护
 *
 * 数据流:
 *   AS5600 A/B ──I2C──> STM32F103C8T6 ──USART1 PA9(TX)──> ESP32 GPIO10(RX)
 *                                                          │ lib/enc_link_uart 收帧(500Hz)
 *   MOTOR_ENABLE=1 → FOC 速度环 motor_speed(2.0 rad/s) → SVPWM → 电机 0
 *   MOTOR_ENABLE=0 → 只打印: frames/crc_err/seq/flags + 两路 raw/弧度/rx_age
 *
 * 接线(必须共地):
 *   STM32 PA9(TX) -> ESP32 GPIO10(RX)   115200 8N1
 *   电机 0 三相   -> ESP32 GPIO4/5/6 ; 驱动板 VM=12V, EN=3.3V   (仅 MOTOR_ENABLE=1 时用)
 *
 * 链路测试正常现象(STM32 的 ENC_TEST_FRAME=1 发预置帧 A=2048/B=1234/flags=0x03):
 *   link: frames=2500 (+500/s) crc_err=0 seq=.. flags=0x03 [A_OK=1 B_OK=1] | A: raw=2048 ang=3.142 rad  B: raw=1234 ang=1.893 rad  rx_age=1ms
 */

#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "esp_hw_link.h"
#include "foc_config.h"

#if ENC_SOURCE_UART
#include "enc_link_uart.h"   // 链路统计: 帧数 / CRC 错误 / flags / seq / 最后收帧时刻
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "MAIN";

/* ================= 参数区 ================= */
#define MOTOR_ENABLE          1         /* 0=只收帧打印(电机不参与); 1=收帧+匀速旋转 */
#define MOTOR_ID              0         /* 控制 0 号电机 (A 路编码器) */
#define TARGET_SPEED_RAD_S    2.0f      /* 匀速目标 (rad/s), 正负决定转向 */
#define CTRL_STEP_US          1000      /* 控制周期 1 ms (仅 MOTOR_ENABLE=1) */
#define PRINT_PERIOD_MS       500       /* 状态打印周期 */
#define ENC_WAIT_TIMEOUT_MS   3000      /* 上电等第一帧有效角度(及运行中重连)的超时 */
#define ENC_LOST_TIMEOUT_MS   100       /* 运行中连续这么久没有有效角度 -> 停输出 (500Hz 下=丢 50 帧) */
#define RUN_SECONDS           0         /* 0 = 一直匀速转; >0 = 转这么多秒后停机 */
#define USE_CLOSED_LOOP       1         /* 1 = 速度环(用编码器, 推荐); 0 = 开环匀速(不依赖编码器) */

/* ================= 小工具 ================= */
static const char *enc_source_name(void)
{
#if ENC_SOURCE_UART
    return "STM32 UART";
#else
    return "ESP32 I2C";
#endif
}

/* 取最新一帧里的两路原始角度(raw 0..4095), 打印用 */
static void get_latest_raw(uint16_t *raw_a, bool *ok_a, uint16_t *raw_b, bool *ok_b)
{
    *raw_a = 0xFFFFu;
    *raw_b = 0xFFFFu;
    *ok_a  = false;
    *ok_b  = false;

#if ENC_SOURCE_UART
    *ok_a = enc_uart_get_raw(0, raw_a);
    *ok_b = enc_uart_get_raw(1, raw_b);
#else
    /* I2C 模式: 没有原始值接口, 用缓存角度反算 raw 仅作显示 */
    float a0 = enc_get_cached_angle(0);
    float a1 = enc_read_raw(1);
    if (a0 >= 0.0f) { *ok_a = true; *raw_a = (uint16_t)(a0 * 4096.0f / (2.0f * (float)M_PI) + 0.5f); }
    if (a1 >= 0.0f) { *ok_b = true; *raw_b = (uint16_t)(a1 * 4096.0f / (2.0f * (float)M_PI) + 0.5f); }
#endif
}

#if !MOTOR_ENABLE
/* ================= 链路测试模式: 只收帧/打印, 不碰电机 ================= */
static void link_test_loop(void)
{
    int64_t  start_us   = esp_timer_get_time();
    int64_t  last_print = start_us;
    uint32_t last_fc    = 0;

    ESP_LOGI(TAG, "只接收 STM32 帧: 不初始化电机、不输出 PWM (电机完全不参与)");

    while (1) {
        int64_t now_us = esp_timer_get_time();

        /* 非阻塞收帧: 把串口 RX 缓冲里的字节取出来, 走滑动窗口 + 帧头 + CRC 解析 */
        enc_uart_poll();

        if ((now_us - last_print) >= (int64_t)PRINT_PERIOD_MS * 1000) {
            uint32_t fc  = enc_uart_frame_count();
            uint32_t fps = (fc - last_fc) * 1000u / (uint32_t)PRINT_PERIOD_MS;   /* 换算成"帧/秒" */

            last_print = now_us;
            last_fc    = fc;

#if ENC_SOURCE_UART
            {
                uint16_t raw_a, raw_b;
                bool     ok_a, ok_b;
                float    ang_a, ang_b;
                char     a_raw_s[8], b_raw_s[8];
                uint8_t  flags   = enc_uart_get_flags();
                int64_t  rx_us   = enc_uart_last_rx_us();
                long long age_ms = (rx_us > 0) ? (long long)((now_us - rx_us) / 1000) : -1LL;

                get_latest_raw(&raw_a, &ok_a, &raw_b, &ok_b);
                ang_a = ok_a ? (float)raw_a * 2.0f * (float)M_PI / 4096.0f : -1.0f;
                ang_b = ok_b ? (float)raw_b * 2.0f * (float)M_PI / 4096.0f : -1.0f;

                if (ok_a) snprintf(a_raw_s, sizeof(a_raw_s), "%4u", (unsigned)raw_a);
                else      snprintf(a_raw_s, sizeof(a_raw_s), "  --");
                if (ok_b) snprintf(b_raw_s, sizeof(b_raw_s), "%4u", (unsigned)raw_b);
                else      snprintf(b_raw_s, sizeof(b_raw_s), "  --");

                ESP_LOGI(TAG,
                         "link: frames=%lu (+%lu/s) crc_err=%lu seq=%u flags=0x%02X [A_OK=%d B_OK=%d] | A: raw=%s ang=%6.3f rad  B: raw=%s ang=%6.3f rad  rx_age=%lldms",
                         (unsigned long)fc, (unsigned long)fps,
                         (unsigned long)enc_uart_crc_error_count(),
                         (unsigned)enc_uart_get_seq(),
                         (unsigned)flags,
                         (int)((flags & ENC_LINK_FLAG_A_OK) != 0u),
                         (int)((flags & ENC_LINK_FLAG_B_OK) != 0u),
                         a_raw_s, (double)ang_a,
                         b_raw_s, (double)ang_b,
                         age_ms);
            }
#else
            {
                float ang_a = enc_get_cached_angle(0);
                float ang_b = enc_read_raw(1);
                ESP_LOGI(TAG, "t=%5.1fs  A ang=%.3f rad  B ang=%.3f rad",
                         (double)(now_us - start_us) * 1e-6, (double)ang_a, (double)ang_b);
            }
#endif
        }

        /* 这次不跑控制环, 1ms 轮询一次即可 (500Hz 帧不会撑爆 512 字节 RX 缓冲) */
        esp_rom_delay_us(1000);
    }
}
#endif /* !MOTOR_ENABLE */

extern "C" void app_main(void)
{
    /* ---- 0) 启动信息 ---- */
    esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "=================================================");
#if MOTOR_ENABLE
    ESP_LOGW(TAG, " ESP32-S3 主控: 匀速旋转 + STM32 编码器反馈");
    ESP_LOGW(TAG, " 目标速度=%.2f rad/s  电机=%d  编码器来源=%s",
             (double)TARGET_SPEED_RAD_S, MOTOR_ID, enc_source_name());
#else
    ESP_LOGW(TAG, " ESP32-S3: STM32 编码器链路测试 (电机不参与)");
    ESP_LOGW(TAG, " 编码器来源=%s  预期每 %d ms 打印一次帧统计与两路角度",
             enc_source_name(), PRINT_PERIOD_MS);
#endif
    ESP_LOGW(TAG, " 复位原因=%d", (int)rr);
#if ENC_SOURCE_UART
    ESP_LOGW(TAG, " 编码器接线: STM32 PA9(TX) -> ESP32 GPIO%d(RX), 115200, 必须共地",
             ENC_UART_RX_GPIO);
#else
    ESP_LOGW(TAG, " 编码器接线: AS5600 SDA=GPIO%d SCL=GPIO%d",
             ENCODER_I2C_SDA_GPIO_0, ENCODER_I2C_SCL_GPIO_0);
#endif
    ESP_LOGW(TAG, "=================================================");

    /* ---- 1) 编码器/串口初始化 (UART 模式下内部就是装 UART1 收帧) ---- */
    if (!enc_init(MOTOR_ID, ENCODER_I2C_SDA_GPIO_0, ENCODER_I2C_SCL_GPIO_0)) {
        ESP_LOGE(TAG, "enc_init 失败: 编码器链路初始化不了, 中止");
        return;
    }

#if !MOTOR_ENABLE
    link_test_loop();     /* 只收帧打印, 不返回 */
#else
#if USE_CLOSED_LOOP
    /* ---- 2) 等 STM32 第一帧有效角度 ---- */
    ESP_LOGI(TAG, "等待 STM32 编码器帧 ...");
    {
        int64_t t0  = esp_timer_get_time();
        bool    got = false;

        while ((esp_timer_get_time() - t0) < (int64_t)ENC_WAIT_TIMEOUT_MS * 1000) {
            if (enc_read_raw(MOTOR_ID) >= 0.0f) {
                got = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }

        if (!got) {
#if ENC_SOURCE_UART
            ESP_LOGE(TAG, "超时: 没收到有效编码器角度 (frames=%lu crc_err=%lu)",
                     (unsigned long)enc_uart_frame_count(),
                     (unsigned long)enc_uart_crc_error_count());
            ESP_LOGE(TAG, "  -> 检查: STM32 是否烧了编码器固件(stm32/src/main.cpp)、PA9->GPIO%d、共地、115200",
                     ENC_UART_RX_GPIO);
#else
            ESP_LOGE(TAG, "超时: 没读到 AS5600, 检查 SDA/SCL/供电/上拉/磁铁");
#endif
            ESP_LOGE(TAG, "未驱动电机; 停机等待 (复位后重试)");
            while (1) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }
    }
#if ENC_SOURCE_UART
    ESP_LOGI(TAG, "链路就绪: frames=%lu crc_err=%lu flags=0x%02X",
             (unsigned long)enc_uart_frame_count(),
             (unsigned long)enc_uart_crc_error_count(),
             (unsigned)enc_uart_get_flags());
#else
    ESP_LOGI(TAG, "编码器就绪");
#endif
#endif /* USE_CLOSED_LOOP */

    /* ---- 3) 电机初始化, 进入匀速模式 ---- */
    motor_foc_init();
    motor_torque(MOTOR_ID, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(200));

#if USE_CLOSED_LOOP
    motor_speed(MOTOR_ID, TARGET_SPEED_RAD_S);
    ESP_LOGW(TAG, "开始匀速旋转(速度环闭环): %.2f rad/s", (double)TARGET_SPEED_RAD_S);
#else
    motor_openloop_voltage(MOTOR_ID, 2.5f);
    motor_speed_openloop(MOTOR_ID, TARGET_SPEED_RAD_S);
    ESP_LOGW(TAG, "开始匀速旋转(开环, 不依赖编码器): %.2f rad/s", (double)TARGET_SPEED_RAD_S);
#endif

    /* ---- 4) 控制循环 ---- */
    int64_t now_us     = esp_timer_get_time();
    int64_t start_us   = now_us;
    int64_t last_print = now_us;
#if USE_CLOSED_LOOP
    int64_t last_ok_us = now_us;    /* 最近一次收到"有效角度"的时刻 */
#if ENC_SOURCE_UART
    uint32_t last_fc   = 0;         /* 上次看到的帧计数, 用来判断有没有新帧 */
#endif
    bool    running    = true;      /* 当前是否处于速度环输出状态 */
#endif

    while (1) {
        now_us = esp_timer_get_time();

        /* 4.1 控制更新: 内部 enc_update(0) + 速度/力矩计算 + SVPWM 输出 */
        motor_update(MOTOR_ID);

#if USE_CLOSED_LOOP
        /* 4.2 判断编码器角度是否"新鲜": 必须收到新帧且 A 路读取成功 */
        bool fresh = false;
#if ENC_SOURCE_UART
        {
            uint32_t fc = enc_uart_frame_count();
            if (fc != last_fc) {                 /* 有新帧到达 */
                uint16_t raw_a;
                last_fc = fc;
                if (enc_uart_get_raw(MOTOR_ID, &raw_a)) {
                    last_ok_us = now_us;         /* 本帧 A 路有效 */
                }
            }
            fresh = (now_us - last_ok_us) < (int64_t)ENC_LOST_TIMEOUT_MS * 1000;
        }
#else
        fresh = (enc_read_raw(MOTOR_ID) >= 0.0f);
        if (fresh) last_ok_us = now_us;
        fresh = (now_us - last_ok_us) < (int64_t)ENC_LOST_TIMEOUT_MS * 1000;
#endif

        /* 4.3 断流保护: 角度冻结时速度环会一直加电压 -> 停输出; 帧恢复后自动重进速度环 */
        if (!fresh && running) {
            running = false;
            motor_torque(MOTOR_ID, 0.0f);
#if ENC_SOURCE_UART
            ESP_LOGE(TAG, "编码器断流 >%d ms -> 停止输出, 等待恢复 (frames=%lu)",
                     ENC_LOST_TIMEOUT_MS, (unsigned long)enc_uart_frame_count());
#else
            ESP_LOGE(TAG, "编码器读取失败 >%d ms -> 停止输出, 等待恢复", ENC_LOST_TIMEOUT_MS);
#endif
        } else if (fresh && !running) {
            running = true;
            motor_speed(MOTOR_ID, TARGET_SPEED_RAD_S);
            ESP_LOGW(TAG, "编码器恢复 -> 重新进入速度环 (%.2f rad/s)", (double)TARGET_SPEED_RAD_S);
        }
#endif /* USE_CLOSED_LOOP */

        /* 4.4 定时打印: 两路角度 + 实际速度 + Uq + 链路统计 */
        if ((now_us - last_print) >= (int64_t)PRINT_PERIOD_MS * 1000) {
            uint16_t raw_a, raw_b;
            bool     ok_a, ok_b;
            float    ang_a, ang_b;
            float    spd = enc_get_speed(MOTOR_ID);
            float    uq  = motor_get_uq(MOTOR_ID);

            last_print = now_us;
            get_latest_raw(&raw_a, &ok_a, &raw_b, &ok_b);
            ang_a = ok_a ? (float)raw_a * 2.0f * (float)M_PI / 4096.0f : -1.0f;
            ang_b = ok_b ? (float)raw_b * 2.0f * (float)M_PI / 4096.0f : -1.0f;

#if ENC_SOURCE_UART
            {
                char a_raw_s[8], b_raw_s[8];

                if (ok_a) snprintf(a_raw_s, sizeof(a_raw_s), "%4u", (unsigned)raw_a);
                else      snprintf(a_raw_s, sizeof(a_raw_s), "  --");
                if (ok_b) snprintf(b_raw_s, sizeof(b_raw_s), "%4u", (unsigned)raw_b);
                else      snprintf(b_raw_s, sizeof(b_raw_s), "  --");

                ESP_LOGI(TAG,
                         "t=%5.1fs  A: raw=%s ang=%6.3f rad  B: raw=%s ang=%6.3f rad  spd=%5.2f  Uq=%.2fV  frames=%lu crc_err=%lu flags=0x%02X",
                         (double)(now_us - start_us) * 1e-6,
                         a_raw_s, (double)ang_a,
                         b_raw_s, (double)ang_b,
                         (double)spd, (double)uq,
                         (unsigned long)enc_uart_frame_count(),
                         (unsigned long)enc_uart_crc_error_count(),
                         (unsigned)enc_uart_get_flags());
            }
#else
            ESP_LOGI(TAG,
                     "t=%5.1fs  A ang=%.3f rad  B ang=%.3f rad  spd=%.2f  Uq=%.2fV",
                     (double)(now_us - start_us) * 1e-6,
                     (double)ang_a, (double)ang_b, (double)spd, (double)uq);
#endif
        }

#if RUN_SECONDS > 0
        /* 4.5 运行时长限制 (RUN_SECONDS=0 时一直转) */
        if ((now_us - start_us) >= (int64_t)RUN_SECONDS * 1000000) {
            motor_torque(MOTOR_ID, 0.0f);
            ESP_LOGW(TAG, "已运行 %d 秒, 停止输出", RUN_SECONDS);
            while (1) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }
#endif

        /* 4.6 1ms 节拍 (忙等, 与库设计一致; 实际周期约 1.2~1.5ms) */
        esp_rom_delay_us(CTRL_STEP_US);
    }
#endif /* MOTOR_ENABLE */
}
