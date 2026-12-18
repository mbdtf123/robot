/**
 * @file main.cpp
 * @brief 2804 双电机同时闭环匀速（ESP32-S3）
 *
 * 两台电机同时跑速度环：
 *   0 号电机：相线 GPIO4/5/6，编码器 A（STM32 帧 enc0_raw / A_OK），标定值 POLAR_PAIRS / ELEC_ANGLE_OFFSET
 *   1 号电机：相线 GPIO16/17/18，编码器 B（STM32 帧 enc1_raw / B_OK），标定值 POLAR_PAIRS_1 / ELEC_ANGLE_OFFSET_1
 *   编码器数据经 UART1（RX=GPIO10, 115200）来自 STM32（ENC_SOURCE_UART=1）
 *
 * 流程：双路编码器自检 → motor_foc_init() → 两台同时速度环 → 每秒打印两路 → 到时/停转保护后停输出
 *
 * 注意：
 *   - STM32 必须先烧双路固件（ENC_A_ONLY=0），否则收不到帧 -> 不转（安全失败）
 *   - 标定 / 开环 / 单电机测试请用备份 main.cpp.motor1.bak（含 APP_MODE=2/7/4/6/1/0）
 *   - 控制循环 1 ms 忙等（esp_rom_delay_us），CPU0 空闲任务看门狗已在 sdkconfig 关闭
 */

// ================================================================
// 参数区 —— 改这里
// ================================================================
#define DUAL_TARGET_SPEED_0   2.0f   // 0 号电机目标速度 (rad/s)
#define DUAL_TARGET_SPEED_1   2.0f   // 1 号电机目标速度 (rad/s)；要差速就改这里
#define DUAL_RUN_SECONDS      30     // 运行时长 (秒)；0 = 一直运行（手动断电/复位才停）

#define DUAL_PROBE_SAMPLES    10     // 编码器探针采样次数 (每次间隔 100 ms)
#define DUAL_PROBE_INTERVAL_MS 100

#define STALL_STEP_MS         100    // 每 100 个循环检查一次停转
#define STALL_DELTA_RAD       0.05f  // 100 ms 内角度变化 < 0.05 rad 视为静止
#define STALL_WARN_MS         300    // 连续静止 >= 300 ms 报警一次
#define STALL_STOP_MS         3000   // 连续静止 >= 3 s -> 停掉两台电机

#define DUAL_LOG_EVERY_LOOPS  2000   // 每 2000 个循环(~2 s)打印一行；打印是阻塞的，别太频繁

#define CTRL_STEP_US          1000   // 控制周期 1 ms
// ================================================================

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

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "DUAL";

// ================================================================
// 每台电机的运行诊断状态
// ================================================================
typedef struct {
    float ang_last;      // 上次判断时的角度
    int   stall_ms;      // 连续静止累计（按循环次数折算的“毫秒”）
    int   stall_count;   // 停转告警次数
    bool  stall_logged;  // 本轮停转是否已报警
} motor_diag_t;

static motor_diag_t g_diag[2] = {};

// ================================================================
// 双路编码器自检（经 STM32 UART 帧）
// ================================================================
static bool enc_probe_both(void)
{
    ESP_LOGI(TAG, "--- 编码器自检 (双路, 经 STM32 UART) ---");

    if (!enc_init(0, ENCODER_I2C_SDA_GPIO_0, ENCODER_I2C_SCL_GPIO_0)) {
        ESP_LOGE(TAG, "enc_init 失败");
        return false;
    }

    int   ok0 = 0, ok1 = 0;
    float a0min = 99.0f, a0max = -99.0f;
    float a1min = 99.0f, a1max = -99.0f;

    for (int i = 0; i < DUAL_PROBE_SAMPLES; i++) {
        float a = enc_read_raw(0);
        float b = enc_read_raw(1);
        if (a >= 0.0f) { ok0++; if (a < a0min) a0min = a; if (a > a0max) a0max = a; }
        if (b >= 0.0f) { ok1++; if (b < a1min) a1min = b; if (b > a1max) a1max = b; }

        ESP_LOGI(TAG, "  [%02d] A=%8.3f rad  B=%8.3f rad  (-1 = 读取失败)",
                 i, (double)((a >= 0.0f) ? a : -1.0f), (double)((b >= 0.0f) ? b : -1.0f));
        vTaskDelay(pdMS_TO_TICKS(DUAL_PROBE_INTERVAL_MS));
    }

    ESP_LOGI(TAG, "A 路: %d/%d 有效, 角度 %.3f ~ %.3f rad", ok0, DUAL_PROBE_SAMPLES, (double)a0min, (double)a0max);
    ESP_LOGI(TAG, "B 路: %d/%d 有效, 角度 %.3f ~ %.3f rad", ok1, DUAL_PROBE_SAMPLES, (double)a1min, (double)a1max);

    if (ok0 == 0 && ok1 == 0) {
        ESP_LOGE(TAG, "两路编码器都无应答 -> 检查 STM32 是否在发帧 (UART/共地)、供电");
        return false;
    }
    if (ok0 == 0) ESP_LOGW(TAG, "A 路无效 -> 0 号电机不会转（先查 A 编码器/接线）");
    if (ok1 == 0) ESP_LOGW(TAG, "B 路无效 -> 1 号电机不会转（先查 B 编码器/接线）");
    return true;
}

// ================================================================
// 双电机同时速度环
// ================================================================
static void dual_speed_test(void)
{
    if (!enc_probe_both()) {
        ESP_LOGE(TAG, "编码器不可用, 中止");
        return;
    }

    motor_foc_init();
    motor_torque(0, 0.0f);
    motor_torque(1, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(50));

    motor_speed(0, DUAL_TARGET_SPEED_0);
    motor_speed(1, DUAL_TARGET_SPEED_1);

    ESP_LOGW(TAG, "=== 双电机速度环: M0=%.2f rad/s, M1=%.2f rad/s, %d 秒 ===",
             (double)DUAL_TARGET_SPEED_0, (double)DUAL_TARGET_SPEED_1, DUAL_RUN_SECONDS);
    ESP_LOGW(TAG, "  (1 ms 节拍; t=xx s 为实际秒数; 每 2 s 打印一行)");

    for (int m = 0; m < 2; m++) {
        g_diag[m].ang_last     = enc_get_cached_angle(m);
        g_diag[m].stall_ms     = 0;
        g_diag[m].stall_count  = 0;
        g_diag[m].stall_logged = false;
    }
    int i2c_bad[2] = {0, 0};

    const int total_ms = DUAL_RUN_SECONDS * 1000;
    bool stopped = false;
    int  ms = 0;

    // 1 ms 节拍对齐（两路 motor_update 的执行时间不占用额外周期）
    int64_t t_next = esp_timer_get_time();

    for (ms = 0; DUAL_RUN_SECONDS == 0 || ms < total_ms; ms++) {
        // ---- 两台电机各更新一次（同一 1 ms 节拍）----
        motor_update(0);
        motor_update(1);

        // ---- 用 esp_timer 对齐到下一个 1 ms 边界，避免周期被两路 update 拉长 ----
        t_next += CTRL_STEP_US;
        {
            int64_t now_us = esp_timer_get_time();
            if (now_us < t_next) {
                esp_rom_delay_us((uint32_t)(t_next - now_us));
            } else {
                t_next = now_us;   // 已经落后：重新对齐，不追帧
            }
        }

        // ---- 每 100 个循环: 停转判断（两台各自独立）----
        if ((ms % STALL_STEP_MS) == 0) {
            for (int m = 0; m < 2; m++) {
                float ang = enc_get_cached_angle(m);
                if (fabsf(ang - g_diag[m].ang_last) < STALL_DELTA_RAD) {
                    g_diag[m].stall_ms += STALL_STEP_MS;
                } else {
                    g_diag[m].stall_ms = 0;
                    g_diag[m].stall_logged = false;
                }
                g_diag[m].ang_last = ang;

                if (g_diag[m].stall_ms >= STALL_WARN_MS && !g_diag[m].stall_logged) {
                    g_diag[m].stall_logged = true;
                    g_diag[m].stall_count++;
                    ESP_LOGW(TAG, "!! 电机%d 停转#%d: t=%dms spd=%.2f ang=%.3f",
                             m, g_diag[m].stall_count, ms,
                             (double)enc_get_speed(m), (double)ang);
                }
            }
            if (g_diag[0].stall_ms >= STALL_STOP_MS || g_diag[1].stall_ms >= STALL_STOP_MS) {
                ESP_LOGE(TAG, "连续停转 >= %d ms -> 停止两台电机输出", STALL_STOP_MS);
                stopped = true;
                break;
            }
        }

        // ---- 每 200 个循环: 采 5 次编码器，看通信是否还活着 ----
        if ((ms % 200) == 0) {
            int ok0 = 0, ok1 = 0;
            for (int k = 0; k < 5; k++) {
                if (enc_read_raw(0) >= 0.0f) ok0++;
                if (enc_read_raw(1) >= 0.0f) ok1++;
            }
            if (ok0 < 5) i2c_bad[0]++;
            if (ok1 < 5) i2c_bad[1]++;
        }

        // ---- 每 DUAL_LOG_EVERY_LOOPS 个循环（约 2 s）: 打印两路状态 ----
        // 打印走 UART 是阻塞的（约 6~7 ms），所以故意不频繁；每秒角度差可用相邻两行算。
        if ((ms % DUAL_LOG_EVERY_LOOPS) == 0) {
            ESP_LOGI(TAG,
                     "t=%2ds | M0 spd=%5.2f ang=%.3f stall=%4d | M1 spd=%5.2f ang=%.3f stall=%4d",
                     ms / 1000,
                     (double)enc_get_speed(0), (double)enc_get_cached_angle(0), g_diag[0].stall_ms,
                     (double)enc_get_speed(1), (double)enc_get_cached_angle(1), g_diag[1].stall_ms);
        }
    }

    // ---- 停输出 ----
    motor_torque(0, 0.0f);
    motor_torque(1, 0.0f);

    ESP_LOGW(TAG, "--- 双电机测试结束 (%s): M0 停转 %d 次, M1 停转 %d 次, I2C 异常 %d/%d ---",
             stopped ? "停转保护" : "到时",
             g_diag[0].stall_count, g_diag[1].stall_count, i2c_bad[0], i2c_bad[1]);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}

// ================================================================
// 入口
// ================================================================
extern "C" void app_main(void)
{
    esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, ">>> 复位原因 = %d %s",
             (int)rr,
             (rr == ESP_RST_POWERON)  ? "(上电/手动复位, 正常)" :
             (rr == ESP_RST_BROWNOUT) ? "((!!) BROWNOUT 欠压掉电!!)" :
             (rr == ESP_RST_SW)       ? "(软件复位)" :
             (rr == ESP_RST_PANIC)    ? "((!!) PANIC 崩溃!!)" :
             (rr == ESP_RST_TASK_WDT) ? "((!!) 任务看门狗!!)" : "(其他)");

    ESP_LOGI(TAG, "=================================================");
    ESP_LOGI(TAG, " 2804 FOC 双电机   VBUS=%.1fV", (double)VBUS);
    ESP_LOGI(TAG, " 电机0: 相线 %d/%d/%d  编码器A  PP=%d  OFFSET=%.4f rad",
             MOTOR_PHASE_A_GPIO_0, MOTOR_PHASE_B_GPIO_0, MOTOR_PHASE_C_GPIO_0,
             POLAR_PAIRS, (double)ELEC_ANGLE_OFFSET);
    ESP_LOGI(TAG, " 电机1: 相线 %d/%d/%d  编码器B  PP=%d  OFFSET=%.4f rad",
             MOTOR_PHASE_A_GPIO_1, MOTOR_PHASE_B_GPIO_1, MOTOR_PHASE_C_GPIO_1,
             POLAR_PAIRS_1, (double)ELEC_ANGLE_OFFSET_1);
    ESP_LOGI(TAG, " 编码器: STM32 经 UART1 (RX=GPIO10, 115200), ENC_SOURCE_UART=%d", ENC_SOURCE_UART);
    ESP_LOGI(TAG, " 目标速度: M0=%.2f rad/s, M1=%.2f rad/s, 时长=%d 秒 (0=一直)",
             (double)DUAL_TARGET_SPEED_0, (double)DUAL_TARGET_SPEED_1, DUAL_RUN_SECONDS);
    ESP_LOGI(TAG, "=================================================");
    vTaskDelay(pdMS_TO_TICKS(500));

    dual_speed_test();
}
