/**
 * @file main.cpp
 * @brief 2804 双电机：测试 motor_torque() 与 motor_speed() 是否生效（ESP32-S3）
 *
 * 流程：
 *   0) 双路编码器自检（A/B 经 STM32 UART 帧）
 *   1) motor_foc_init()
 *   2) 【测 motor_torque】两台都设为 torque=0.10（Uq≈0.8V）跑 1.5 s → 看 ang 是否持续增大
 *   3) 撤力矩，自由滑行 0.5 s
 *   4) 【测 motor_speed】两台都设目标 2.0 rad/s 跑 8 s → 看 ang 每秒 +≈2.0 rad、Uq 很小
 *   5) 停输出 + 打印汇总
 *
 * 日志里每行都带 M0 / M1（两台电机），单位：ang=弧度, spd=rad/s, Uq=伏特。
 * 判读：
 *   - motor_torque 生效：阶段 2 里 ang 明显增大（静止→加速到十几 rad/s），Uq≈±0.8V
 *   - motor_speed  生效：阶段 4 里 ang 每隔 1000 ms 增加 ≈2.0 rad（跨 2π 会跳回），Uq 只有零点几伏
 *   - 都不动：先查 12V、相线、编码器探针（A/B 应为 9/10 有效）
 *
 * 其他版本（都在 lib/examples/ 下，复制回本文件即可）：
 *   - motor_both.cpp   : 双电机同时速度环（带 1 ms 节拍对齐、停转保护、日志降频）
 *   - Motor_test.cpp   : 单电机全套（APP_MODE=2 标定 / 7 开环 / 4 逐相 / 6 静态 / 1 自检 / 0 只看编码器）
 */

// ================================================================
// 参数区 —— 改这里
// ================================================================
#define TORQUE_TEST_VALUE     0.10f   // 归一化 [-1, 1]；实际 Uq = 值 × TORQUE_MAX_V(8V) = 0.8V
#define TORQUE_TEST_MS        1500    // motor_torque 阶段时长 (ms)
#define TORQUE_ZERO_MS        500     // 撤力矩后滑行时长 (ms)

#define SPEED_TEST_VALUE      2.0f    // motor_speed 阶段目标速度 (rad/s)，两台相同
#define SPEED_TEST_MS         8000    // motor_speed 阶段时长 (ms)

#define CTRL_STEP_US          1000    // 控制周期 1 ms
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

static const char *TAG = "TEST_API";

// ================================================================
// 1 ms 节拍对齐（两路 motor_update 的执行时间不额外占用周期）
// ================================================================
static void pace_1ms(int64_t *t_next)
{
    *t_next += CTRL_STEP_US;
    int64_t now = esp_timer_get_time();
    if (now < *t_next) {
        esp_rom_delay_us((uint32_t)(*t_next - now));
    } else {
        *t_next = now;   // 落后：重新对齐，不追帧
    }
}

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

    int ok0 = 0, ok1 = 0;

    for (int i = 0; i < 10; i++) {
        float a = enc_read_raw(0);
        float b = enc_read_raw(1);
        if (a >= 0.0f) ok0++;
        if (b >= 0.0f) ok1++;
        ESP_LOGI(TAG, "  [%02d] A=%8.3f rad  B=%8.3f rad  (-1 = 读取失败)",
                 i, (double)((a >= 0.0f) ? a : -1.0f), (double)((b >= 0.0f) ? b : -1.0f));
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    ESP_LOGI(TAG, "A 路: %d/10 有效    B 路: %d/10 有效", ok0, ok1);

    if (ok0 == 0 && ok1 == 0) {
        ESP_LOGE(TAG, "两路编码器都无应答 -> 检查 STM32 是否在发帧 (UART/共地)、供电");
        return false;
    }
    if (ok0 == 0) ESP_LOGW(TAG, "A 路无效 -> 0 号电机不会正常转");
    if (ok1 == 0) ESP_LOGW(TAG, "B 路无效 -> 1 号电机不会正常转");
    return true;
}

// ================================================================
// 测试主体：先 motor_torque，再 motor_speed
// ================================================================
static void test_motor_apis(void)
{
    if (!enc_probe_both()) {
        ESP_LOGE(TAG, "编码器不可用, 中止");
        return;
    }

    motor_foc_init();
    motor_torque(0, 0.0f);
    motor_torque(1, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(100));

    int64_t t_next = esp_timer_get_time();

    // ============================================================
    // 1) motor_torque(id, torque)：给归一化力矩，直接输出电压
    // ============================================================
    ESP_LOGW(TAG, "--- [1/2] motor_torque: 两台 torque=%.2f (Uq≈%.2fV), %d ms ---",
             (double)TORQUE_TEST_VALUE, (double)(TORQUE_TEST_VALUE * TORQUE_MAX_V), TORQUE_TEST_MS);
    motor_torque(0, TORQUE_TEST_VALUE);
    motor_torque(1, TORQUE_TEST_VALUE);

    for (int ms = 0; ms < TORQUE_TEST_MS; ms++) {
        motor_update(0);
        motor_update(1);
        pace_1ms(&t_next);

        if ((ms % 500) == 0) {
            ESP_LOGI(TAG, "  torque t=%4dms | M0 ang=%.3f spd=%6.2f Uq=%+5.2fV | M1 ang=%.3f spd=%6.2f Uq=%+5.2fV",
                     ms,
                     (double)enc_get_cached_angle(0), (double)enc_get_speed(0), (double)motor_get_uq(0),
                     (double)enc_get_cached_angle(1), (double)enc_get_speed(1), (double)motor_get_uq(1));
        }
    }

    // 撤力矩，滑行 0.5 s
    motor_torque(0, 0.0f);
    motor_torque(1, 0.0f);
    for (int ms = 0; ms < TORQUE_ZERO_MS; ms++) {
        motor_update(0);
        motor_update(1);
        pace_1ms(&t_next);
    }
    ESP_LOGI(TAG, "  [判读] ang 应持续增大、Uq≈±%.2fV -> motor_torque 生效",
             (double)(TORQUE_TEST_VALUE * TORQUE_MAX_V));

    // ============================================================
    // 2) motor_speed(id, target_speed)：速度环，目标 rad/s
    // ============================================================
    ESP_LOGW(TAG, "--- [2/2] motor_speed: 两台目标 %.2f rad/s, %d ms ---",
             (double)SPEED_TEST_VALUE, SPEED_TEST_MS);
    motor_speed(0, SPEED_TEST_VALUE);
    motor_speed(1, SPEED_TEST_VALUE);

    for (int ms = 0; ms < SPEED_TEST_MS; ms++) {
        motor_update(0);
        motor_update(1);
        pace_1ms(&t_next);

        if ((ms % 1000) == 0) {
            ESP_LOGI(TAG, "  speed  t=%4dms | M0 ang=%.3f spd=%5.2f Uq=%+5.2fV | M1 ang=%.3f spd=%5.2f Uq=%+5.2fV",
                     ms,
                     (double)enc_get_cached_angle(0), (double)enc_get_speed(0), (double)motor_get_uq(0),
                     (double)enc_get_cached_angle(1), (double)enc_get_speed(1), (double)motor_get_uq(1));
        }
    }

    motor_torque(0, 0.0f);
    motor_torque(1, 0.0f);

    ESP_LOGI(TAG, "  [判读] ang 每 1000ms 增加 ≈%.1f rad、Uq 很小 -> motor_speed 生效 (spd 单帧噪声大, 以 ang 为准)",
             (double)SPEED_TEST_VALUE);
    ESP_LOGW(TAG, "--- 测试结束, 已停止输出 ---");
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
    ESP_LOGI(TAG, " 2804 FOC 双电机 接口测试   VBUS=%.1fV", (double)VBUS);
    ESP_LOGI(TAG, " 电机0: 相线 %d/%d/%d  编码器A  PP=%d  OFFSET=%.4f rad",
             MOTOR_PHASE_A_GPIO_0, MOTOR_PHASE_B_GPIO_0, MOTOR_PHASE_C_GPIO_0,
             POLAR_PAIRS, (double)ELEC_ANGLE_OFFSET);
    ESP_LOGI(TAG, " 电机1: 相线 %d/%d/%d  编码器B  PP=%d  OFFSET=%.4f rad",
             MOTOR_PHASE_A_GPIO_1, MOTOR_PHASE_B_GPIO_1, MOTOR_PHASE_C_GPIO_1,
             POLAR_PAIRS_1, (double)ELEC_ANGLE_OFFSET_1);
    ESP_LOGI(TAG, " 编码器: STM32 经 UART1 (RX=GPIO10, 115200), ENC_SOURCE_UART=%d, FOC_DEBUG_PRINT=%d",
             ENC_SOURCE_UART, FOC_DEBUG_PRINT);
    ESP_LOGI(TAG, " 测试: motor_torque(%.2f × 两台 × %dms) -> motor_speed(%.2f rad/s × 两台 × %dms)",
             (double)TORQUE_TEST_VALUE, TORQUE_TEST_MS, (double)SPEED_TEST_VALUE, SPEED_TEST_MS);
    ESP_LOGI(TAG, "=================================================");
    vTaskDelay(pdMS_TO_TICKS(500));

    test_motor_apis();
}
