/**
 * @file main.cpp
 * @brief PC13 LED 闪烁测试（由 CubeMX 工程改写为 Arduino 风格）
 *
 * 原 CubeMX 代码做的事:
 *   系统时钟用 HSI, MX_GPIO_Init() 配置 PC13, 然后 while(1) 里每 500 ms
 *   翻转一次 PC13 (BluePill 板载 LED)。
 *
 * 改写映射 (CubeMX -> Arduino):
 *   1. int main() + HAL_Init() + SystemClock_Config()
 *        -> Arduino 框架启动时自动完成 (STM32duino 默认时钟源就是 HSI,
 *           与原来一致), 不用自己写
 *   2. MX_GPIO_Init() 里只配置了 PC13 输出
 *        -> pinMode(PC13, OUTPUT)
 *   3. HAL_Delay(500)
 *        -> delay(500)
 *   4. HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13)
 *        -> digitalWrite(PC13, !digitalRead(PC13))
 *           (Arduino STM32 核心也有 digitalToggle(PC13), 这里用读写取反最直观)
 *   5. while(1) { ... }
 *        -> loop() { ... }  (Arduino 框架会无限循环调用 loop)
 *   6. Error_Handler() / assert_failed()
 *        -> CubeMX 的模板代码, 不需要
 *
 * 验证现象: BluePill 板载 LED (PC13, 低电平点亮) 以约 1 秒周期闪烁。
 */

#include <Arduino.h>

#define LED_PIN     PC13        /* BluePill 板载 LED, 低电平点亮 */

void setup(void)
{
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);    /* 初始熄灭 (低电平点亮) */
}

void loop(void)
{
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));   /* 每 500 ms 翻转一次 */
    delay(500);
}
