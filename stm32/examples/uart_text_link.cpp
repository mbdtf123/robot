/**
 * @file main.cpp
 * @brief STM32F103C8T6 双串口双向通信测试
 *
 * 串口分配:
 *   USART1  PA9(TX) / PA10(RX)  <->  ESP32 UART1  GPIO10(RX) / GPIO11(TX)
 *   USART2  PA2(TX) / PA3(RX)   <->  电脑 USB-TTL（串口调试助手）
 *   两路都是 115200 8N1，必须共地。
 *
 * 功能:
 *   1. 每 1 秒向 ESP32 发一条 "STM32->ESP32 hello #N"
 *   2. 收到 ESP32 发来的消息 -> 原样转发到电脑串口，串口助手里能看到
 *   3. 电脑串口助手里敲的内容 -> 原样转发给 ESP32（方便手动测试）
 *
 * 现象:
 *   电脑串口助手（接 PA2/PA3）能看到:
 *     [TX->ESP32] hello #0
 *     ESP32->STM32 hello #0        <- 来自 ESP32 的消息
 *   同时 ESP32 日志口能看到:
 *     [RX<-STM32] STM32->ESP32 hello #0
 */

#include <Arduino.h>

#define LINK_BAUD          115200
#define SEND_PERIOD_MS     1000

static uint32_t g_seq       = 0;
static uint32_t g_last_send = 0;

void setup(void)
{
    Serial1.begin(LINK_BAUD);   /* USART1: PA9/PA10 -> ESP32 */
    Serial2.begin(LINK_BAUD);   /* USART2: PA2/PA3  -> PC 串口助手 */

    Serial2.println();
    Serial2.println("=== STM32 dual-UART link ===");
    Serial2.println("[USART1] PA9(TX)/PA10(RX) <-> ESP32 GPIO10/11");
    Serial2.println("[USART2] PA2(TX)/PA3(RX)  <-> PC serial monitor");
    Serial2.println("----------------------------");
}

void loop(void)
{
    uint32_t now = millis();

    /* 1) 定时向 ESP32 发消息 */
    if ((now - g_last_send) >= SEND_PERIOD_MS) {
        g_last_send = now;

        Serial1.print("STM32->ESP32 hello #");
        Serial1.println(g_seq);

        Serial2.print("[TX->ESP32] hello #");
        Serial2.println(g_seq);

        g_seq++;
    }

    /* 2) ESP32 -> STM32: 收到什么就原样给电脑看 */
    while (Serial1.available() > 0) {
        int c = Serial1.read();
        if (c >= 0) {
            Serial2.write((uint8_t)c);
        }
    }

    /* 3) 电脑 -> STM32: 串口助手敲的内容转发给 ESP32 */
    while (Serial2.available() > 0) {
        int c = Serial2.read();
        if (c >= 0) {
            Serial1.write((uint8_t)c);
        }
    }
}