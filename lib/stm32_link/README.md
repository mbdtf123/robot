# lib/stm32_link —— ESP32 ↔ STM32 纯文本 UART 通道（排障用，**未接入正式固件**）

## 它是什么

ESP32-S3 端的一层 UART 文本收发封装（`stm32_link_init/send/recv`）：不组帧、不校验、原样收发字符串。
它服务的是"先确认线接对没有"这一步：

- 用它前，STM32 侧烧 [stm32/examples/uart_text_link.cpp](../../stm32/examples/uart_text_link.cpp)（双串口文本互发）
- ESP32 侧用 [lib/examples/stm32_esp32_link.c](../examples/stm32_esp32_link.c)（整文件就是一个 `app_main`，复制成 `src/main.cpp` 用）
- 现象：ESP32 日志每秒 `[TX->STM32] hello #N`，STM32 的 PA2 调试口每秒 `[TX->ESP32] hello #N`，互看即链路通

## 为什么正式固件里"没用到"它

**编码器正式链路用的是 `lib/enc_link_uart`**（9 字节二进制帧：帧头 `A5 5A` + seq + flags + 两路 12 位角度 + CRC8，
500 Hz、非阻塞解析）。编码器数据对时序和校验的要求，文本通道做不到，所以不能用它承载角度。

关键约束：**UART1（GPIO11 TX / GPIO10 RX）同一时刻只能被一个库 `uart_driver_install`**。
`lib/stm32_link` 和 `lib/enc_link_uart` 都指向同一个 UART1，**运行时互斥**，谁先 init 谁占口，
同时初始化会因驱动重复安装而复位（见 `lib/uart_config/uart_config.h`）。

因此：

- 正式固件（`ENC_SOURCE_UART=1`）只链接 `enc_link_uart`，不调用 `stm32_link_*`
- 本库没有任何调用者 → PlatformIO 的依赖分析（LDF）不会把它编译进固件，**零 Flash/RAM 成本**
- 需要做文本排障时，把 STM32 换成文本示例固件、ESP32 换成 `lib/examples/stm32_esp32_link.c` 的 `app_main`，
  两边**都**不跑编码器链路，才不会抢 UART1

## 接口

```c
bool stm32_link_init(int uart_num, int tx_gpio, int rx_gpio, int baud); // 建议 UART_STM32_NUM/GPIO11/GPIO10/115200
int  stm32_link_send(const char *text);                                  // 返回写入字节数, <0 失败
int  stm32_link_recv(char *buf, int max_len);                            // 非阻塞, 返回读到的字节数
```

## 相关文件

| 文件 | 说明 |
|---|---|
| `stm32_link.h/.c` | 本库（ESP32 端文本收发） |
| `../examples/stm32_esp32_link.c` | 双端文本互发示例（ESP32 端） |
| `../../stm32/examples/uart_text_link.cpp` | 双端文本互发示例（STM32 端） |
| `../enc_link_uart/` | **正式**编码器帧接收库（不要与本库同时初始化 UART1） |
