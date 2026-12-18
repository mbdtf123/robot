# stm32/examples —— 归档的小测试程序

本目录**不参与 PlatformIO 编译**（`stm32/platformio.ini` 只编译 `src/`）。
这里存放从 `src/main.cpp` 换下来的历史测试代码，需要时临时拷回去用。

| 文件 | 内容 | 用途 |
|---|---|---|
| `uart_text_link.cpp` | 双串口文本互发测试 | STM32 每秒向 ESP32 发 `STM32->ESP32 hello #N`，ESP32 回发一条，同时把两边内容从 PA2 转发到电脑串口助手。只验证接线/波特率/共地，不读编码器。 |
| `led_blink.cpp` | PC13 LED 闪烁 | 最小上电验证（板子活着、烧录成功），约 1 s 周期闪。 |

## 怎么用

1. 备份当前固件（`stm32/src/main.cpp` 即编码器前端，别直接覆盖丢掉了；也可以直接 `git checkout` 找回）。
2. 把想跑的文件复制成 `stm32/src/main.cpp`：

   ```powershell
   Copy-Item stm32\examples\uart_text_link.cpp stm32\src\main.cpp -Force
   ```

3. 编译烧录（仓库根目录）：

   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -d stm32 -t upload
   ```

4. 用完恢复编码器前端：

   ```powershell
   git checkout -- stm32/src/main.cpp
   ```

> 文本互发测试用的也是 USART1（PA9→GPIO10），和编码器帧协议**不能同时跑**：
> ESP32 端如果开着 `ENC_SOURCE_UART=1`，收到文本会一直 CRC 错（帧头对不上），属于预期现象。
> 做文本链路测试时，ESP32 用 `lib/stm32_link` 那套，或者先给 ESP32 烧一个不初始化 UART1 的固件。
