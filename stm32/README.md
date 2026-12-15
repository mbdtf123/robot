# STM32F103C8T6 编码器采集前端

本目录是机器人的**编码器采集前端**：STM32F103C8T6（蓝丸/BluePill）只做一件事——
读取两路 AS5600 磁编码器的 12 位绝对角度，通过 UART 打包上报给 ESP32-S3。

电机 FOC 闭环、PID、蓝牙全部仍由 ESP32-S3 负责，STM32 不参与电机控制。

```
        ┌──────────────┐   I2C1  PB6/PB7    ┌─────────┐
        │              ├──────────────────→│ AS5600  │ 编码器 A（0 号电机）
 ESP32-S3 │              │                   └─────────┘
   主控   │ STM32F103C8T6 │   I2C2  PB10/PB11  ┌─────────┐
        │  (采集前端)   ├──────────────────→│ AS5600  │ 编码器 B（1 号电机）
        │              │                   └─────────┘
        │ USART1 PA9   │
        └──────┬───────┘
               │ 115200 8N1, 9 字节/帧, 500 Hz
               ▼
        ESP32 GPIO10 (RX)  → 进 FOC 编码器输入
```

---

## 1. 为什么用两块 I2C

AS5600 的 I2C 从机地址是**硬编码 0x36**，不能改。两路编码器挂在同一条总线上必然地址冲突。
F103C8T6 自带 **I2C1** 和 **I2C2** 两个独立控制器，因此直接用两条总线各挂一个编码器，
不需要 TCA9548A 之类的多路复用器，硬件和代码都最干净。

---

## 2. 接线

### 2.1 STM32 ↔ 两路 AS5600

| 信号 | STM32 引脚 | 接到 |
|---|---|---|
| I2C1 SCL | **PB6** | 编码器 A 的 SCL |
| I2C1 SDA | **PB7** | 编码器 A 的 SDA |
| I2C2 SCL | **PB10** | 编码器 B 的 SCL |
| I2C2 SDA | **PB11** | 编码器 B 的 SDA |
| 3V3 | 3.3V | 两路 AS5600 的 VDD |
| GND | GND | 两路 AS5600 的 GND |

> ⚠️ 两路 I2C 都需要 **4.7kΩ 上拉电阻到 3.3V**（SCL 和 SDA 各一个）。
> 大多数 AS5600 模块自带 10k 上拉，但如果线较长或模块没有，必须自己加，
> 否则表现为 `errA/errB` 持续增长、或干脆扫不到 0x36。

### 2.2 STM32 ↔ ESP32

| STM32 | 方向 | ESP32-S3 |
|---|---|---|
| **PA9 (USART1 TX)** | → | **GPIO10 (RX)** |
| PA10 (USART1 RX) | ← | GPIO11 (TX)（预留，目前不用） |
| GND | — | GND（**必须共地**） |

> ESP32 侧 GPIO10 是当前空闲引脚（已占用：3/4/5/6/7/8/15/16/17/18）。
> 注意 ESP32 是 3.3V 电平，STM32F103 也是 3.3V，可直接相连，**不要经过 5V**。

### 2.3 烧录/调试

| 用途 | STM32 引脚 |
|---|---|
| ST-Link SWDIO | PA13 |
| ST-Link SWCLK | PA14 |
| ST-Link GND | GND |
| 调试打印（可选） | PA2 = USART2 TX |

---

## 3. 协议（与 ESP32 端共用 `enc_link.h`）

USART1，**115200 8N1**，STM32 → ESP32 单向，**500 Hz（每 2 ms 一帧）**。

固定 **9 字节/帧**，小端：

| 偏移 | 字段 | 含义 |
|---|---|---|
| 0 | `0xA5` | 帧头 1 |
| 1 | `0x5A` | 帧头 2 |
| 2 | `seq` | 帧序号，逐帧 +1 回绕，用于丢帧检测 |
| 3 | `flags` | 状态位：`0x01` A 路 OK、`0x02` B 路 OK、`0x04` A 检测到磁铁、`0x08` B 检测到磁铁、`0x10` A 磁场告警、`0x20` B 磁场告警 |
| 4–5 | `enc0_raw` | A 编码器角度，`u16` 小端，`0..4095` |
| 6–7 | `enc1_raw` | B 编码器角度，`u16` 小端，`0..4095` |
| 8 | `crc8` | 前 8 字节的 CRC-8/ATM（poly `0x07`，init `0x00`） |

- 角度换算弧度：`rad = raw * 2π / 4096`
- 读取失败时对应 `raw = 0xFFFF` 且 OK 位清零，ESP32 侧应按无效处理（保持上一帧角度）
- 一帧 9 字节 @115200 ≈ 0.78 ms，占 2 ms 周期的 39%，USART1 带 TX 环形缓冲，不阻塞采样
- CRC 算法与组帧函数已写成 `static inline`，ESP32 端可直接 include 复用

---

## 4. 构建与烧录

> **工程结构**：STM32 是**独立的 PlatformIO 工程**（`stm32/platformio.ini`）。
> 原因：PlatformIO 6.x 不支持在 `[env]` 段覆盖 `src_dir`/`lib_dir`，
> ESP32 与 STM32 无法共用一份源码目录，所以拆成两个工程，但都是 PIO 命令。

### 4.1 构建

在**仓库根目录**执行：

```powershell
# 用完整路径 (PlatformIO 不在 PATH 时)
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -d stm32
```

也可以先 `cd stm32` 再 `pio run`。

首次构建会自动下载 `ststm32` 平台 + `framework-arduinoststm32` + ARM 工具链（约 200 MB）。

### 4.2 烧录

**方式一：ST-Link（默认，推荐）**

`stm32/platformio.ini` 里已设 `upload_protocol = stlink`，接好 SWDIO/SWCLK/GND/3V3 后直接：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -d stm32 -t upload
```

**方式二：只有 CH340 串口板**

1. 把 `stm32/platformio.ini` 中 `upload_protocol = stlink` 改成 `upload_protocol = serial`
2. 串口接到 **PA9(TX) / PA10(RX)**，BOOT0 跳线接 1，按一下复位
3. 烧录完成后 BOOT0 拔回 0，再复位运行

### 4.3 看输出

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor -d stm32
```

> 注意：BluePill 默认没有 USB 虚拟串口；本工程协议走 **PA9/USART1**，如果把 USB-TTL
> 接在 PA9 上，看到的会是二进制帧（不是可读文本），这是正常的。
> 要看文本日志：把 `stm32/src/main.cpp` 里 `ENC_DEBUG_PRINT` 改为 `1`（`stm32/platformio.ini`
> 已默认启用 USART2），再从 **PA2** 接调试串口（115200 8N1）。

---

## 5. 自检与故障判断

上电后（`ENC_DEBUG_PRINT=1`）PA2 会打印：

```
STM32 encoder front-end boot
I2C1 PB6/PB7 (enc A) + I2C2 PB10/PB11 (enc B) ready
```

| 现象 | 判断 | 处理 |
|---|---|---|
| 一直打印 `errA=...` 且增长 | I2C1 没有应答 | 查 PB6/PB7 接线、上拉、AS5600 供电 |
| 一直打印 `errB=...` 且增长 | I2C2 没有应答 | 查 PB10/PB11 接线、上拉、AS5600 供电 |
| ESP32 侧收不到帧 | 串口/UART 问题 | 查 PA9→GPIO10 交叉、共地、波特率 115200 |
| 帧 CRC 频繁错 | 电平/线长 | 缩短杜邦线、共地、降波特率 |
| flags 的 MD 位为 0 | 磁铁距离不对 | 调整 AS5600 与磁铁间隙（约 0.5–3 mm） |

用 ST-Link 的 `st-info --probe` 或 PlatformIO 的 upload 日志确认芯片识别为 `0x0410`（F103C8）即可。

---

## 6. ESP32 端接入（已实现）

ESP32 侧接收代码已就位，**默认关闭**，原有 I2C 直读行为完全不变：

| 位置 | 内容 |
|---|---|
| `lib/enc_link_uart/enc_link_proto.h` | 协议常量 + CRC（与 `stm32/src/enc_link.h` 同步） |
| `lib/enc_link_uart/enc_link_uart.c/.h` | UART1(GPIO10 RX) 收帧、9 字节滑动窗口、CRC 校验、丢帧计数 |
| `lib/FOC/esp_hw_link.cpp` | `enc_init()` / `enc_read_raw()` 增加 `#if ENC_SOURCE_UART` 分支 |
| `lib/FOC/foc_config.h` | 开关 `ENC_SOURCE_UART`（0 = I2C 直读，1 = UART 接收） |

### 切换步骤

1. STM32 烧录固件并接线（PA9→GPIO10、共地、115200）
2. 改 `lib/FOC/foc_config.h`：

   ```c
   #define ENC_SOURCE_UART     1
   ```

3. 重新编译烧录 ESP32：

   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -e esp32-s3-devkitc-1 -t upload
   ```

### 注意

- 切到 1 后 ESP32 **不再初始化编码器 I2C**；STM32 没在发帧时 `enc_read_raw()` 返回 `-1`，
  沿用原有容错策略（保持上一角度、速度衰减），表现为电机不动而不是失控——是安全的失败方式
- **不需要改** `ELEC_ANGLE_OFFSET`：STM32 上报的就是原来同样的 ANGLE 寄存器 12 位值，
  换算规则完全一致（`raw * 2π / 4096`）
- 调试可以读 `enc_uart_frame_count()` / `enc_uart_crc_error_count()` 判断链路是否正常
  （好帧数持续增长、CRC 错误数不涨 = 链路健康）
