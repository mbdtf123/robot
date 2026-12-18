# 2804 云台电机 FOC 固件使用说明

本 README 说明 `src/main.cpp` 怎么用：如何选择工作模式、烧录、看日志、做标定，以及常见故障怎么判断。

---

## 1. 项目概览

| 项目 | 内容 |
|---|---|
| 芯片 | ESP32-S3（DevKitC-1） |
| 编码器前端 | STM32F103C8T6（BluePill，独立工程 `stm32/`）：读两路 AS5600 → UART 上报 |
| 框架 | ESP-IDF 5.5.3 + PlatformIO（STM32 用 Arduino-STM32 框架） |
| 电机 | 2804 云台电机（三相，极对数 PP=7） |
| 编码器 | 两路 AS5600 磁编码器（I2C，12 位绝对角度）——默认由 STM32F103 采集后经 UART 上报（见 2.2） |
| 驱动板 | SimpleFOC 类三相驱动（如 SimpleFOC Mini / DRV8313） |
| 主母线 | 12V（必须与 ESP32 共地） |

主要文件：

```
src/main.cpp            ← 测试入口，所有工作模式都在这里选
lib/FOC/esp_hw_link.cpp ← FOC 底层库（编码器 + SVPWM + PID + 三种控制模式）
lib/FOC/foc_config.h    ← 电机参数 / PID 参数 / 引脚定义 / ENC_SOURCE_UART 编码器来源开关
lib/enc_link_uart/      ← ESP32 端接收 STM32 编码器帧（9 字节协议 + CRC8 + 帧同步）
lib/duoji_control/      ← 总线舵机库（仅 APP_MODE=9 用到）
stm32/src/main.cpp      ← STM32F103C8T6 双路 AS5600 编码器采集前端固件
stm32/examples/         ← 归档小测试（UART 文本互发、LED 闪烁），不参与编译
                          （STM32 是独立 PlatformIO 工程，构建见 stm32/README.md）
```

---

## 2. 硬件接线

### 2.1 电机与驱动（必须一一对应）

| ESP32 | 驱动板输入 | 驱动板输出 | 电机 |
|---|---|---|---|
| GPIO4（软件相 A） | IN1 | M1 | 电机第 ① 根 |
| GPIO5（软件相 B） | IN2 | M2 | 电机第 ② 根 |
| GPIO6（软件相 C） | IN3 | M3 | 电机第 ③ 根 |

> ⚠️ **相序必须与上表一致**。装反任意两相 → 电机反转 / 闭环失控。
> 电机三根线谁是 ①②③ 可以自己定，但**定下来后不要再换**，否则标定值作废。

### 2.2 编码器

编码器有两种接法，由 `lib/FOC/foc_config.h` 的 `ENC_SOURCE_UART` 选择，**默认 = 1（STM32 上报）**：

#### 2.2.1 STM32 采集 + UART 上报（默认，`ENC_SOURCE_UART = 1`）

```
AS5600 A ──I2C1(PB6/PB7)──┐
AS5600 B ──I2C2(PB10/PB11)┴─ STM32F103C8T6 ──USART1 PA9(TX)──→ ESP32 GPIO10(RX)
```

| 信号 | STM32 | ESP32-S3 |
|---|---|---|
| 编码器 A：SCL / SDA | PB6 / PB7 | — |
| 编码器 B：SCL / SDA | PB10 / PB11 | — |
| 帧数据（115200 8N1，500 Hz，9 字节/帧） | **PA9 (TX)** | **GPIO10 (RX)** |
| 预留（暂不用） | PA10 (RX) | GPIO11 (TX) |
| GND | GND | GND（**必须共地**） |

- 两路 AS5600 地址都是 0x36 → 靠 F103 的两个独立 I2C 分开挂，不需要多路复用器
- 两路 I2C 都要 **4.7kΩ 上拉**到 3.3V（模块自带 10k 的话可先不加）
- 完整接线/协议/烧录见 **`stm32/README.md`**

#### 2.2.2 ESP32 直接 I2C 读（回退方案，`ENC_SOURCE_UART = 0`）

| 信号 | GPIO |
|---|---|
| SDA | GPIO7 |
| SCL | GPIO15 |

> 0 号电机用这两根；1 号电机的编码器原设计在 GPIO8/3。切回该方案时 STM32 固件可不烧、不接线。

### 2.3 电源

- 驱动板 **EN → 3.3V**（常使能，软件不控制）
- 驱动板 **VM → 12V**（独立电源）
- **ESP32 GND ↔ 驱动板 GND ↔ 12V 电源 GND 必须共地**

### 2.4 接线可靠性（重要）

杜邦线 / 螺丝端子在本项目里非常容易接触不良，表现为"某个电机相偶尔不通"，症状和"电机坏了"几乎一样。

**建议**：电机三根相线和三根信号线全部**焊死**，或使用冷压端子（ferrule）+ 拧紧，不要依赖插拔。

---

## 3. 快速开始

### 3.1 选模式

打开 `src/main.cpp`，改参数区的 `APP_MODE`（默认 **1 = 闭环自检**）：

```c
#define APP_MODE  1     // 想跑哪个模式就填几
```

### 3.2 编译 + 烧录

**先烧 STM32（编码器前端），再烧 ESP32**（ESP32 现在依赖 STM32 发帧）：

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"

# ① STM32F103C8T6: 编码器采集前端 (ST-Link 接 SWDIO/SWCLK/GND/3V3)
& $pio run -d stm32 -t upload

# ② ESP32-S3: 主控固件 (USB 线接板载 USB 口)
& $pio run -t upload
```

### 3.3 看日志

```powershell
# ESP32 主控日志 (USB 口, 115200)
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor -b 115200

# STM32 调试日志 (需先把 stm32/src/main.cpp 的 ENC_DEBUG_PRINT 改 1, USB-TTL 接 PA2/GND)
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor -d stm32 -b 115200 --port COMx
```

或用任意串口工具（波特率 **115200**）。ESP32 日志里每 1 s 会打一行 `link: frames=... (500/s)`，
`500/s` 且 `crc_err=0` 说明 STM32→ESP32 链路健康。

> 注意：本项目日志里的中文在部分工具里会显示成 `?`，属正常现象，不影响数值判读。

---

## 4. APP_MODE 一览

| 模式 | 名称 | 会驱动电机 | 需要编码器 | 典型用途 |
|---|---|---|---|---|
| **0** | 只看编码器 | ❌ | ✅ | 确认编码器链路 / 磁铁是否正常，最安全 |
| **1** | 分级自检（30 秒匀速） | ✅ | ✅ | 闭环验证：编码器 → 力矩锁轴 → 速度环 |
| **2** | 开环标定 | ✅ | ✅ | 测出 `POLAR_PAIRS` 和 `ELEC_ANGLE_OFFSET` |
| **4** | 逐相定位（5 轮） | ✅ | ✅ | 判断三相哪一相通、哪一相断 |
| **5** | AS5600 寄存器诊断 | ❌ | — | 查磁铁强弱 / AGC / 原始角度 |
| **6** | 静态逐相通电 | ✅ | ✅ | 每相连续通电 8 秒，用万用表量输出 |
| **7** | **开环匀速 30 秒** | ✅ | ❌ | **排障首选**：不依赖编码器和标定 |
| **9** | 总线舵机 ID 扫描 | ❌ | ❌ | 扫描 0~10 号舵机 ID（UART2） |

---

## 5. 各模式用法与判读

### APP_MODE = 0：只看编码器

不驱动电机，每 0.5 秒打印一次原始角度和速度。

- 手转电机，角度应平滑变化
- 角度不动 → UART 模式：查 STM32 是否在发帧（ESP32 侧看 `link: frames`）；I2C 模式：查 SDA/SCL 与磁铁
- 判据：`ENC[xx]` 全部有读数（20/20）

### APP_MODE = 7：开环匀速 30 秒（排障首选）

**完全不读编码器**，电角度按目标速度自行推演。参数在 `main.cpp`：

```c
#define OPENLOOP_TEST_SPEED   2.0f   // 目标机械速度 rad/s
#define OPENLOOP_TEST_VOLTS   2.5f   // 开环电压 V（转不动可加到 3~4V）
#define OPENLOOP_TEST_SECONDS 30
```

判读：

| 现象 | 结论 |
|---|---|
| 稳定匀速转（约 ±2 rad/s） | ✅ 三相接线 / 驱动板 / 相序基本正常 |
| 只在两个位置之间来回摆 | ❌ **缺一相**（脉动磁场） |
| 完全不转 | ❌ 缺相 / 驱动板无输出 / 电压不足 |
| 能转但方向和目标相反 | 相序反了 → 对调任意两根相线，或标定后把 PP 取负 |

> 特别注意：开环不经过编码器，所以**开环不转 = 一定是硬件问题**，不用怀疑编码器、标定、PID。

### APP_MODE = 2：开环标定

流程：2.5V 对齐 1.5 秒 → 每 30° 电角度走一步，共 3 圈电角度（36 步）。

正常日志：

```
ALIGN th0 = 0.1657 rad (9.49 deg)
STEP 01  elec=  30.0 deg  mech=  0.0890 rad
...
STEP 36  elec= 1080.0 deg mech= -2.5311 rad
 采样成功 36/36
 机械角总变化 = -2.6967 rad
 极对数 PP = 6.990 (取整 = 7)
 编码器方向 = 反 (递减)
 ELEC_ANGLE_OFFSET = 2.72879 rad
```

判读：

| 日志 | 结论 |
|---|---|
| 机械角单调变化（约 ±2.69 rad） | ✅ 三相正常，标定有效；符号表示编码器方向（正=递增，负=递减） |
| 机械角在两个值之间跳，总变化 ≈ 0 | ❌ 缺一相 / 电压不够（`转子几乎没跟上`） |
| 打印"编码器方向为负" | 把 `POLAR_PAIRS` 设为 **-7**（`ELEC_ANGLE_OFFSET` 用取整后的 -7 按 `π/2 − PP·th0` 重算），或对调两根相线；库已对 `POLAR_PAIRS<0` 做闭环 Uq 取反补偿 |

标定完成后，把 `POLAR_PAIRS` / `ELEC_ANGLE_OFFSET` 填进 `lib/FOC/foc_config.h`；方向为负时 `POLAR_PAIRS` 取负，`OFFSET` 按取整后的 PP 重算（例：`-7` 与 `th0=0.1657` → `2.73070`；直接抄打印的 `2.72879` 也可以，差约 0.1°）。

### APP_MODE = 4：逐相定位（5 轮）

依次给 A / B / C 单相通电，每相测**正拉 + 反拉**两个极性，重复 5 轮。

日志：

```
round1 相A: 正拉= +25.6°  反拉= -25.1°  => 有响应(通路)
round1 相B: 正拉=  +0.0°  反拉=  +0.0°  => 无响应(该相不通)
```

判读：

- 正常：每相至少一个极性有明显位移（17~26°）
- 某相两次都 ≈0° → 该相断路
- 统计行会给出 `无响应 n/5`：`0/5` 才算稳定通路，`1~4/5` 是**间歇接触不良**

### APP_MODE = 6：静态逐相通电（量电压用）

每相连续通电 **8 秒**，方便用万用表测量。用直流电压档，黑表笔接 GND：

| 测量点 | 期望值（12V 供电） |
|---|---|
| 通电相的 M 端子 | **≈ 9.6V**（80% 占空比） |
| 另外两个 M 端子 | ≈ 2.4V（20%） |
| EN 引脚 | 3.3V |
| VM | 12V |

某一相通电时三个端子都读不到 9.6V → **驱动板该通道坏了**。

### APP_MODE = 1：分级自检（30 秒闭环匀速）

三段：

1. 编码器探针（20 次采样）
2. 力矩锁轴 `0.10`（约 0.8V）1 秒
3. 速度环目标 **2.0 rad/s，跑 30 秒**

每 1 秒打印一次状态，并带停转看门狗：

```
  t= 5s  spd=2.01  ang=12.566  stall=0  enc_bad=0
       link: frames=2500 (500/s)  crc_err=0  flags=0x03     ← 仅 UART 模式
!! 停转#1: t=8123ms spd=0.00 ang=3.142 ENC=5/5
```

判读：

| 日志 | 结论 |
|---|---|
| `spd` 稳定在 2.0 附近，`stall=0` | ✅ 闭环正常 |
| `spd=0`、`stall` 一直涨、`Uq` 卡在 3.2V | 起动力矩不足 / 缺相 |
| `enc_bad` 持续增长 | 编码器通信问题（UART 模式先看 `link: frames` 涨不涨） |
| `!! 停转` + `ENC=5/5` | 编码器正常但转子被负载卡住 → 查机械/缺相 |

### APP_MODE = 5：AS5600 寄存器诊断

每 300ms 打印 STATUS / AGC / MAG / ANGLE。

正常判据：`MD=1 ML=0 MH=0`，AGC 约 100~200，ANGLE 随手转变化。

### APP_MODE = 9：总线舵机 ID 扫描

用 UART2（115200）扫描 0~10 号舵机。需要 `lib/duoji_control`。

---

## 6. 推荐调试流程

```
⓪ STM32 侧先自检: 烧 stm32/src/main.cpp, 看 PA2 调试口的 fps/rawA/rawB（见 stm32/README.md §5）
        ↓
① APP_MODE=0    确认 ESP32 能从 STM32 帧里拿到角度（不动电机，最安全）
        ↓
② APP_MODE=7    开环 30 秒：能稳定匀速转 = 功率级没问题（不依赖编码器）
        ↓
③ APP_MODE=4    逐相 5 轮：确认三相都是 0/5 无响应
        ↓
④ APP_MODE=2    标定：拿到 PP 和 OFFSET，填进 foc_config.h
        ↓
⑤ APP_MODE=1    闭环 30 秒匀速：验证最终效果（默认模式）
```

**任何一步失败，先退回去确认上一步**，不要直接跳到最后一步。

---

## 7. 参数速查

### 7.1 `src/main.cpp` 顶部参数区

| 宏 | 默认 | 说明 |
|---|---|---|
| `APP_MODE` | 1 | 工作模式（1=闭环自检） |
| `TEST_MOTOR` | 1 | 测试/标定目标电机：0 = 0 号（A 路编码器，相线 GPIO4/5/6），1 = 1 号（B 路编码器，相线 GPIO16/17/18） |
| `ENC_SDA_GPIO` / `ENC_SCL_GPIO` | 7 / 15 | 编码器 I2C 引脚（仅 `ENC_SOURCE_UART=0` 时用） |
| `PHASE_TEST_ROUNDS` | 5 | 逐相测试轮数 |
| `CAL_ALIGN_V` | 2.5V | 标定对齐电压 |
| `CAL_SWEEP_V` | 2.5V | 标定扫描电压（跟不上就加到 4.0） |
| `CAL_STEPS_PER_EREV` | 12 | 每圈电角度步数（30°/步） |
| `CAL_EREVS` | 3 | 扫几圈电角度 |
| `SPEED_TEST_VALUE` | 2.0 rad/s | 闭环速度目标 |
| `SPEED_TEST_SECONDS` | 30 | 闭环运行时长 |
| `OPENLOOP_TEST_SPEED` | 2.0 rad/s | 开环速度目标 |
| `OPENLOOP_TEST_VOLTS` | 2.5V | 开环电压 |
| `CTRL_STEP_US` | 1000 | 控制周期（1ms） |

### 7.2 `lib/FOC/foc_config.h`

| 宏 | 默认 | 说明 |
|---|---|---|
| `VBUS` | 12.0V | 母线电压 |
| `POLAR_PAIRS` | -7 | 0 号电机（A 路）极对数（2026-12-18 重标：编码器方向为负 → 取 -7） |
| `ELEC_ANGLE_OFFSET` | 2.73070 | 0 号电机电角度零点（2026-12-18 重标） |
| `POLAR_PAIRS_1` | -7 | 1 号电机（B 路）极对数（2026-12-18 标定：方向为负 → -7） |
| `ELEC_ANGLE_OFFSET_1` | 2.32260 | 1 号电机电角度零点（2026-12-18 标定） |
| `SPEED_KP / KI / KD` | 0.8 / 0.5 / 0.001 | 速度环 PID |
| `SPEED_RAMP` | 5.0 V/s | 速度环输出斜坡 |
| `SPEED_LIMIT` | 4.0V | 速度环最大输出（积分钳位 = 1.0×limit） |
| `ANGLE_KP / KI / KD` | 1.0 / 0.1 / 0.0 | 位置环 PID |
| `ANGLE_LIMIT` | 10.0V | 位置环最大输出 |
| `TORQUE_MAX_V` | 8.0V | 力矩模式最大电压 |
| `PWM_FREQUENCY_HZ` | 20000 | PWM 频率 |
| `MAX_DUTY_RATIO` / `MIN_DUTY_RATIO` | 0.95 / 0.05 | 占空比限幅 |
| `ENC_SOURCE_UART` | **1** | 编码器来源：1=STM32 经 UART 上报（默认），0=ESP32 I2C 直读 |
| `ENC_UART_NUM` / `ENC_UART_RX_GPIO` | UART1 / GPIO10 | STM32 通信口（来自 `uart_config.h`） |
| `ENC_UART_STALE_DECAY_MS` | 20 ms | UART 模式断帧多久后开始让速度估计衰减 |

---

## 8. FOC 库 API（`lib/FOC/esp_hw_link.h`）

### 8.1 编码器

```c
// 两种来源共用这套 API；foc_config.h 的 ENC_SOURCE_UART 决定底层走 I2C 还是 UART
bool  enc_init(int id, int sda, int scl);   // 初始化（UART 模式下 sda/scl 被忽略, 只初始化一次串口）
float enc_read_raw(int id);                  // 直接读角度(rad)，失败返回 -1
void  enc_update(int id);                    // 每 1ms 控制周期调一次：取最新数据并更新缓存/速度
float enc_get_cached_angle(int id);          // 取缓存角度（不触发 I2C/UART）
float enc_get_speed(int id);                 // 低通滤波后的速度 (rad/s)
```

**UART 模式要点（重要）**：STM32 是 **500 Hz**（2 ms 一帧），控制环是 1 kHz，两者不同步。
`enc_update()` 用"帧计数有没有增加"判断本周期有没有新数据：

- 没有新帧 → 保持上次角度，**不重算速度**（控制环照常跑，最多用 2 ms 前的角度）
- 有新帧 → 用该帧的**到达时刻**算 `dt`（而不是控制环调用时刻，避免 1 kHz 量化抖动）
- 超过 `ENC_UART_STALE_DECAY_MS` 仍无新帧才让速度缓慢衰减；断链 >0.1 s 恢复时只重同步、不产生速度尖峰

> 早期实现每周期都算一次 dt 且读失败时前移时间戳：同一帧被读两次 → 速度样本在 0 和约 2 倍之间跳（LPF 平均后勉强接近真值，但留下 500 Hz 速度纹波），恢复瞬间还会出现速度尖峰——2026-12-15 已修，见 `lib/FOC/esp_hw_link.cpp` 的 `enc_update()` 注释。

链路健康度可以直接读（`#include "enc_link_uart.h"`）：

```c
uint32_t enc_uart_frame_count(void);        // 好帧累计（500 Hz 下每秒 +500 即健康）
uint32_t enc_uart_crc_error_count(void);    // CRC 错帧累计（应为 0）
uint8_t  enc_uart_get_flags(void);          // A_OK/B_OK/MD/WARN 位
int64_t  enc_uart_last_rx_us(void);         // 最后一帧到达时刻(µs)
```

### 8.2 电机控制

```c
void  motor_foc_init(void);                     // 初始化 PWM + PID（两个电机）
void  motor_update(int id);                     // 控制循环，每 1ms 调用一次
void  motor_torque(int id, float torque);       // 力矩模式，torque ∈ [-1, 1]
void  motor_speed(int id, float target_speed);  // 速度环（编码器闭环）
void  motor_position_hold(int id);              // 位置保持（锁在当前角度）
```

### 8.3 开环 / 诊断（本次新增）

```c
// 开环速度：完全不读编码器，电角度按速度推演
// 用途：排障（证明三相是否正常）、编码器坏时的应急驱动
void motor_speed_openloop(int id, float target_speed);
void motor_openloop_voltage(int id, float volts);   // 设置开环电压，默认 2.5V
float motor_get_uq(int id);                          // 读最近一次 Uq 输出 (V)
```

### 8.4 最小使用示例

```c
// 闭环速度
enc_init(0, 7, 15);
motor_foc_init();
motor_speed(0, 2.0f);
for (;;) { motor_update(0); esp_rom_delay_us(1000); }

// 开环速度（不依赖编码器）
motor_foc_init();
motor_openloop_voltage(0, 2.5f);
motor_speed_openloop(0, 2.0f);
for (;;) { motor_update(0); esp_rom_delay_us(1000); }
```

---

## 9. 故障排查

### 9.1 电机不转 / 只抖动

按顺序排除：

| 检查 | 方法 | 结论 |
|---|---|---|
| 供电 | 量 VM=12V、EN=3.3V | 不对 → 查电源/使能 |
| 编码器 | `APP_MODE=0` | UART 模式：查 STM32 是否发帧/PA9→GPIO10/共地；I2C 模式：查 SDA/SCL 与磁铁 |
| **功率级** | **`APP_MODE=7` 开环** | **不转 → 硬件问题（缺相/驱动）** |
| 三相通断 | `APP_MODE=4` 逐相 | 某相 0/5 → 该相断路 |
| 驱动输出 | `APP_MODE=6` 量电压 | 某端子无 9.6V → 驱动通道坏 |
| 标定 | `APP_MODE=2` | 机械位移 ≈0 → 缺相 |

### 9.2 "缺一相"的典型特征

**转子只在两个位置之间来回摆动**，两个位置相差 **180° 电角度**。

换算成机械角：`180° / PP = 180° / 7 ≈ 25.7°`

看到这个现象，直接判定缺相，不用再调 PID。

### 9.3 电机发热严重

- 缺相状态下闭环会持续大电流硬怼 → 发热快，**先修缺相**
- `SPEED_LIMIT` 越大发热越明显，调试期建议保持 ≤ 4V
- 测试时每 10 秒摸一下电机和驱动板，烫手（>60°C）立刻停

### 9.4 编码器通信

**先分清当前是哪种来源**（`foc_config.h` 的 `ENC_SOURCE_UART`）：

#### A. UART 模式（`ENC_SOURCE_UART = 1`，默认）

`APP_MODE=1` 日志每 1 s 会多打一行链路统计：

```
       link: frames=15000 (500/s)  crc_err=0  flags=0x03
```

| 现象 | 结论 | 处理 |
|---|---|---|
| `frames` 每秒 +500 且 `crc_err=0` | ✅ 链路健康 | — |
| `frames` 不涨 | STM32 没发帧 / 没接线 | 查 STM32 供电、PA9 是否接到 **GPIO10**、是否共地 |
| `frames` 涨但明显慢于 500/s | STM32 采样被拖慢（PA2 调试打印太频繁 / I2C 卡住） | 关 `ENC_DEBUG_PRINT`，降 I2C 频率/缩短线 |
| `crc_err` 持续增长 | 电平/线长/干扰 | 缩短杜邦线、确认共地、避免与电机动力线并行 |
| `flags` 的 A_OK/B_OK 位为 0 | 该路 AS5600 没应答 | 查对应 I2C（PB6/PB7 或 PB10/PB11）、上拉、磁铁 |
| STM32 侧 `errA/errB` 涨 | STM32 读不到 AS5600 | 见 `stm32/README.md` §5 |

STM32 侧单独验证：把 `stm32/src/main.cpp` 的 `ENC_DEBUG_PRINT` 改 1，从 **PA2** 接 USB-TTL
（115200）看每秒一行 `fps= ... errA= ... rawA= ...`。`fps` 应 ≈500。

#### B. I2C 模式（`ENC_SOURCE_UART = 0`）

- `APP_MODE=1` 的 `enc_bad` 计数持续增长 → ESP32 侧 I2C 不稳
- I2C 速度已降到 100kHz（`enc_init` 内）
- 检查 SDA/SCL 上拉、线长、与电机动力线的距离

### 9.5 复位原因诊断

每次上电会打印：

```
>>> 复位原因 = 1 (上电/手动复位, 正常)
```

| 值 | 含义 |
|---|---|
| 1 | 上电/手动复位，正常 |
| 9 | **BROWNOUT（欠压掉电）** → 供电不足 |
| 4 | PANIC（崩溃） |
| 6 | 任务看门狗 |

### 9.6 烧录时提示 flash 大小不匹配

```
Warning! Flash memory size mismatch detected. Expected 8MB, found 2MB!
```

`foc_config` 之外，工程 `sdkconfig` 里 flash 配的是 8MB，但板上实际是 2MB。不影响运行（当前固件 < 1MB），但要彻底消除需修改 `sdkconfig` 的 `CONFIG_ESPTOOLPY_FLASHSIZE`。

---

## 10. 日志字段说明

```
M0: raw=3.112 acc=3.112 ele=4.50 Uq=3.20V spd=0.00 mode=1
```

| 字段 | 含义 |
|---|---|
| `raw` | 编码器单圈原始角度 (rad, 0~2π) |
| `acc` | 连续累积机械角 (rad, 可超 ±2π) |
| `ele` | 当前电角度 (rad) |
| `Uq` | 输出电压 (V)，越大力矩越大，发热也越大 |
| `spd` | 低通滤波后的机械速度 (rad/s) |
| `mode` | 0=力矩 1=速度 2=位置保持 3=开环速度 |

`APP_MODE=1` 自检还会额外打印指导性日志：

```
  t= 5s  spd=2.01  ang=12.566  stall=0  enc_bad=0
       link: frames=2500 (500/s)  crc_err=0  flags=0x03      ← 仅 UART 模式
```

| 字段 | 含义 |
|---|---|
| `enc_bad` | 编码器采样失败轮次数（原 `i2c_bad` 改名） |
| `link: frames` | STM32 好帧累计；括号里是最近 1 s 的新增数，健康值 ≈500 |
| `link: crc_err` | CRC 错误累计，健康值 0 |
| `link: flags` | 帧状态位：bit0 A_OK、bit1 B_OK、bit2 A磁铁、bit3 B磁铁、bit4/5 磁场告警 |

---

## 11. 已知限制

1. **控制周期不准**：主循环用 `esp_rom_delay_us(1000)` 忙等，实际周期约 1.2~1.5 ms。日志里的 `t=xx s` 是循环次数换算，不是真实时间。
2. **编码器现在是两级链路**：AS5600 →(I2C, 500 Hz)→ STM32 →(UART, 500 Hz)→ ESP32 →(1 kHz 控制环取最新帧)。编码器数据在控制环里最多"老" 2 ms，速度环带宽受此限制；再快需要提高帧率（115200 波特率下 9 字节帧上限约 1 kHz，2 ms 已占 39% 带宽，不建议再高）。
3. **UART 模式依赖 STM32**：STM32 掉电/复位时 ESP32 收不到帧 → 编码器读失败 → 速度衰减、电机停转（安全失败）；若要避免，可把速度目标/力矩模式改为收到有效帧才输出。
4. **参数是编译期宏**：`POLAR_PAIRS` / `ELEC_ANGLE_OFFSET`（及 `_1`）、`ENC_SOURCE_UART`、`TEST_MOTOR`、`APP_MODE` 改完必须重新编译烧录，不支持运行时调参。
5. **两台电机同时闭环未做**：`APP_MODE` 的测试/标定通过 `TEST_MOTOR`（0/1）选一台电机（1 号电机已有独立的 `POLAR_PAIRS_1` / `ELEC_ANGLE_OFFSET_1`，2026-12-18 实测闭环 2.08 rad/s）；要两台同时转需自写双电机循环（`motor_update(0)` + `motor_update(1)`）并适配保护/日志。
6. **无电流环**：纯电压制式 FOC（和 SimpleFOC 不接电流采样时一致），大负载下力矩不可控。

---

## 12. 与 SimpleFOC 的关系

核心 FOC 数学与 SimpleFOC 一致：

- 逆 Park（Id=0）→ 逆 Clarke → SVPWM 中点注入
- 编码器角度 × 极对数 + 零偏 = 电角度
- 电压制式 PID（输出 Uq，单位 V）

差异：

| 项 | 本库 | SimpleFOC |
|---|---|---|
| PWM | ESP32 LEDC | ESP32 MCPWM（硬件死区） |
| 标定 | 手写在 main.cpp，结果填回宏 | `motor.initFOC()` 自动 |
| 方向 | `POLAR_PAIRS` 取负 | `sensor_direction` ±1 |
| 开环 | 已补 `motor_speed_openloop()` | `velocity_openloop()` |
| 电流环 | ❌ | 可选 |

---

## 13. 调试记录

2026-12 联调（STM32 读编码器 → UART → ESP32 闭环）中遇到的问题、解决过程与原理速查，见 [DEBUG_NOTES.md](DEBUG_NOTES.md)。

