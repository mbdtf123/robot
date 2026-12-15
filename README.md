# 2804 云台电机 FOC 固件使用说明

本 README 说明 `src/main.cpp` 怎么用：如何选择工作模式、烧录、看日志、做标定，以及常见故障怎么判断。

---

## 1. 项目概览

| 项目 | 内容 |
|---|---|
| 芯片 | ESP32-S3（DevKitC-1） |
| 框架 | ESP-IDF 5.5.3 + PlatformIO |
| 电机 | 2804 云台电机（三相，极对数 PP=7） |
| 编码器 | AS5600 磁编码器（I2C，12 位绝对角度） |
| 驱动板 | SimpleFOC 类三相驱动（如 SimpleFOC Mini / DRV8313） |
| 主母线 | 12V（必须与 ESP32 共地） |

主要文件：

```
src/main.cpp            ← 测试入口，所有工作模式都在这里选
lib/FOC/esp_hw_link.cpp ← FOC 底层库（编码器 + SVPWM + PID + 三种控制模式）
lib/FOC/foc_config.h    ← 电机参数 / PID 参数 / 引脚定义
lib/duoji_control/      ← 总线舵机库（仅 APP_MODE=9 用到）
stm32/                  ← STM32F103C8T6 双路 AS5600 编码器采集前端
                          （独立 PlatformIO 工程，构建见 stm32/README.md）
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

| 信号 | GPIO |
|---|---|
| SDA | GPIO7 |
| SCL | GPIO15 |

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

打开 `src/main.cpp`，改第 28 行：

```c
#define APP_MODE  7     // 想跑哪个模式就填几
```

### 3.2 编译 + 烧录

```powershell
# PlatformIO 不在 PATH 时用完整路径
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -t upload
```

### 3.3 看日志

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" device monitor -b 115200
```

或用任意串口工具（波特率 **115200**）。

> 注意：本项目日志里的中文在部分工具里会显示成 `?`，属正常现象，不影响数值判读。

---

## 4. APP_MODE 一览

| 模式 | 名称 | 会驱动电机 | 需要编码器 | 典型用途 |
|---|---|---|---|---|
| **0** | 只看编码器 | ❌ | ✅ | 确认 I2C / 磁铁是否正常，最安全 |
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
- 角度不动 → 检查 I2C 接线 / 磁铁是否装上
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
ALIGN th0 = 3.5588 rad (203.90 deg)
STEP 01  elec=  30.0 deg  mech=3.6300 rad
...
STEP 36  elec= 1080.0 deg mech=6.2500 rad
 采样成功 36/36
 机械角总变化 = 2.6900 rad
 极对数 PP = 7.00 (取整 = 7)
 编码器方向 = 正 (递增)
 ELEC_ANGLE_OFFSET = 1.55881 rad
```

判读：

| 日志 | 结论 |
|---|---|
| 机械角单调增大，总计约 **2.69 rad** | ✅ 三相正常，标定有效 |
| 机械角在两个值之间跳，总变化 ≈ 0 | ❌ 缺一相（`转子几乎没跟上`） |
| 打印"编码器方向为负" | 把 `POLAR_PAIRS` 设为 **-7**，或对调两根相线 |

标定完成后，把打印的 `POLAR_PAIRS` / `ELEC_ANGLE_OFFSET` 填进 `lib/FOC/foc_config.h`。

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
t= 5s  spd=2.01  ang=12.566  stall=0     i2c_bad=0
!! 停转#1: t=8123ms spd=0.00 ang=3.142 I2C=5/5
```

判读：

| 日志 | 结论 |
|---|---|
| `spd` 稳定在 2.0 附近，`stall=0` | ✅ 闭环正常 |
| `spd=0`、`stall` 一直涨、`Uq` 卡在 3.2V | 起动力矩不足 / 缺相 |
| `i2c_bad` 持续增长 | 编码器通信问题 |
| `!! 停转` + `I2C=5/5` | 编码器正常但转子被负载卡住 → 查机械/缺相 |

### APP_MODE = 5：AS5600 寄存器诊断

每 300ms 打印 STATUS / AGC / MAG / ANGLE。

正常判据：`MD=1 ML=0 MH=0`，AGC 约 100~200，ANGLE 随手转变化。

### APP_MODE = 9：总线舵机 ID 扫描

用 UART2（115200）扫描 0~10 号舵机。需要 `lib/duoji_control`。

---

## 6. 推荐调试流程

```
① APP_MODE=0    确认编码器能读数（不动电机，最安全）
        ↓
② APP_MODE=7    开环 30 秒：能稳定匀速转 = 功率级没问题
        ↓
③ APP_MODE=4    逐相 5 轮：确认三相都是 0/5 无响应
        ↓
④ APP_MODE=2    标定：拿到 PP 和 OFFSET，填进 foc_config.h
        ↓
⑤ APP_MODE=1    闭环 30 秒匀速：验证最终效果
```

**任何一步失败，先退回去确认上一步**，不要直接跳到最后一步。

---

## 7. 参数速查

### 7.1 `src/main.cpp` 顶部参数区

| 宏 | 默认 | 说明 |
|---|---|---|
| `APP_MODE` | 2 | 工作模式 |
| `ENC_SDA_GPIO` / `ENC_SCL_GPIO` | 7 / 15 | 编码器 I2C 引脚 |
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
| `POLAR_PAIRS` | 7 | 极对数（编码器方向反时取负） |
| `ELEC_ANGLE_OFFSET` | 1.55881 | 电角度零点（标定得到） |
| `SPEED_KP / KI / KD` | 0.8 / 0.5 / 0.001 | 速度环 PID |
| `SPEED_RAMP` | 5.0 V/s | 速度环输出斜坡 |
| `SPEED_LIMIT` | 4.0V | 速度环最大输出（积分钳位 = 1.0×limit） |
| `ANGLE_KP / KI / KD` | 1.0 / 0.1 / 0.0 | 位置环 PID |
| `ANGLE_LIMIT` | 10.0V | 位置环最大输出 |
| `TORQUE_MAX_V` | 8.0V | 力矩模式最大电压 |
| `PWM_FREQUENCY_HZ` | 20000 | PWM 频率 |
| `MAX_DUTY_RATIO` / `MIN_DUTY_RATIO` | 0.95 / 0.05 | 占空比限幅 |

---

## 8. FOC 库 API（`lib/FOC/esp_hw_link.h`）

### 8.1 编码器

```c
bool  enc_init(int id, int sda, int scl);   // 初始化（id=0 用 I2C0）
float enc_read_raw(int id);                  // 直接读角度(rad)，失败返回 -1
void  enc_update(int id);                    // 读一次并更新缓存/速度
float enc_get_cached_angle(int id);          // 取缓存角度（不触发 I2C）
float enc_get_speed(int id);                 // 低通滤波后的速度 (rad/s)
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
| 编码器 | `APP_MODE=0` | 没读数 → 查 I2C 与磁铁 |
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

`APP_MODE=1` 的 `i2c_bad` 计数持续增长 → I2C 不稳。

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

---

## 11. 已知限制

1. **控制周期不准**：主循环用 `esp_rom_delay_us(1000)` 忙等，加上编码器 I2C 读（约 0.5ms），实际周期约 1.5~2ms。日志里的 `t=xx s` 是循环次数换算，不是真实时间。
2. **I2C 是性能瓶颈**：AS5600 每周期一次 I2C 读，占掉近一半循环时间；高速时动态性能受限。要提升需换 ABZ 增量编码器。
3. **参数是编译期宏**：`POLAR_PAIRS`、`ELEC_ANGLE_OFFSET` 改完必须重新编译烧录，不支持运行时调参。
4. **只初始化了电机 0 的控制**：`motor_foc_init()` 会初始化两个电机的 PWM，但 `APP_MODE` 里的测试只操作 `id=0`。
5. **无电流环**：纯电压制式 FOC（和 SimpleFOC 不接电流采样时一致），大负载下力矩不可控。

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
