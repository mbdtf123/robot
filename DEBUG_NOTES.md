# 调试记录：编码器读取与闭环控制（2026-12）

> 硬件：STM32F103C8T6（读 AS5600-A/B）+ ESP32-S3（FOC 闭环）+ 2804 云台电机 + 驱动板
> 结果：✅ **STM32 读编码器 → UART 帧 → ESP32 速度环闭环已跑通**（`APP_MODE=1` 自检 30 s 稳在 ~2.05 rad/s）
> 配套：[README.md](README.md)（完整使用说明）、[FIRMWARE_FIXES.md](FIRMWARE_FIXES.md)（早期修复）

---

## 1. 系统与最终状态

```
AS5600(A) ──I2C1(PB6/PB7, 100kHz)──┐
                                    ├──> STM32F103 ──USART1(PA9), 9字节帧, 115200──> ESP32-S3 GPIO10
AS5600(B) ──I2C2(PB10/PB11, 100kHz)─┘                                                  │
                                                                               SVPWM 20kHz (GPIO4/5/6)
                                                                                       ↓
                                                                                驱动板 → 2804 电机
```

| 项 | 最终值 | 位置 |
|---|---|---|
| 编码器来源 | `ENC_SOURCE_UART = 1`（STM32 转发）；`0` = ESP32 直连 I2C（GPIO7/15） | `lib/FOC/foc_config.h` |
| STM32 固件 | `ENC_A_ONLY = 0`（A+B 两路都读，2026-12-18 B 路接入，500 帧/秒）；`ENC_I2C_RECOVER_AFTER = 5`（A/B 两路各自自动恢复） | `stm32/src/main.cpp` |
| B 路（2026-12-18 接入） | `B_OK=1`；B 编码器跟踪正常（1 号电机标定 36/36、`Δmech=−2.6768 rad`）；`B_WARN` 为磁场临界告警，读数稳定即可用 | — |
| 标定（2026-12-18） | 0 号：`POLAR_PAIRS=-7`、`ELEC_ANGLE_OFFSET=2.73070`；1 号：`POLAR_PAIRS_1=-7`、`ELEC_ANGLE_OFFSET_1=2.32260`（th0=0.1074, PP=7.042, 方向负） | `lib/FOC/foc_config.h` |
| 闭环验证 | `APP_MODE=1`（`TEST_MOTOR=0`）：30 s 全程 `stall=0, i2c_bad=0`，角度差 1.93~2.14 rad/s（均值 2.05）；`TEST_MOTOR=1`：1.95~2.16 rad/s（均值 2.08），同样无 WDT | — |
| 开环验证 | `APP_MODE=7`：2.5 V → 2.11 rad/s 稳定，无 WDT | — |
| 看门狗 | 关闭 CPU0 空闲任务检查 `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0` | `sdkconfig.esp32-s3-devkitc-1` |

**一句话核心**：编码器方向是**负的**（磁场电角度正转时，编码器角度反而减小）。开环不测速、无所谓；闭环必须把方向摆正——物理对调任意两根相线，或**软件把闭环 Uq 取反**（本次采用后者，不用动线）。

---

## 2. 问题与解决

### 2.1 编码器链路

| # | 现象 | 根因 | 解决 / 判据 |
|---|---|---|---|
| E1 | 模式 0 读到的角度全是 0 | `ENC_SOURCE_UART=1`（等 STM32 帧），但编码器还接在 ESP32 GPIO7/15 → 收不到帧 | 数据源和接线二选一：接 ESP32 就置 0；接 STM32 就置 1。看日志 `ENC UART OK`（UART 源）还是 I2C 自检行 |
| E2 | 手转时 `speed` 一直 0 | 观测循环 500 ms 才调一次 `enc_update`，`dt > 0.1 s` 触发重同步分支 → 速度清 0 | 改成 **20 ms 采样**、500 ms 只打印；判据：`raw` 随手转变化 + `speed` 非零 |
| E3 | `flags=0x04 [A_OK=0]`，帧率 500 → 8~10 | ① SDA/SCL 接反、没接、上拉不足；② 两只主设备同时挂在总线；③ 12 V/电机干扰把 I2C 状态机打乱、SDA 被拉死 | 接线：SCL→PB6、SDA→PB7、VDD=3.3 V、GND 共地，**ESP32 GPIO7/15 必须断开**；总线卡死见 E4 |
| E4 | 一通电/一烧录 ESP32，`A_OK` 又变 0；断电重启 STM32/AS5600 才恢复 | I2C 总线被锁死（SDA 被从机拉住），STM32 之后每帧都超时 | STM32 加**自动恢复**：A 路（或 B 路）连续失败 5 帧 → `Wire.end(); Wire.begin()`（内部 `recoverBus()` 在 SDA 为低时打 20 个 SCL 脉冲）→ 自动继续；PA2 调试行 `rec=`/`recB=` 记恢复次数 |
| E5 | 帧率只有 10（或 5） | STM32duino 一次 I2C 失败超时 **100 ms**（`I2C_TIMEOUT_TICK=100`）：单路失败 ≈10 帧/秒，两路都失败 ≈5 帧/秒 | **帧率骤降 = 有路 I2C 在超时**，直接查那路线；这比看 `errA` 更直观 |
| E6 | 上电第一行 `ENC[00] 读取失败`，之后 19/20 | ESP32 第一次采样时 STM32 首帧还没到（差几毫秒） | 正常，忽略 |
| E7 | 偶发 `crc_err=1~3` | 插拔线/复位瞬间的坏帧 | 不再增长即正常；持续增长查波特率/共地 |
| E8 | 接入 B 路后 `B_OK` 应为 1；若 `B_OK=0` 帧率掉到 ~10 | 原先 `ENC_A_ONLY=1` 根本不读 B；改 0 后若 B 线不通（PB10/PB11、上拉），每帧白等 B 的 100 ms 超时 | 改 `ENC_A_ONLY=0` 重烧；判据 `B_OK=1` + 仍 `+500/s`；B 路自动恢复同样生效（`recB=`）。`B_WARN=1` = 检测到磁铁但磁场偏弱/偏强（间隙/同心度），读数稳定就可先用 |

### 2.2 电机与闭环

| # | 现象 | 根因 | 解决 / 判据 |
|---|---|---|---|
| M1 | 闭环“锁住”：`Uq` 顶到 4 V 限幅、角度不动、`stall` 一直涨 | 标定过期：编码器方向已变成负的，旧 `POLAR_PAIRS=+7` 与当前方向不符 → 电角度错位 → 磁场和转子不对齐、无转矩 | 重跑 `APP_MODE=2`：`th0=0.1657 rad, PP=6.990, 方向=反(递减)` → 取 `POLAR_PAIRS=-7`，`OFFSET = π/2 + 7·th0 = 2.73070` |
| M2 | 若闭环直接 `PP=-7`：会正反馈飞车（Uq>0 把转子往编码器减小方向推） | 速度环假设“正 Uq = 编码器角度增大”，方向为负时反了 | 闭环输出取反：`if (POLAR_PAIRS < 0) Uq_volts = -Uq_volts;`（等价于对调任意两根相线）。开环自己推电角度，不受影响 |
| M3 | 标定/闭环时电机完全不动 | 12 V 没电 / 驱动没使能 / 电源保护 | 用 `APP_MODE=7` 开环判断（不依赖编码器和标定）：转不动就是功率级问题；标定 36 步机械角全不变也是同一结论。查 12 V、EN、相线 |
| M4 | 开环匀速转，但约每 5 秒“抽一下”；日志 `task_wdt: IDLE0 (CPU 0)` | 1 ms 控制循环用 `esp_rom_delay_us` 忙等，从不让出 CPU → CPU0 空闲任务 5 s 没跑 → 看门狗触发 → 打印 backtrace 抢占 CPU → 旋转磁场停几十 ms → 转子抽一下 | `sdkconfig.esp32-s3-devkitc-1` 里 `# CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0 is not set`。修完 30 s 日志 0 条 `task_wdt` |
| M5 | `实测转速` 在 0~5 乱跳，但角度差很稳 | 显示噪声：500 帧/秒、1 LSB ≈ 0.77 rad/s，单帧测速分辨率太粗（低通后仍抖） | 真实转速看“每秒角度差”；要显示平滑就把测速窗口拉到 ~50 ms（未改） |
| M6 | 一断 12 V 就“什么都不动” | `Uq=4 V` 没有母线电压也转不动 | 先量 VM 再怀疑软件 |

---

## 3. 原理速查

### 3.1 帧格式（9 字节，STM32 → ESP32，115200 8N1）

```
[0] 0xA5  [1] 0x5A  [2] seq  [3] flags  [4:5] enc0_raw  [6:7] enc1_raw  [8] crc8
```

- `enc0_raw`/`enc1_raw`：u16 小端，0..4095（12 位）；无效 = `0xFFFF`
- `crc8`：对 0..7 字节做 CRC-8/ATM（poly 0x07，init 0x00）
- `flags`：bit0 `A_OK`(0x01)、bit1 `B_OK`(0x02)、bit2 `A_MD`(0x04)、bit3 `B_MD`(0x08)、bit4 `A_WARN`(0x10)、bit5 `B_WARN`(0x20)
  - `A_OK` = 本次读到；`A_MD` = 有合适磁铁（每 10 帧刷新一次缓存）；`A_WARN` = 磁场偏弱/过强/无磁铁

### 3.2 两种编码器来源（互斥）

- `ENC_SOURCE_UART=0`：ESP32 直接用 I2C0（SDA=GPIO7, SCL=GPIO15，100 kHz）读 AS5600；
- `ENC_SOURCE_UART=1`：ESP32 只从 UART1（RX=GPIO10, TX=GPIO11）收 STM32 的帧。
- **同一根 I2C 总线只能有一个主设备**：AS5600 的 SDA/SCL 要么接 ESP32，要么接 STM32，不能同时接。改接线必须同步改 `ENC_SOURCE_UART` 并重烧 ESP32。

### 3.3 STM32 侧要点

- 引脚：I2C1（A 路）SCL=PB6 / SDA=PB7；I2C2（B 路）SCL=PB10 / SDA=PB11；USART1 TX=PA9 → ESP32 GPIO10；调试 USART2 TX=PA2 @115200。
- `ENC_A_ONLY=0`：A+B 两路都读（B 路 2026-12-18 接入）；只接一路时置 1，否则每帧白等一次缺失那路的 100 ms 超时，帧率 500 → 10。
- 调试行（PA2，1 Hz）：`fps=500 seq=.. errA=0 errB=0 rawA=.. rawB=.. MD=11 rec=0 recB=0`
  - `fps≈500, errA/errB=0` → 正常；`fps≈10` 且某路 `err` 每秒 +10 → 那路 I2C 超时；`rec`/`recB` 涨 → 触发过自动恢复。
- 自动恢复：`enc_poll_once()` 里 A 路连续失败 `ENC_I2C_RECOVER_AFTER=5` 帧 → `enc_i2c_recover()`（B 路同理 → `enc_i2c_recover_b()`）。

### 3.4 为什么 STM32 更容易“读不到”（上拉）

- ESP32 的 I2C 初始化开了**内部上拉**（`enable_internal_pullup = true`）；
- STM32 的 I2C 引脚是开漏 + **无内部上拉**（`LL_GPIO_PULL_NO`），**完全依赖外部上拉**。
- 模块不带 4.7 k 上拉时会出现“ESP32 能读、STM32 读不到”。判据：上电后 PB6/PB7（B 路 PB10/PB11）对 GND 空闲 ≈3.3 V；不是就各加 4.7 k 到 3.3 V（或接上模块自带上拉）。

### 3.5 `enc_update()` 的两个关键保护

- `dt > 0.1 s` 或 `dt <= 0` → 视为断链重连：只重同步角度，`speed=filtered_speed=0`，**不用**这段角度差算速度（防跨 0/2π 误算尖峰）。
  → 采样间隔要远小于 0.1 s：控制环 1 ms 一次；`APP_MODE=0` 观测时 20 ms 一次（不能拿 500 ms 打印周期当采样）。
- UART 模式下以“帧计数是否增加”判断有没有新帧（STM32 500 帧/秒，控制环 1000 次/秒），`dt` 用**收到帧的时刻**；断帧超过 `ENC_UART_STALE_DECAY_MS=20 ms` 后速度缓慢衰减。速度做 α=0.3 低通。

### 3.6 FOC 电角度与标定

- `θe = normalize(angle_accum × POLAR_PAIRS + ELEC_ANGLE_OFFSET)`；`angle_accum` 是展开后的机械角（±π 跨越处理）。
- `foc_output()` 把电压矢量放在 `θe + 90°`（q 轴），幅值 `Uq`；`Uq=0` 时三相 50% 占空比、不发热。
- 标定（`APP_MODE=2`，2.5 V、20 kHz）：
  1. **对齐**：电角度固定在 0，等 1.5 s，读编码器角 `th0`（转子 d 轴对齐该矢量）；
  2. **扫掠**：电角度每步 +30°，共 3 圈（36 步、每步 400 ms），读机械角累计变化 `Δmech`；
  3. `PP_signed = Δelec / Δmech`（带符号）→ `|PP|` 取整（2804 = 7）；**方向 = sign(PP_signed)**；
  4. `OFFSET = π/2 − PP_signed × th0`（mod 2π）。
- 本次实测：`Δmech = −2.6967 rad`、`Δelec = 18.850 rad` → `PP = 6.990`，方向 = 负，`th0 = 0.1657`。
- 取整后按 `PP = −7` 重算：`OFFSET = π/2 + 7 × 0.1657 = 2.73070`（比直接抄 2.72879 更自洽，差约 0.1°）。
- 两个宏都是**编译期宏**，改完必须重新编译烧录。

### 3.7 方向为负时：为什么开环能转、闭环要取反

- 设转子 d 轴电角度为 β，`foc_output(Uq, θe)` 的力矩 `T ∝ Uq · cos(θe − β)`；标定保证 `θe ≈ β`，所以 `T ≈ k·Uq`：**正 Uq 总是让 β 增大**。
- `PP > 0`：β 增大 ⇔ 编码器角度增大 → 正 Uq → 速度增大 → 速度环是负反馈 ✓
- `PP < 0`：β 增大 ⇔ 编码器角度**减小** → 正 Uq → 编码器速度变负 → 速度环变正反馈（飞车）✗
- 补偿：闭环 `Uq` 取反（等价于对调两根相线 / 使速度反馈取反）。
- **开环**（`MODE_OPENLOOP_SPEED`）没有速度反馈，`openloop_elec` 按 `target_speed × PP` 自己推，所以 `PP=-7` 照样能转——但不能用它证明标定/方向是对的。

### 3.8 自检日志怎么读（`APP_MODE=1`）

流程：编码器探针（20 次）→ 力矩锁轴 1 s（0.1 × `TORQUE_MAX_V` = 0.1 × 8 V = 0.8 V）→ 速度环 2.0 rad/s 跑 30 s。
每秒一行：`t=..s  spd=..  ang=..  stall=..  i2c_bad=..`

| 字段 | 含义 |
|---|---|
| `spd` | 滤波后的测速值，有量化噪声；看 `ang` 每秒差更准 |
| `ang` | 当前角度（0..2π）；稳定转时每秒增加 ≈ 目标转速 |
| `stall` | “100 ms 内角度变化 < 0.05 rad”的累计毫秒；≥300 ms 打一次 `!! 停转#n`，并区分“编码器正常→力矩不足/被卡”与“I2C 失败→通信问题” |
| `i2c_bad` | 每 200 ms 采 5 次编码器，不足 5/5 就 +1；稳态应为 0 |

速度环参数：`KP=0.8, KI=0.5, KD=0.001`，输出限幅 `4.0 V`，斜率 `5 V/s`。

### 3.9 看门狗（Task WDT）怎么坑的

- **三个角色**：`main` 任务（`app_main`，优先级较高，跑 1 ms 控制循环）；`IDLE` 任务（每个核一个，优先级最低，没别的任务可跑时才轮到它，每次运行会“喂狗”）；Task WDT（默认订阅 IDLE0/IDLE1，`CONFIG_ESP_TASK_WDT_TIMEOUT_S=5` → 某 IDLE 5 s 没喂狗就报警，打印当前任务与 backtrace；本项目 `PANIC` 未开 → 只打印、不复位）。
- **为什么饿死**：控制循环用 `esp_rom_delay_us(1000)` 忙等（要 1 ms 精度；`vTaskDelay` 单位是 tick，而 `CONFIG_FREERTOS_HZ=100` → 1 tick = 10 ms，做不了 1 ms）。忙等时任务一直“就绪/运行”，tick 中断照样来，但调度器每次都选优先级更高的 main → IDLE0 永远轮不到 → 5 s 触发。
- **为什么“抽一下”**：WDT 报警/打印 backtrace 要几十 ms（115200 串口 + 一大段文本），期间 main 被抢占 → `motor_update()` 不执行 → **LEDC 保持最后一刻的占空比，定子磁场“冻结”**；转子靠惯性继续转（50 ms 转 0.1 rad 机械角 = 0.7 rad 电角度）→ 磁极滑过冻结的磁场，力矩先正后负 → 顿一下；恢复后开环按 `dt` 一次补上这 0.7 rad 电角度（阶跃）→ 又顿一下。每 5 s 一次 → “匀速转一会抽一下”。日志里 `task_wdt` 时间戳 20796 ms / 25796 ms 正好差 5000 ms。
- **修法**：
  - ① 关掉 CPU0 空闲任务检查（本次，sdkconfig）：0 停顿、最平滑；代价是 CPU0 空闲任务不再被监控（台架测试可接受）。
  - ② 循环里**定期**让出：`if ((ms % 1000) == 0) vTaskDelay(1);` —— 每 1 s 停 10 ms 让 IDLE 喂狗，看门狗可保留；代价是每秒一次 10 ms 微停顿（开环约 0.14 rad 电角度滑移；闭环每周期从编码器重算电角度，恢复后自动对齐）。注意必须用 `vTaskDelay(1)`（1 tick = 10 ms）；`vTaskDelay(pdMS_TO_TICKS(1))` 在 100 Hz tick 下是 **0 tick**，等于没让出。也不能每个循环都加：周期变 ~11 ms，且代码里 `ms` 计数被当毫秒用，30 s 会变成 330 s。
  - ③ 长期方案：控制环放独立高优先级任务 + 1 ms 节拍（或把 `CONFIG_FREERTOS_HZ` 提到 1000），IDLE 自然有 CPU 时间。

### 3.10 数字与噪声

- 编码器 12 位：4096 点/圈 → 1 LSB = 2π/4096 ≈ 0.00153 rad ≈ 0.088°；
- 500 帧/秒时 1 帧 2 ms 内 1 LSB 对应 **0.77 rad/s** → 单帧速度量化噪声大，`spd` 显示抖；`ang` 的每秒差不受此影响。
- `raw` 在 0/2π 附近跳（如 6.12 ↔ 0.06）是正常跨零点。

### 3.11 为什么编码器方向会是“负”的？

- “方向”是**两个约定的相对关系**（不是故障）：
  - 电机的“正转”由代码给 A/B/C 三相的通电顺序决定（`foc_output` 的公式）。**对调任意两根相线**，磁场“正转”的物理方向就反过来；
  - 编码器的“角度增大”由 AS5600 芯片/磁铁的安装朝向决定。**把传感器翻面装**（从磁铁另一侧看）方向也会反过来（把板子绕轴转个角度只改零点，不改方向）。
- 标定时磁场正着扫 3 圈电角度（+18.85 rad = 3/7 圈机械角 ≈ 0.429 圈 → 约 2.69 rad），转子跟着转：这期间**编码器读数变大 → 正；变小 → 负**。
  - 本次：`Δmech = −2.6967 rad` → `PP_signed = 18.85 / (−2.6967) = −6.99` → 负。
  - 11-08 那次是正；中间反复插拔相线、挪编码器/装磁铁，任一处反了方向就会翻转。重标定会如实测出来。
- 开环的旁证：mode 7 里 `openloop_elec += target_speed × PP`，`PP=−7` 时磁场反向转 → 编码器角度反而增大（日志里每秒 +2.1 rad）——正好和“方向为负”一致。
- 想改成“正”：关电 → 对调任意两根相线 → 重跑 `APP_MODE=2`（会得到 `PP=+7` 和新 `OFFSET`）→ 填回重烧，此时软件 Uq 取反自动不生效。**只对调相线不重标定不行**（OFFSET 会错）。

### 3.12 两路编码器 / 1 号电机：哪些不用改、哪些要改

- **`ENC_SDA_GPIO=7` / `ENC_SCL_GPIO=15`**（`src/main.cpp` 顶部）：
  - `ENC_SOURCE_UART=1`（UART 模式）下 `enc_init()` 直接忽略这两个参数（代码里 `(void)sda; (void)scl;`），编码器走 UART1；
  - 只有两种情况还会用：① `ENC_SOURCE_UART=0` 回退到 ESP32 直连 I2C 读 A；② `APP_MODE=5`（AS5600 寄存器诊断，自己在这两脚上建 I2C）。**留着不影响，删了只在切回直连/模式 5 时会坏**。
- **编码器 B 已是“两路联动”**：STM32 `ENC_A_ONLY=0` 同时读 A(PB6/PB7)、B(PB10/PB11)，帧里 `enc1_raw/B_OK/B_MD` 已有；ESP32 `enc_init(0,…)` 在 UART 模式下把 `g_enc[0]`、`g_enc[1]` 都置 ready，`enc_read_raw(1)`/`enc_update(1)` 自动取 B。**不需要改引脚/参数**。
- **1 号电机（B）已支持**（2026-12-18 晚）：
  - `src/main.cpp` 顶部加 `TEST_MOTOR`（0 = 0 号/A 路、相线 GPIO4/5/6；1 = 1 号/B 路、相线 GPIO16/17/18）；自检/开环/标定/逐相测试全部按 `TEST_MOTOR` 选电机、编码器、LEDC 通道（`×3` 偏移）。
  - `foc_config.h`：0 号用 `POLAR_PAIRS`/`ELEC_ANGLE_OFFSET`，1 号用 `POLAR_PAIRS_1`/`ELEC_ANGLE_OFFSET_1`；`motor_update(id)` 按 id 选（开环推进、电角度、Uq 取反都用各自的 PP）。实测 1 号：`th0=0.1074, PP=7.042 → −7, OFFSET=2.32260`。
  - 用法：`APP_MODE=2` + `TEST_MOTOR=1` → 标定；`APP_MODE=1` + `TEST_MOTOR=1` → 自检（30 s 实测 2.08 rad/s，`stall=0`）。
  - 两台**同时**闭环还没做：循环里要同时 `motor_update(0)` + `motor_update(1)`，保护/日志按两路适配。
- 如果只是把 B 电机**装到 0 号通道**（替换 A 电机、用 A 编码器）：把 `TEST_MOTOR` 设回 0，重新标定 + 填 0 号参数即可。

---

## 4. 排查顺序（照着走）

1. **数据源对不对**：日志有 `ENC UART OK` 吗？`ENC_SOURCE_UART` 与接线是否一致？
2. **看帧**：`A_OK`/`B_OK` 与帧率（`flags` 或链路诊断固件的 `link:` 行）
   - `A_OK=1`（B 接上则 `B_OK=1`）、~500 帧/秒 → 编码器 OK；
   - `A_OK=0` 或 `B_OK=0`、~10 帧/秒 → 对应路 STM32 读超时：查线序/上拉/3.3 V/GND/是否并联 ESP32；断电重启或等 `rec=`/`recB=` 自动恢复。
3. **电机能不能转**（不依赖编码器）：`APP_MODE=7` 开环 2.5 V
   - 不转 → 功率级：量 VM=12 V、EN=3.3 V、三相线、电源保护；
   - 转但抽动 → 看 `task_wdt`（§3.9）。
4. **标定**：`APP_MODE=2`，看 `机械角总变化` 是否 ≈ ±2.69 rad、`采样 36/36`、`方向`、`PP`、`OFFSET`
   - 机械角 ≈ 0 → 没电（同 3），不是标定问题；
   - 拿到值 → 写 `foc_config.h` → 重烧。
5. **闭环**：`APP_MODE=1`，看 `spd/ang/stall/i2c_bad`、`task_wdt`
   - 锁住 + Uq 顶限幅 + ang 不变 → 方向/标定不对；
   - `!! 停转` 且 `I2C=5/5` → 力矩不足/负载；`I2C<5/5` → 编码器通信。

---

## 5. 本次改动清单

| 文件 | 改动 |
|---|---|
| [lib/FOC/foc_config.h](lib/FOC/foc_config.h) | 0 号：`POLAR_PAIRS=-7`、`ELEC_ANGLE_OFFSET=2.73070`；1 号：`POLAR_PAIRS_1=-7`、`ELEC_ANGLE_OFFSET_1=2.32260`（2026-12-18 标定）；`ENC_SOURCE_UART=1` |
| [lib/FOC/esp_hw_link.cpp](lib/FOC/esp_hw_link.cpp) | `motor_update(id)` 按 id 选每台电机的 PP/OFFSET（开环、电角度、Uq 取反都用各自的 PP） |
| [src/main.cpp](src/main.cpp) | `APP_MODE=1`；`TEST_MOTOR`（0/1 选测试电机：编码器、相线、LEDC 通道、标定建议）；观测模式 20 ms 采样 |
| [stm32/src/main.cpp](stm32/src/main.cpp) | `ENC_A_ONLY=0`（A+B 两路）；`ENC_I2C_RECOVER_AFTER=5` + `enc_i2c_recover()`/`enc_i2c_recover_b()` 两路自动恢复；调试行加 `rec=`/`recB=` |
| [sdkconfig.esp32-s3-devkitc-1](sdkconfig.esp32-s3-devkitc-1) | 关闭 `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0`（含旧别名 `CONFIG_TASK_WDT_CHECK_IDLE_TASK_CPU0`） |

**复现/验收**：① 烧 STM32（ST-Link）和 ESP32；② `APP_MODE=2` + `TEST_MOTOR=0/1` + 12 V → 得到该电机的 PP/OFFSET；③ 写回 `foc_config.h` → `APP_MODE=1` 重烧 → 看 30 s 日志：`ang` 每秒 +2.0、`stall=0`、`i2c_bad=0`、无 `task_wdt`（0 号实测 2.05、1 号实测 2.08 rad/s）。

**遗留**：两台电机**同时**闭环未做（需双电机循环 + 两路保护/日志）；`B_WARN` 磁场临界告警（读数正常可用，建议调磁铁间隙）；`实测转速` 显示噪声未处理（可加长测速窗口）；自检 30 s 后自动停（要持续转可改 `SPEED_TEST_SECONDS` 或用持续版本）。
