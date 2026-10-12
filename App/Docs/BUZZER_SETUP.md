# 蜂鸣器开机提示音 · 配置说明

## 现状

软件**已全部写好**，编译**故意失败**，报：

```
App/Bsp/bsp_buzzer.c:30: error: 'htim4' undeclared; did you mean 'htim1'?
```

**这是设计成这样**——让配置缺失早点暴露，而不是烧进去之后才发现蜂鸣器没声。
你只要在 CubeMX 里补上 TIM4 就能编过。

---

## 你要做的：CubeMX 加 TIM4

⚠️ **先关掉正在编辑 `RA.ioc` / `Core/` 的编辑器**，再在 CubeMX 里操作。
实测撞过文件锁（Win32 1175），两边同时改会互相覆盖。

### 第 1 步：配置 TIM4

打开 `D:\RM\RoboArm\RA\RA.ioc` → **Timers → TIM4**

| 项 | 值 |
|---|---|
| Clock Source | **Internal Clock** |
| **Channel3** | **PWM Generation CH3** |
| Counter Settings → Prescaler | **83** |
| Counter Settings → Counter Period | **999** |
| Counter Mode | Up |
| auto-reload preload | **Enable** |

选完 Channel3 后，引脚图上 **PD14** 会自动变成绿色（`TIM4_CH3`）。

### 第 2 步：确认引脚

在引脚图上点 **PD14**，确认它是 `TIM4_CH3`。

> 📌 **PD14 是 C 板蜂鸣器的固定引脚**，不要改到别的脚。
> 驱动电路是 `LS1 + Q5 三极管 + R40 510R + D5 1N4148 续流`。

### 第 3 步：生成代码

点 **GENERATE CODE**。

> ⚠️ 生成后**先编译一次**再继续：
> ```powershell
> cd D:\RM\RoboArm\RA
> cmake --build build/Debug
> ```
> 因为 CubeMX 会重新生成 `Core/` 下的文件，要确认没被改坏。

### 第 4 步：验证

重新配置 CMake（新增了 TIM4，构建清单变了）并编译：

```powershell
cd D:\RM\RoboArm\RA
cmake --preset Debug
cmake --build build/Debug
```

应该 `BUILD OK`、0 错误 0 警告。然后烧录：

```powershell
openocd -f openocd_daplink.cfg -c "program build/Debug/RA.elf verify reset exit"
```

---

## 参数怎么来的

```
APB1 定时器时钟 = 84 MHz
  ÷ (Prescaler+1) = 84MHz / 84   = 1 MHz    → 1 tick = 1 µs
  ÷ (Period+1)    = 1MHz / 1000  = 1 kHz    → PWM 每 1ms 刷新
```

**为什么用 1MHz 计数**：这样「频率的倒数就是周期微秒数」，算起来直观：

```
周期(µs) = 1,000,000 / 频率(Hz)
440Hz  → 2272.7µs → 取 2273µs → 实际 439.9Hz（偏 0.02%，听不出）
```

---

## 开机提示音是什么

三个上行音 + 收尾长音（大三和弦琶音，C5 → E5 → G5 → C6）：

| 音 | 频率 | 时长 |
|---|---|---|
| C5 | 523 Hz | 110 ms |
| 休止 | — | 25 ms |
| E5 | 659 Hz | 110 ms |
| 休止 | — | 25 ms |
| G5 | 784 Hz | 110 ms |
| 休止 | — | 25 ms |
| C6 | 1047 Hz | 260 ms |

**总时长约 0.7 秒**，播完自动静音。

> 💡 **上行音 = 正常启动**，这是通用惯例（无人机、主板自检音都是这个思路）。
> 以后可以加：**下行音 = 关机/异常**，这样不用看屏幕就知道状态。

想换旋律，只改 `App/App/app_buzzer.c` 里的 `STARTUP_TUNE[]` 表：

```c
static const BuzzerNote_t STARTUP_TUNE[] =
{
    { BSP_BUZZER_C5, 110U },   /* freq_hz, dur_ms */
    { 0U,             25U },   /* freq_hz = 0 表示休止符 */
    ...
};
```

常用音名频率宏都在 `bsp_buzzer.h` 里（`BSP_BUZZER_C4` ~ `BSP_BUZZER_C6`）。

---

## 代码结构

按分层放的，和现有模块一致：

| 文件 | 层 | 职责 |
|---|---|---|
| `App/Bsp/bsp_buzzer.c/.h` | 板级驱动 | 「发某个频率的声音」——纯硬件动作 |
| `App/App/app_buzzer.c/.h` | 应用层 | 「什么时候发什么音」——旋律表 + 状态机 |

**关键设计：非阻塞状态机**

播放整段旋律要 700ms。如果在那里 `osDelay` 硬等，会把整个任务卡住
（指示灯就跑不动了）。所以 `App_Buzzer_TaskLoop(tick_ms)` 只按 tick
推进一小步就返回，和 `App_Led_TaskLoop()` 共用 `armHouseTask`（周期 10ms）：

```c
for (;;)
{
    App_Led_TaskLoop(HOUSE_PERIOD_MS);
    App_Buzzer_TaskLoop(HOUSE_PERIOD_MS);
    osDelay(HOUSE_PERIOD_MS);
}
```

---

## 预期现象

上电后：

1. **约 0.2 秒** —— 等待 USB-TTL 就绪（这段是静音的）
2. **"叮-咚-叮~"** 三音上行 + 收尾长音（约 0.7 秒）
3. 同时**三色灯开始跑马灯**（红→绿→蓝→全灭，各 250ms）
4. **串口打出启动横幅**和 `ra> ` 提示符

声音和灯是**并行**的，不会互相阻塞。

---

## 如果没声音

| 现象 | 可能原因 |
|---|---|
| **完全没声** | ① TIM4 没配（编译都过不了）② 没烧新固件 ③ 板子没供电（蜂鸣器靠 24V 输入的板载电源） |
| **一直长鸣不停** | 比较值没清 0；检查 `Bsp_Buzzer_Init()` 有没有被调用 |
| **声音很轻** | 无源蜂鸣器在**非谐振频率**（4000Hz）上声压小；把音换成靠近 4000Hz 的（比如 B7≈3951Hz）会响很多 |
| **音高不对** | 频率表算错；或 PRESCALER 不是 83（那 1µs 的假设就不成立） |

> 💡 **"声音很轻"这条值得注意**：无源蜂鸣器有**谐振点**，标称 4000Hz。
> C5~C6（523~1047Hz）离谐振点较远，可能偏轻。
> 如果嫌小，把旋律整体上移到 2000~4000Hz 区间（听觉上会很尖，但响得多）。
