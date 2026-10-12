# RA 工程结构约定

> 目的：**让"代码该放哪"这件事不需要讨论**。
> 结构立得早，后期不会变成一锅粥。

---

## 为什么要有这份文档

参考工程 `D:\RM\RC` 的教训：

- **38 个 .c/.h 全堆在 `User/` 一个目录下** —— 找一个模块要靠文件名猜
- 改动散落在生成文件里 —— CubeMX 一重新生成就有冲突风险

RA 从第一天就把结构立好，规则只有两条，但必须严格遵守。

---

## 两条铁律

### 铁律 1：`Core/` 是 CubeMX 的地盘，不要往里面加文件

| 目录 | 归属 | 规则 |
|---|---|---|
| **`Core/`** | **STM32CubeMX** | 只放生成物。改动**只能写在 `USER CODE BEGIN/END` 段内** |
| **`App/`** | **你** | 所有手写代码。CubeMX 永远不碰这里 |

这样物理隔离的好处：**CubeMX 重新生成代码时，不可能覆盖你的任何文件**，也不需要你记住哪些文件是"半生成半手写"的。

> ⚠️ 每次从 CubeMX 重新生成后，先跑一次编译确认没坏，再继续写代码。

### 铁律 2：`App/` 内部分四层，依赖只能向下

```
App/
├── Bsp/        板级驱动：寄存器 / HAL 的直接封装
├── Devices/    器件驱动：具体芯片与设备的协议
├── Control/    控制算法：纯计算，不碰硬件
└── App/        应用逻辑：任务体、状态机、业务流程
```

| 层 | 可以依赖 | 不可以依赖 | 例子 |
|---|---|---|---|
| `Bsp/` | HAL、CMSIS、**`main.h`**（见下） | `Devices/` `Control/` `App/` | `bsp_led.c` `bsp_serial.c` `bsp_can.c` |
| `Devices/` | `Bsp/` | `Control/` `App/` | `dvc_m3508.c` `dvc_servo.c` |
| `Control/` | 数学库 | **任何硬件头文件** | `alg_pid.c` `kinematics.c` |
| `App/` | 下面三层都行 | — | `app_led.c` `app_report.c` `app_system.c` |

**为什么 `Control/` 不许碰硬件**：这样运动学和 PID 可以在 PC 上用 Python 对拍验证，
不必每次都烧板子试。这条规则值很多调试时间。

#### ⚠️ 唯一的分层例外：`Bsp/` 可以 include `main.h`

`main.h` 里有 CubeMX 生成的**引脚标签宏**（`LED_R_Pin` / `LED_G_Pin` / `LED_B_Pin` …），
它们是板级定义的一部分，而 `Bsp/` 正是"板级驱动"层 —— 用它们是合理的。

**但仅限 `Bsp/` 层。** `Devices/` `Control/` `App/` 三层**不要** include `main.h`：

- 上三层要用引脚，应该由 `Bsp/` 提供接口（例如 `Bsp_Led_Set()`），而不是自己去操作 GPIO
- `Control/` 更是连 `Bsp/` 都不该依赖，只做纯计算

> 判断方法：**在 `Devices/` 及以上的文件里看到 `HAL_GPIO_` 或 `GPIOx`，就是分层错了。**

#### 叶子层：`App/Params/` 各层均可包含

`App/Params/`（参数总表）是**叶子层**：只 include `<stdint.h>`，
不引用任何其它工程头 —— 因此 `Bsp/`、`Devices/`、`Control/`、`App/`
各层都可以包含它，不违反「依赖只能向下」。

---

## 命名约定

| 前缀 | 含义 | 例子 |
|---|---|---|
| `bsp_` | 板级驱动（Board Support Package） | `Bsp_Led_Set()` `Bsp_Serial_Printf()` |
| `dvc_` | 器件驱动（Device） | `Dvc_M3508_Init()` |
| `alg_` | 算法（Algorithm） | `Alg_Pid_Update()` |
| `app_` | 应用（Application） | `App_Led_TaskLoop()` |

**函数名 = 大驼峰带前缀，文件名 = 小写下划线带前缀。**
一眼就能看出一个函数属于哪一层，以及该去哪找它的实现。

---

## 当前文件

```
RA/
├── Core/                    ← CubeMX 生成（不要手工加文件）
│   ├── Inc/  can.h gpio.h main.h tim.h usart.h FreeRTOSConfig.h ...
│   └── Src/  main.c freertos.c can.c tim.c usart.c syscalls.c ...
├── App/                     ← 手写代码
│   ├── Bsp/
│   │   ├── bsp_led.h/.c         RGB 指示灯（PH10/11/12）
│   │   ├── bsp_serial.h/.c      调试串口 + printf 重定向 + 互斥锁 + 中断接收
│   │   └── bsp_buzzer.h/.c      无源蜂鸣器（PD14 / TIM4_CH3）
│   └── App/
│       ├── app_system.h/.c      系统入口（初始化 / 异常处理 / 启动横幅）
│       ├── app_console.h/.c     最小命令行（5 条命令）
│       ├── app_led.h/.c         指示灯语义（非阻塞跑马灯）
│       ├── app_buzzer.h/.c      音效（非阻塞状态机 + 开机提示音）
│       └── app_report.h/.c      周期状态上报
├── cmake/                   ← 构建脚本
├── CMakeLists.txt           ← 新增模块在这里注册（APP_MODULES）
├── RA.ioc                   ← CubeMX 工程
└── openocd_daplink.cfg      ← 烧录配置
```

### 已占用的硬件资源

| 引脚 | 外设 | 用途 |
|---|---|---|
| PD0 / PD1 | CAN1 | M3508 电机总线 |
| PA9 / PB7 | USART1 | **调试串口 ↔ 电脑**（⚠️ 丝印写的是 "UART2"） |
| PG14 / PG9 | USART6 | 香橙派（6 字节指令帧，115200，已实现）|
| PE9 / PE11 / PE13 | TIM1_CH1/2/3 | 三路舵机 PWM |
| **PD14** | **TIM4_CH3** | **无源蜂鸣器** |
| PH10 / PH11 / PH12 | GPIO | RGB 指示灯 |
| PA13 / PA14 | SWD | 调试 |

### ⚙️ CubeMX 里需要补的外设

新增 `App/Bsp/` 下的驱动时，若它依赖某个外设，**必须先在 CubeMX 里配好**，
否则编译会报「`htimX` undeclared」之类的错。这是**故意的** ——
让配置缺失早点暴露，而不是运行时才发现。

**蜂鸣器所需的 TIM4 配置**（`Timers → TIM4`）：

| 项 | 值 |
|---|---|
| Clock Source | Internal Clock |
| Channel3 | **PWM Generation CH3** |
| 引脚 | **PD14**（选 Channel3 后自动分配） |
| Prescaler | **83** |
| Counter Period | **999** |
| Counter Mode | Up |
| auto-reload preload | Enable |

推导：`84MHz(APB1定时器) ÷ 84 = 1MHz` 计数（1 tick = 1µs）；
`1MHz ÷ 1000 = 1kHz` PWM 刷新率。

> ⚠️ **改了 `.ioc` 就别同时开着编辑器改同一个文件** —— 实测撞过文件锁，
> 两边会互相覆盖。

## 生成文件里只留一行调用

`Core/Src/main.c` 和 `freertos.c` 是 CubeMX 生成的。改动写在 `USER CODE` 段里虽然
不会被覆盖，但在生成文件里堆手写逻辑有个实际坏处：**换芯片、重建工程、或别人接手时，
得先去生成文件里翻"哪些是人工加的"**。

所以约定：**生成文件里只留函数调用，实现放 `App/`**。

| 生成文件 | 里面只有 | 实现在 |
|---|---|---|
| `main.c` | `App_System_Init();` | `App/App/app_system.c` |
| `freertos.c`（钩子） | `App_System_OnStackOverflow(name);` | `App/App/app_system.c` |
| `freertos.c`（任务桩） | `App_Led_TaskLoop();` 等 | `App/App/app_led.c`、`app_report.c` |

### 任务桩

`freertos.c` 里的三个任务体**只做两件事**：调 App 层的函数、延时。

```c
void StartArmHouseTask(void *argument)
{
  /* USER CODE BEGIN StartArmHouseTask */
  App_Led_TaskLoop();   /* 不会返回 */
  /* USER CODE END StartArmHouseTask */
}
```

任务体应该薄到"扫一眼就知道系统有几件事在跑"。

| 任务 | 优先级 | 周期 | 桩里现在调的 | 以后要接的 |
|---|---|---|---|---|
| `armCtrlTask` | **40 (High)** | 1 ms | （空） | `Arm_Control_Task1kHz()` |
| `armCommTask` | 24 (Normal) | 5 ms | `App_Report_TaskLoop()` | `App_Comm_TaskLoop()` |
| `armHouseTask` | 8 (Low) | 250 ms | `App_Led_TaskLoop()` | 状态灯语义 |

---

## 怎么加一个新模块

以"加 M3508 电机驱动"为例：

**1. 建文件**（放对应层的目录）

```
App/Devices/dvc_m3508.h
App/Devices/dvc_m3508.c
```

**2. 注册到构建**

编辑根目录 `CMakeLists.txt` 的 `APP_MODULES`：

```cmake
set(APP_MODULES
    App/Bsp/bsp_led.c
    App/Bsp/bsp_serial.c
    App/Devices/dvc_m3508.c      # <- 加这行
    App/App/app_led.c
    App/App/app_report.c
)
```

头文件路径已经在 `target_include_directories` 里全部暴露了，
所以代码里直接 `#include "dvc_m3508.h"` 即可，不用写相对路径。

**3. 编译验证**

```powershell
cd D:\RM\RoboArm\RA
cmake --build build/Debug
```

---

## 待办：把 RC 的模块移过来

| RC 文件 | 移到 | 需要做什么 |
|---|---|---|
| `dvc_motor.c/.h` | `App/Devices/dvc_m3508.c/.h` | 改 CAN 句柄、电机 ID 映射；去掉底盘耦合 |
| `alg_pid.c/.h` | `App/Control/alg_pid.c/.h` | 基本可直接用 |
| `pos_loop.c` | `App/Control/` | 底盘位置环，需按机械臂改写 |
| `app_console.c` | `App/App/app_console.c` | **框架可移，命令表要重写**（1447 行里一半是底盘命令） |
| `drv_can.c` | `App/Bsp/bsp_can.c` | 改逻辑总线抽象 |

⚠️ 移植时**不要把 RC 的 `User/` 整体复制过来** —— 那正是要避免的。

---

## 关节方向约定（★ 已实机确定，不要随意改）

```
正电流 (+)  ->  顺时针转  ->  ang 增大
负电流 (-)  ->  逆时针转  ->  ang 减小
```

| 关节 | 电机 | `Dir_Sign` |
|---|---|---|
| 肩 shoulder | ID 1 | **+1** |
| 肘 elbow | ID 2 | **−1** |

**两个关节行为必须一致** —— IK、PID、轨迹都依赖"同一符号约定在所有关节上成立"。

### 为什么需要 `Dir_Sign`

电机装到关节上之后，**编码器极性和电流极性都可能和机架坐标系不一致**。
`Dir_Sign` 把"硬件方向"映射到"物理方向约定"。

⚠️ **必须同时作用于电流输出和角度反馈**（见 `motor_output()` / `update_feedback()`）：
只翻一个会让 PID 变成**正反馈** —— 误差越修越大，直接飞车。

### 怎么验证方向是对的

**方法一（不通电，最安全）**：
```
1. zero
2. 用手把关节【顺时针】推一个角度
3. 敲 motor
4. ang 应该【增大】
```

**方法二（通电，小电流）**：
```
1. zero
2. motor test <关节> +200
3. 敲 motor，ang 应该【增大】
```

**不符就现场翻**（不用改代码重烧）：
```
dir <关节> <+|->        例如 dir 1 + 或 dir 0 -
```

> ⚠️ 改完 `dir` 要**重新 zero** —— 零点定义会跟着方向一起翻。

### 关节行程与软限位（★ 已实机确定）

| 关节 | 折叠位 | 展开极限 | 展开方向 | 软限位（留 0.1 余量） |
|---|---|---|---|---|
| 大臂 shoulder | **0 rad** | **+1.803 rad**（103.3°） | **顺时针**（ang 增大） | [−0.100, +1.903] |
| 小臂 elbow | **0 rad** | **−3.000 rad**（−171.9°） | **逆时针**（ang 减小） | [−3.100, +0.100] |

**折叠位 = 初始位 = 上电位 = 0 rad。**
机械硬挡块把上电位置约束在折叠位，所以**上电 ang=0 天然就是机械零位**，
不需要手动标定（前提：上电前臂停在折叠位）。

> ⚠️ **两个关节的展开方向相反**。虽然"顺时针 = ang 增大"对两者都成立
> （`Dir_Sign` 已各自归正），但**做逆解输出关节角时要按各自的符号约定来**，
> 否则一个关节会朝反方向走。

**软限位机制**（`run_control()` 里，**判断在 PID 之前**）：
- 角度越界 → 立刻 `Out = 0` + 清 PID，并置 `Limit_Hit`
- 判断放在 PID 之前是为了避免积分 windup（否则回到范围内会猛冲）
- 每拍都确认 `Out = 0`（开环模式下 Out 不会被覆盖，必须显式清）
- 回到范围内会清一次 PID

**现场调整**（不用重烧）：
```
limit <关节> <下界> <上界>      例: limit 0 -0.1 1.9
```

---

### 舵机 / 腕关节（★ 已实机确定）

**硬件**：TIM1 三通道，50Hz，1 计数 = 1µs（`Compare` 值就是脉宽微秒数）

| 通道 | 引脚 | 用途 | 行程 |
|---|---|---|---|
| **CH1** | **PE9** | **腕关节**（保持末端水平）| 270° |
| CH2 | PE11 | 夹爪 | 待标定 |
| CH3 | PE13 | 夹爪 | 待标定 |

**舵机脉宽映射（用户实测确认）**：`0.5ms -> 0°`，`2.5ms -> 270°`
=> `139° = 1529.6µs`

**腕关节联动公式**：

```
舵机角(度) = (K1 × 大臂角 + K2 × 小臂角) × 180/π + bias(度)
             K1/K2 无量纲，bias 单位是度
```

| 参数 | 值 | 依据 |
|---|---|---|
| `K1` | **+1.0** | 大臂抬高 → 舵机应增大（用户确认）|
| `K2` | **−1.0** | 小臂抬高 → 舵机应增大 |
| `bias` | **139.0 度** | **实测：折叠位（两关节都 0）时舵机应在 139 度** |

**⚠️ 默认 `gain = 0`（不联动）**，必须现场从 0 慢慢往上加：
```
wrist on
wrist gain 0.2     先 20%
pos 0 0.5          大臂动，看腕关节跟不跟、方向对不对
wrist gain 1.0     方向对了再加满
```

**⚠️ 已知行程隐患**：走满行程需要腕关节转 189°，而 `139 + 189 = 328°`
超出 270° 行程（镜像方向 −50° 也超）。因为 139° 偏一端，只剩 131° 余量。
实际任务不会两关节同时走满，且小臂只用 0~−1.5，所以大概率够用 ——
**但标定时必须盯住，撞极限立刻 `wrist off`。**

### 关于 `ang` 的单位与含义

`ang` 是 **关节（输出轴）角度，单位 rad**，不是电机转子角度：

```
ang = (相对零点的转子计数 / 8192) × 2π ÷ 19.2032 × Dir_Sign
       └── 转子圈数 ──┘                    └─ 减速比 ─┘
```

分辨率约 **0.0023°**（受 C620 回传的机械角度量化限制）。

⚠️ 编码器是**单圈增量**：输出轴转满一圈（157313 个转子计数）后绕回，
所以 `ang` 只在**一圈以内**无歧义。机械臂关节行程远小于一圈，够用。

---

## 踩过的坑（移植 HAL 代码时注意）

### 1. `HAL_CAN_AddTxMessage` 返回的是**位掩码**，不是索引

```c
/* HAL 内部实现： */
transmitmailbox = (tsr & CAN_TSR_CODE) >> CAN_TSR_CODE_Pos;  // 索引 0/1/2
*pTxMailbox     = (uint32_t)1 << transmitmailbox;            // 但返回 0x01/0x02/0x04
```

所以**不能**再左移一次。本工程曾经写成 `s_tx_pending |= (1UL << used_mailbox)`，
导致掩码位位置和寄存器位位置不在同一坐标系，**发送完成永远检测不到**
（现象：`tx: sub` 一直涨，`ok` 恒为 0）。

修法：统一用 HAL 的位掩码（bit0/1/2）做 `pending`，轮询时把寄存器位左移 0/8/16。

> 教训：**HAL 的"句柄/掩码"类输出参数，用之前先去看 HAL 源码怎么赋值的**，
> 别照名字猜。

### 2. `--specs=nano.specs` 默认不支持 `%f`

newlib-nano 为了省 Flash **砍掉了浮点格式化** —— `printf("%f")` 输出**空白**，
不报错、不警告，非常隐蔽（现象：`ang=rad`，等号后面什么都没有）。

两个选择：

| 方案 | 代价 |
|---|---|
| 加链接选项 `-u _printf_float` | 多约 10KB Flash |
| **用整数定点格式化**（本工程选这个） | 自己写，见 `App_Console_FmtF()` |

### 3. `.Replace()` 链式调用的陷阱（脚本操作文件）

```powershell
# ✗ 这样写很危险：
$c = [System.IO.File]::ReadAllText($p, [System.Text.Encoding]::UTF8)  # 失败会返回 $null
$c = $c.Replace(...)                                                  # $null.Replace -> 报错，$c 保持 $null
[System.IO.File]::WriteAllText($p, $c, ...)                           # 把空内容写回去！
```

**本工程曾因此把一个源文件清空。** 教训：写文件前先判断内容非空/替换是否成功：

```powershell
if ($c -and $c.Contains($old)) { ... }
```

---

## 检查清单

新增代码前问自己三个问题：

- [ ] 这个文件在 `Core/` 里吗？→ **是就放错了**
- [ ] 它依赖了上层的头文件吗？（比如 `Control/` 里 include 了 `main.h`）→ **是就违反分层**
- [ ] 注册进 `CMakeLists.txt` 的 `APP_MODULES` 了吗？→ **没有就编译不到**
