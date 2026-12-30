# STM32 机械臂 · 香橙派视觉跟随

基于 RoboMaster C 板（STM32F407IGHx）的机械臂固件。在 RA 参考工程上移植，集中管理红、蓝区参数，通过串口接收香橙派的视觉目标。仓库名沿用早期电机测试工程，以下入口对应当前 `main` 分支。

## 从哪里读起

| 想弄清的问题 | 入口 |
| --- | --- |
| 目标怎么传给机械臂？ | [视觉跟随协议](App/Docs/视觉跟随协议.md) 第 2–6 节：帧格式、回应、时序和坐标系 |
| 红区与蓝区差在哪？ | [参数初值与覆盖逻辑](App/Params/app_params.c) · [整机参数总表](App/Docs/整机参数总表.md) |
| 怎么对照上位机实现？ | [香橙派 Python 示例](App/Docs/orangepi_track_example.py) · [指令表](App/Docs/指令表.md) |

**读参数时先找 `g_params_all`。** `App_Params_InitZones()` 把红区 `[0]` 复制到蓝区 `[1]`，再调用 `params_blue_overrides()` 覆盖差异项。要比较两套参数，需同时查看初值和覆盖项，而不是只看旧模板的 `Core/Inc/app_config.h`。

## 两个串口的分工

| 用途 | 端口 | 参数 |
|---|---|---|
| **上位机协议（香橙派）** | **USART1**：4pin 口 `pin1=PB7(板RX)`、`pin2=PA9(板TX)`、`pin3=GND` | **115200 8N1** |
| 调试台（控制台） | **软件串口 PF0(TX)/PF1(RX)**：8pin 排针 `pin8=PF0`、`pin6=PF1`、`pin2=GND` | **9600 8N1** |
| ~~USART6（3pin 口）~~ | 已弃用（RX 被外部低阻按住） | — |

注意板上丝印与外设编号不同：上位机使用标有 **UART2 的 4 针口**，对应 **USART1**。接线前请核对所用板卡与[协议第 1 节](App/Docs/视觉跟随协议.md)是否一致。

> **安全提示**：阅读源码不需要连接设备。示例的 `--selftest` 是生成测试轨迹，不等于与执行器隔离。不要在带动力的机械臂上盲试；先读协议第 8 节，确保动力隔离、急停和场地条件满足要求。

<details>
<summary>构建与烧录参考（仅构建时不要执行烧录命令）</summary>

以下保留原工程命令。构建产物、烧录校验和实机运行是三个不同的结果。烧录会改写设备并复位，执行前必须确认目标和现场安全条件。

```bash
# 构建（工具链无 Build 模式，用 Prepare）
pwsh tools/Invoke-Stm32Workflow.ps1 -ProjectDir . -Mode Prepare
# 产物：build/debug/m3508_can1_test.elf/.hex/.bin
# 烧录（CMSIS-DAP + OpenOCD）
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
        -c "adapter speed 2000" \
        -c "program build/debug/m3508_can1_test.hex verify reset exit"
```

</details>

文档有歧义或构建报错？[提交反馈](https://github.com/ll12136/m3508_can1_test/issues/new?template=report.yml)时附上分支或提交号、文档位置和首条错误；不必连接设备复现。

## 历史资料

以下保留原仓库中的上游模板说明（`PieceZhang/STM32-CAN-M3508-M2006-GM6020`）和早期工程记录，供对照追溯。**其中的调参、接线及运行模式不作为当前分支的操作指南。**

<details>
<summary>展开历史原文 · 非当前分支指南</summary>

# STM32-CAN-M3508-M2006-GM6020

使用robomaster官方C板基于CAN总线驱动M2006电机（M3508、M2006、GM6020均可使用），程序使用CubeMX基于1.25.0版固件库生成，大部分核心程序参考自官方例程。  

主要工作为将官方使用的1.18.0版CubeMX固件使用1.25.0版固件改写，改写了已经弃用的一些函数和宏，仍使用中断接收。

## ★ 调参入口（先看这里）

整个工程要调的东西全部集中在**同名的一对文件**里，其它 `.c` 不用翻：

| 文件 | 放什么 |
|---|---|
| `Core/Inc/app_config.h` | 所有**常量**：运行模式、电机方向与减速比、位置环/速度环增益、限流、到位容差、舵机频率/脉宽/平滑速度 |
| `Core/Src/app_config.c` | 所有**表和变量（初值）**：上电舵机初始位置 `servo_boot_deg_*`、**命令总表 `arm_poses[]`**（0x01~0x0B 每条的大臂/小臂角度、先动/后动、三个舵机角度）、舵机接线与行程 `servo_config[]`、`arm_first_axis_mode` |

**命令总表**一条命令一行，每条一眼看完（`arm_poses[]`，命令 0x01~0x0B）：

```c
/*  大臂°           小臂°           先动轴               后动轴                 舵机 1/2/3°        命令 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160, 30, 30} },  /* 0x01 待机 */
{     60,           90,      MOTOR_INDEX_FOREARM, MOTOR_INDEX_ARM,     {160,  0,  0} },  /* 0x02 竖直 */
{    120,           90,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160,  0,  0} },  /* 0x03 夹取 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {160, 30, 30} },  /* 0x04 只动舵机 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {160, 30, 30} },  /* 0x05 只动舵机 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {160, 30, 30} },  /* 0x06 只动舵机 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {160, 30, 30} },  /* 0x07 只动舵机 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160, 30, 30} },  /* 0x08 整条姿态 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160, 30, 30} },  /* 0x09 整条姿态 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160, 30, 30} },  /* 0x0A 整条姿态 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {160, 30, 30} },  /* 0x0B 整条姿态 */
```

（`ARM_ANGLE_KEEP` = 这条不动这个轴；`ARM_AXIS_NONE` = 没有这个轴。
 命令号是**连续的字节**：0x01…0x09、0x0A、0x0B。）

每条命令**执行完**（轴到位 + 舵机转到位）会往命令串口回一个 `0x66`；
超过 `APP_TASK_TIMEOUT_MS`（默认 30 秒）没做完就**直接软复位**，
复位后 `arm_reset_by_timeout` 会是 1，可以直接看出"刚才是超时重启的"。

- `.h` 里的常量改完**要重新编译烧录**。
- `.c` 里的表和变量都在 RAM 里、都是 `volatile`，可以在 **Ozone 里在线改**（改完发一次对应命令生效；上电初始角度按一下板子复位生效）。
- 下面「电机方向标定」一节里写的路径已经过时：`MOTOR_DIRECTION_SIGN` 现在在 `Core/Inc/app_config.h` 的第 2 节。

## 怎么自己加一条指令（只改 2 个地方，不用碰逻辑代码）

命令分发、时序、完成应答、超时保护全是通用代码，加一条指令**只需要往表里加一行**。

### 第 1 步：在命令总表末尾加一行

文件：`Core/Src/app_config.c` → `arm_poses[]`

```c
 { ...原有的 11 行... },
 { 30,   60,   MOTOR_INDEX_ARM,  MOTOR_INDEX_FOREARM, { 160, 30, 30 } },  /* 0x0C 我的新姿态 */
```

### 第 2 步：把命令条数 +1

文件：`Core/Inc/app_config.h` → 第 1 节

```c
#define ARM_POSE_COUNT 12U      /* 原来是 11 */
```

改完重新编译烧录。命令 `0x0C` 立刻可用（串口 HEX 模式发单字节 `0C`）。

### 那一行怎么写（三种类型）

| 想要的效果 | 大臂° / 小臂° | 先动轴 / 后动轴 |
|---|---|---|
| **整条姿态**：两个轴依次动 + 舵机也动 | 都填角度 | `MOTOR_INDEX_ARM` / `MOTOR_INDEX_FOREARM`（谁先谁后自己排） |
| **只动一个轴**（另一个别动） | 要动的填角度，不动的填 `ARM_ANGLE_KEEP` | 先动填要动的那个轴，后动填 `ARM_AXIS_NONE` |
| **只动舵机**（两个轴都别动） | 两个都填 `ARM_ANGLE_KEEP` | 两个都填 `ARM_AXIS_NONE` |

角度单位是**度**，正数 = 标定的正方向，基准是**各自的上电位置**；
符号统一由 `app_config.h` 第 2 节的 `MOTOR_DIRECTION_SIGN` / `MOTOR_FOREARM_DIRECTION_SIGN` 决定。

### ⚠ 注意：命令号必须连续

`arm_poses[i]` 对应的命令号就是 `i + 1`。所以：

- 想加 `0x0C` → 直接加一行、`ARM_POSE_COUNT` 改成 12 ✅
- 想跳到 `0x20` → 中间 `0x0C`~`0x1F` 也得各占一行（不需要动的就填"只动舵机"或"整条姿态但角度都不变"），
  并且 `ARM_POSE_COUNT` 要设成 `0x20 = 32`，否则那些字节会被当成无效命令忽略（计入 `ignored_bytes`）。

### 可选：让调试脚本也显示新命令

`tools/Read-MotorState.ps1` 里的 `$POSE_COUNT` 改成同一个数，读数时就会把新命令一起打出来。
**这只是显示用，不改也不影响固件。**

### 什么情况才需要改逻辑代码

只有"不属于姿态表这条体系"的全新功能才需要动 `Core/Src/arm_system.c` 的
`ArmSystem_OnCommandByte()`（命令分发）并新写处理函数。加姿态/加舵机动作都不需要。

# 参考资料
Robomaster C板： https://www.robomaster.com/zh-CN/products/components/general/development-board-type-c#downloads  

M2006：https://www.robomaster.com/zh-CN/products/components/general/M2006

## 电机方向标定（重要，勿删）

**实测结论：本机上电机的“正方向”与期望方向相反，必须取反。**

- 标定位置：`Core/Src/app_main.c` 顶部的 `#define MOTOR_DIRECTION_SIGN (-1)`
- 取 `-1` 表示把方向反过来；以后若更换电机、电调或接线导致方向再次相反，
  只改这一个宏即可，不用到处翻代码。
- **规则：所有与方向有关的量都必须乘上这个符号**，否则会出现
  「有的动作方向正、有的动作方向反」这种很难查的问题：
  - 持续旋转转速：`volatile int16_t motor_spin_rpm = MOTOR_DIRECTION_SIGN * 3000;`
  - 机械臂姿态偏移：`Core/Src/arm_system.c` 里 `arm_poses[]` 的
    `arm_encoder_offset`（当前未启用；恢复双轴模式时必须一并乘上该符号）
- 现象参考：取反前给正转速，电机朝机械视角的反方向旋转。

## 当前运行模式：M3508上电自动定位

当前固件暂时切换为单M3508自动定位模式，不依赖X42S或三姿态串口命令。
只需修改 `Core/Src/app_main.c` 顶部两个变量：

```c
volatile uint16_t motor_target_encoder = 0U; // 0~8191
volatile uint16_t motor_turn_count = 1U;     // 大于等于1
```

`motor_turn_count` 表示沿编码器递增方向第几次到达目标编码器值。若启动编码器
恰好等于目标值，`1`仍表示完整转过一圈后再次到达该值。收到C620反馈后固件
先保持零电流5秒，再自动运动并保持目标位置。重新烧录、复位或重新上电后，
只要程序开始运行且C620反馈正常，就会重新执行一次。

运动阶段若位置误差大于40个编码计数、滤波速度不超过5 rpm且PI输出小于
`1000`，控制器会暂时把电流命令提升到`1000`以克服减速箱静摩擦。检测到
电机起转后立即恢复普通PI输出，整个控制过程仍受`±2000`总限幅保护。

两个变量使用 `volatile`，因此会保留在ELF中供Ozone观察。通过Ozone临时改值
时必须在目标提交前完成；最稳妥的方式仍是修改源码后重新编译和烧录。

代码无法判断机械视角下的顺时针。第一次必须架空验证“编码器递增方向”是否
等于期望的顺时针方向；若相反，需要再调整方向算法。Ozone保持Halted时不会
运动，必须运行程序或让板卡脱离调试器独立启动。

## 保留的双轴机械臂三姿态控制

双轴协调模块仍保留在工程中，但当前 `app_main.c` 不调用它。后续恢复双轴模式
时再重新接入，以下参数与协议暂不参与当前运行。

固件接收 USART1 的单字节命令：`0x01` 待机、`0x02` 竖直、`0x03`
夹取，其他字节忽略。三组参数集中在 `Core/Src/arm_system.c` 的
`arm_poses` 中，初始值仅用于小幅联调：

```c
const ArmPose arm_poses[3] = {{0, 0}, {100, 32}, {-100, -32}};
```

第一个值是 M3508 相对上电位置的编码计数，第二个值是 X42S 相对上电位置
的 STEP 脉冲数。上电位置必须人工保持在待机姿态；本固件不具备断电绝对
位置记忆或自动回零能力。

接线固定如下：

| 功能 | C板引脚/接口 | 对端 |
|---|---|---|
| 动作命令 RX/TX | PB7 / PA9，板壳丝印 UART2 | 另一块单片机 |
| C620 CAN | PD0 / PD1，CAN1 | C620 ID 1 |
| X42S STEP | PE9，TIM1_CH1 | X42S Stp |
| X42S DIR / EN | PB12 / PB13 | X42S Dir / En |
| X42S状态 TX/RX | PG14 / PG9，板壳丝印 UART1 | X42S TTL RX/TX |

所有UART均为 `115200 8N1`。X42S使用X固件、地址1、固定校验字节`0x6B`。
固件交替发送 `01 36 6B` 与 `01 3A 6B`，并在 `stepper` 中暴露实时位置、
上电物理位置基准、使能、到位、堵转、堵转保护、断电、查询和超时状态。
只有 M3508 首帧反馈、X42S 位置回复和状态回复均有效后，才会自动提交待机
姿态。C620 尚未反馈前不主动发送 CAN 帧，避免电调未上电时无人 ACK 导致
Bus-Off；链路建立后，等待、停止和故障状态会持续发送零电流。
X42S 的两类反馈首次建立前只保持等待，不因电机尚未上电而锁存故障；建立
后任一类反馈超过 300 ms 未更新则统一停止两轴。CAN 停止或故障时先中止
硬件邮箱中的旧请求，再持续尝试发送零电流，避免恢复接线后先发出旧命令。

首次调试必须断开C620动力，先用示波器确认PE9仅输出32个保守脉冲，再分别
确认方向和使能电平。随后架空机构、保留立即断电能力，才可进行双轴联调。

## 一键开发流程

双击 `STM32-Workflow.cmd`（默认 `Prepare`）即可完成环境检查、CMake配置与
编译、CLion OpenOCD配置、Ozone Attach+Halt配置和离线验收。该模式不连接
调试器、不烧录、不运行。工具路径、端口、探针和Watch表达式只在
`tools/Stm32-WorkflowConfig.psd1` 维护一份。

只有显式运行 `STM32-Workflow.cmd Ozone` 才会以Attach+Halt连接；
`OzoneDownload` 才会烧录并保持暂停；`OzoneRun` 才会烧录后运行。详细成功
标志、日志位置和停止方法见 `tools/README-Ozone.md`。

## 单电机位置接口语义

The two startup parameters in `Core/Src/app_main.c` call:

```c
Motor_SetPositionTarget(target_encoder, turn_count);
```

- `target_encoder`: final rotor encoder value, from `0` through `8191`.
- `turn_count`: number of positive-direction occurrences of that encoder value.

For example, `Motor_SetPositionTarget(0U, 1U)` reaches encoder value zero once.
If the motor already starts at zero, it makes one complete rotor revolution. The
controller ramps speed up and down, then holds the final encoder position.

</details>
