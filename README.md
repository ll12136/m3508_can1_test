# STM32-CAN-M3508-M2006-GM6020

使用robomaster官方C板基于CAN总线驱动M2006电机（M3508、M2006、GM6020均可使用），程序使用CubeMX基于1.25.0版固件库生成，大部分核心程序参考自官方例程。  

主要工作为将官方使用的1.18.0版CubeMX固件使用1.25.0版固件改写，改写了已经弃用的一些函数和宏，仍使用中断接收。

## ★ 调参入口（先看这里）

整个工程要调的东西全部集中在**同名的一对文件**里，其它 `.c` 不用翻：

| 文件 | 放什么 |
|---|---|
| `Core/Inc/app_config.h` | 所有**常量**：运行模式、电机方向与减速比、位置环/速度环增益、限流、到位容差、舵机频率/脉宽/平滑速度 |
| `Core/Src/app_config.c` | 所有**表和变量（初值）**：上电舵机初始位置 `servo_boot_deg_*`、**命令总表 `arm_poses[]`**（0x01~0x05 每条的大臂/小臂角度、先动/后动、三个舵机角度）、舵机接线与行程 `servo_config[]`、`arm_first_axis_mode` |

**命令总表**一条命令一行，五条命令一眼看完：

```c
/*  大臂°           小臂°           先动轴               后动轴                 舵机 1/2/3°        命令 */
{      0,            0,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {30, 10, 30} },  /* 0x01 待机 */
{     80,           90,      MOTOR_INDEX_FOREARM, MOTOR_INDEX_ARM,     {60, 90, 90} },  /* 0x02 竖直 */
{    120,          120,      MOTOR_INDEX_ARM,     MOTOR_INDEX_FOREARM, {90, 90, 90} },  /* 0x03 夹取 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {90, 90, 90} },  /* 0x04 只动舵机 */
{ ARM_ANGLE_KEEP, ARM_ANGLE_KEEP, ARM_AXIS_NONE,  ARM_AXIS_NONE,       {90, 90, 90} },  /* 0x05 只动舵机 */
```

（`ARM_ANGLE_KEEP` = 这条不动这个轴；`ARM_AXIS_NONE` = 没有这个轴。）

每条命令**执行完**（轴到位 + 舵机转到位）会往命令串口回一个「任务完成」字节，
默认 `0x66`，改 `app_config.h` 第 1 节的 `APP_DONE_REPORT_BYTE` 即可。

- `.h` 里的常量改完**要重新编译烧录**。
- `.c` 里的表和变量都在 RAM 里、都是 `volatile`，可以在 **Ozone 里在线改**（改完发一次对应命令生效；上电初始角度按一下板子复位生效）。
- 下面「电机方向标定」一节里写的路径已经过时：`MOTOR_DIRECTION_SIGN` 现在在 `Core/Inc/app_config.h` 的第 2 节。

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
