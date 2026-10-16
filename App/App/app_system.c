/**
 * @file    app_system.c
 * @brief   应用层：系统级入口（初始化 / 异常处理）。
 */

#include "app_system.h"
#include "bsp_led.h"
#include "bsp_serial.h"
#include "bsp_buzzer.h"
#include "bsp_servo.h"
#include "app_console.h"
#include "app_motor.h"
#include "app_kin.h"
#include "app_grip.h"
#include "app_prog.h"
#include "app_do.h"
#include "app_params.h"      /* g_params.servo_boot_deg */
#include "bsp_comm.h"
#include "app_comm.h"
#include "app_track.h"       /* ★ 视觉跟随 */
#include "app_comm_data.h"   /* App_Comm_BootPulse */
#include "app_params_apply.h"

#include "cmsis_os.h"

/* 启动横幅每行之间的间隔（ms）
 *
 * 为什么要留空隙：
 *   实测把整段横幅当作**一个** 250 字节的报文一次发出去时，接收侧会丢掉
 *   中间一整段（表现为"某行整行消失、某行少个开头"），而每秒一行的 tick
 *   从来没丢过。这不是发送端的问题 —— 是接收侧（USB-TTL 或终端软件）的
 *   缓冲溢出。分次发、每次之间留出时间让接收侧消化，就稳了。 */
#define APP_SYSTEM_BANNER_GAP_MS 30U

/* 上电后等待 USB-TTL / 串口终端就绪的时间（ms）。
 * 横幅只发一次，终端没准备好就永久看不到了。 */
#define APP_SYSTEM_BOOT_DELAY_MS 200U

/* ---- 内部：打印启动横幅 ---- */
static void app_system_banner(void)
{
    Bsp_Serial_Printf("========================================\r\n");
    osDelay(APP_SYSTEM_BANNER_GAP_MS);

    Bsp_Serial_Printf("  RA arm controller\r\n");
    osDelay(APP_SYSTEM_BANNER_GAP_MS);

    Bsp_Serial_Printf("  debug port : %s\r\n", Bsp_Serial_PortName());
    osDelay(APP_SYSTEM_BANNER_GAP_MS);

    if (Bsp_Serial_IsSoftware() != 0U)
    {
        /* 软件串口没有 BRR：位定时由 DWT/HCLK 决定，这里只报参数与协议口 */
        Bsp_Serial_Printf("  baud       : 9600 8N1 (bit-bang, PF0=TX/PF1=RX)\r\n");
        osDelay(APP_SYSTEM_BANNER_GAP_MS);
        Bsp_Serial_Printf("  link port  : USART1 PA9/PB7 -> OrangePi\r\n");
        osDelay(APP_SYSTEM_BANNER_GAP_MS);
        Bsp_Serial_Printf("  zone       : %s (红/蓝区两套参数)\r\n", App_Params_ZoneName());
        osDelay(APP_SYSTEM_BANNER_GAP_MS);
        Bsp_Serial_Printf("========================================\r\n\r\n");
        osDelay(APP_SYSTEM_BANNER_GAP_MS);
        return;
    }

    Bsp_Serial_Printf("  BRR        : 0x%03lX (expect 0x%03lX)\r\n",
                      (unsigned long)Bsp_Serial_Brr(),
                      (unsigned long)Bsp_Serial_BrrExpected());
    osDelay(APP_SYSTEM_BANNER_GAP_MS);

    Bsp_Serial_Printf("========================================\r\n\r\n");
    osDelay(APP_SYSTEM_BANNER_GAP_MS);

    /* BRR 不等于期望值时单独告警 —— 这时串口是乱码，越显眼越好。
     * 115200 @ 84MHz 的 BRR 应为 0x2D9，不对说明时钟树配错了。 */
    if (Bsp_Serial_Brr() != Bsp_Serial_BrrExpected())
    {
        Bsp_Serial_Printf("!! BRR mismatch: 检查时钟树 (APB2 应为 84MHz)\r\n");
    }
}

/* ==================================================================
 * 开机自检：USART1 / USART6 各发一次 ASCII "12136"
 * ------------------------------------------------------------------
 * 目的：证明**两路串口都没死** —— 不只是初始化过，而是真的能把字节发出去。
 *
 * 形式（按需求）：ASCII `12136`，**5 字节，不带结尾换行或结束符**。
 *
 * 两路完全独立：bsp_serial.c 里 `s_port1` / `s_port6` 各自持有
 * `Struct_SerialPort` 和自己的 huart，TX 走 HAL 轮询、**没有共用的发送
 * 缓冲**，因此一路失败不影响另一路：
 *   USART1  PA9/PB7   115200 8N1  <-> 电脑（调试口；⚠️ 外壳丝印是 "UART2"）
 *   USART6  PG14/PG9  115200 8N1  <-> 香橙派（⚠️ 外壳丝印是 "UART1"）
 *
 * ⚠️ 调用时机在 `osKernelStart()` **之前**（main.c:102 vs :110），
 *    所以只能用**不加锁**的 `Bsp_Serial_Write` / `Bsp_Serial6_Write`；
 *    `Bsp_Serial_Printf` 内部走互斥锁，这个阶段不能用。
 *
 * 边界行为（需求里"待补充"的部分，这里取最保守做法）：
 *   · 串口未初始化 / 被占用 / 发送失败 -> **直接返回**：发送是有界超时的
 *     阻塞 HAL，失败**不重试、不等待、不死循环**，不会卡住启动；
 *   · 不干扰 USART6 的协议语义：只发这 5 个字节，不掺任何文本；
 *   · **只发一次**：本函数仅由 `App_System_Init()` 末尾调用，不进主循环。
 * ================================================================== */
static void boot_selftest_uart12136(void)
{
    static const uint8_t s_token[5] = { '1', '2', '1', '3', '6' };

    /* USART1：先给一行提示（**不含 token 的数字**，方便比对），再发裸 token。
     * ⚠️ 角色对调后这条走的是**调试台**（物理 USART6/PG14）。 */
    Bsp_Serial_WriteString("\r\n[boot] uart selftest, token follows: ");
    Bsp_Serial_Write(s_token, (uint16_t)sizeof(s_token));

    /* 对端/协议口：只发这 5 个字节，不给协议链路上掺文本。
     * ★ 用**带返回值**的版本，把结果打到调试台（不污染协议口）——
     *   这样"某路串口没输出"能立刻分清是"固件没发成功"还是"线路/对端问题"。
     * ⚠️ 2026-10-16 起调试台与协议口**角色对调**（见 bsp_serial.c 顶部），
     *    所以这里的 `Bsp_Serial6_*` 物理上是 **USART1(PA9/PB7)**；
     *    下面一律用"调试台/协议口"称呼，避免按外设名认错口。 */
    if (Bsp_Serial6_WriteChecked(s_token, (uint16_t)sizeof(s_token)) == 0U)
    {
        Bsp_Serial_WriteString("[boot] !! link-port selftest TX: HAL NOT OK (busy/timeout/error)\r\n");
    }
    else
    {
        Bsp_Serial_WriteString("[boot] link-port selftest TX: HAL ok (5 bytes shifted out)\r\n");
    }
}

void App_System_Init(void)
{
    /* ------------------------------------------------------------------
     * 初始化顺序有讲究：
     *   1) 灯先初始化 —— 后面任何一步出错，都能靠灯给出可见反馈
     *   2) 串口其次 —— 出错时能打日志
     *   3) 其余外设
     * 前提：对应的 MX_xxx_Init() 已经在 main() 里跑过了。
     * ------------------------------------------------------------------ */

    Bsp_Led_Init();      /* 三灯全灭（避免上电残留点亮） */
    Bsp_Serial_Init();   /* 输出 + printf 重定向（USART1, PA9/PB7） */
    Bsp_Buzzer_Init();   /* 蜂鸣器 PWM 通道（静音起步，旋律由任务推） */

    /* 等 USB-TTL / 终端就绪，再发只发一次的启动横幅 */
    osDelay(APP_SYSTEM_BOOT_DELAY_MS);
    app_system_banner();

    /* 启动中断接收，打开命令行 */
    Bsp_Serial_StartRx();
    App_Console_Init();

    /* 舵机：启动 TIM1 三个 PWM 通道，先置中位（避免上电猛冲）。
     * ⚠️ 必须在这里做，不能等到任务里 —— 否则从上电到第一个任务周期
     *    之间 PWM 是停的，舵机不受控。 */
    /* ★ 先把**上电目标脉宽**装进比较寄存器，再启动 PWM。
     *    否则 PWM 会先启到中位，舵机先动一下、再被上电序列拉到目标
     *    —— 看起来就是"刚上电来回摆一下"。
     *    值来自 g_params.servo_boot_deg（App/Params/app_params.c）。 */
    App_Params_InitZones();      /* ★ 先把红/蓝两套参数表准备好（蓝区=红区+覆盖） */
    App_Track_Init();            /* ★ 视觉跟随状态清零（进入跟随需 motor on + track on） */
    App_Params_ApplyServoPreload();

    /* ★ 上电诊断：预装载到底装了什么（读实际记录值） */
    for (uint8_t i = 0U; i < 3U; i++)
    {
        char a[16];
        App_Console_FmtF(a, (int)sizeof(a), Bsp_Servo_GetAngle((Enum_Bsp_Servo)i), 1U);
        Bsp_Serial_Printf("boot: CH%u 预装载 = %s度\r\n",
                          (unsigned)(i + 1U), a);
    }

    Bsp_Servo_Init();

    /* ★ 上电角一致性保护：逐个通道比较 g_params.servo_boot_deg[i]
     *   与 App_Do_BootDeg(i) —— 保留"两份拷贝不能悄悄不一致"的保证。
     *   一致时不打印；不一致才告警（用 App_Console_FmtF，禁止 %f）。 */
    for (uint8_t i = 0U; i < BSP_SERVO_COUNT; i++)
    {
        float from_params = g_params.servo_boot_deg[i];
        float from_func   = App_Do_BootDeg((Enum_Bsp_Servo)i);

        if (from_params != from_func)
        {
            char a[16], b[16];
            App_Console_FmtF(a, (int)sizeof(a), from_params, 1U);
            App_Console_FmtF(b, (int)sizeof(b), from_func, 1U);
            Bsp_Serial_Printf("⚠ 上电角不一致 CH%u: g_params=%s 表=%s\r\n",
                              (unsigned)(i + 1U), a, b);
        }
    }

    Bsp_Servo_DumpPulse("PWM 启动后");

    /* 电机：CAN + M3508 对象。默认失能，需 `motor on` 才输出电流。 */
    App_Motor_Init();

    /* 运动学：目前只加载默认参数，标定靠命令行 `kin set`。 */
    App_Kin_Init();

    /* 夹爪：**不在这里设** —— 上电的舵机位置由 app_do 的 'boot' 动作
     * 统一负责，这样才能保证"上电状态 = 复位状态"。
     * boot 动作在 StartArmHouseTask 里启动（它需要 tick 来推进）。 */
    /* App_Grip_Init();  <- 已移除，勿加回来 */

    /* 动作编排（app_do）：舵机 + 机械臂的目标表。
     * 只清状态，不驱动任何执行器。 */
    App_Do_Init();

    /* 夹取任务层：只初始化状态，不自动执行任何动作。 */
    App_Prog_Init();

    /* 香橙派通信（USART1 PA9/PB7）：先起硬件接收，再起应用层。
     * 顺序不能反 —— app 层要拉字节时，bsp 层的缓冲得先挂上。 */
    Bsp_Serial6_Init();
    Bsp_Comm_Init();
    App_Comm_Init();
    Bsp_Comm_StartRx();

    /* 参数集中应用：把 g_params 全量灌进各模块运行时状态。
     * 必须在各模块 Init 之后、返回 main 启动任务之前调用。 */
    App_Params_Apply();

    /* ★ 开机自检：两路串口各发一次 "12136"（只发一次）。
     *   放在这里 = 两个串口都初始化完之后、osKernelStart() 之前。 */
    boot_selftest_uart12136();
}

void App_System_OnStackOverflow(const char *task_name)
{
    (void)task_name;   /* 需要时报出来；当前先亮灯停住 */

    /* 只点灯，不打印 —— 栈已经溢出，再调 printf 可能二次踩内存 */
    Bsp_Led_Set(BSP_LED_RED);

    for (;;)
    {
    }
}

void App_System_Panic(void)
{
    Bsp_Led_Set(BSP_LED_RED);

    for (;;)
    {
    }
}
