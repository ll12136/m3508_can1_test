/**
 * @file    app_console.c
 * @brief   应用层：最小串口命令行。
 *
 * 命令集（刻意保持最小）：
 *   help / ?      显示命令列表
 *   log on|off    开/关每秒的周期日志（默认关，免得冲散命令输出）
 *   status        打印一行状态
 *   version       版本信息
 *   motor         电机 / CAN 诊断
 *   motor on|off  使能 / 失能电机输出（默认关）
 *
 * 行编辑：支持退格(0x08/0x7F)。
 * 行结束：CR / LF / CRLF 都认；**另外还有空闲超时兜底** ——
 *         停手 400ms 就当作一条命令执行，这样不管终端发不发换行都能用。
 *
 * ⚠️ 提示符与回显**永远开**，不受 log 开关控制 —— 它们是交互的基础。
 *    如果只把"日志"关掉却把回显也关了，就不知道自己在打什么了。
 *
 * ⚠️ 本模块只在**任务上下文**运行。所有发送走 Bsp_Serial_Printf()，
 *    它内部有互斥锁，不会和别的任务输出交错。
 */

#include "app_console.h"
#include "bsp_serial.h"
#include "app_motor.h"
#include "dvc_m3508.h"   /* DVC_M3508_OUTPUT_MAX */
#include "bsp_servo.h"
#include "app_wrist.h"
#include "app_kin.h"
#include "app_grip.h"
#include "app_prog.h"
#include "app_prog_data.h"
#include "bsp_comm.h"
#include "app_comm.h"
#include "app_params.h"          /* ★ 红/蓝区参数 */
#include "app_params_apply.h"    /* App_Params_Apply()：换区后重灌 */
#include "app_track.h"           /* ★ 视觉跟随 */
#include <stdio.h>               /* sscanf */
#include "app_comm_data.h"
#include "app_do.h"

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>   /* atoi */

/* 单行最大长度（不含结束符）。人工输入足够。 */
#define CONSOLE_LINE_MAX 48U

/* App_Console_Poll() 的调用周期（ms）。必须与 freertos.c 里传给
 * armCommTask 的 TASK_PERIOD_MS 一致，否则空闲超时会算错。 */
#define CONSOLE_POLL_PERIOD_MS 5U

/* 行缓冲 */
static char     s_line[CONSOLE_LINE_MAX];
static uint16_t s_len = 0U;

/* 收到过超长行 -> 丢弃整行，避免把截断的命令当有效命令执行 */
static uint8_t  s_overflow = 0U;

/* 周期日志开关 */
static volatile uint8_t s_log_on = 0U;

/* 空闲超时兜底用的状态 */
static uint32_t s_idle_ms = 0U;              /* 距上次收到新字节的毫秒数 */
static uint32_t s_last_rx_total = 0U;        /* 上次看到的总接收字节数 */

/* ---- 内部：提示符 ----
 * ⚠️ 提示符和回显**永远开**，不受日志开关控制。
 *    它们是命令行交互的基础 —— 关掉的话就不知道自己在打什么了。
 *    日志开关只管"周期性的后台输出"（比如每秒的 tick）。 */
static void console_prompt(void)
{
    Bsp_Serial_Printf("ra> ");
}

/* ---- 内部：回显一个字符 ---- */
static void console_echo(uint8_t c)
{
    /* 回显能立刻区分三种情况：
     *   完全看不到回显 -> 字节没进 MCU（接线/适配器/COM 口不对）
     *   回显但乱码     -> 波特率不匹配
     *   回显正常但没执行 -> 命令解析问题（软件） */
    char s[2];
    s[0] = (char)c;
    s[1] = '\0';
    Bsp_Serial_WriteString(s);
}

/* ---- 内部：打印帮助 ---- */
static void console_help(void)
{
    Bsp_Serial_Printf("\r\n");
    Bsp_Serial_Printf("  help / ?                        显示本列表\r\n");
    Bsp_Serial_Printf("  log on|off                      开/关每秒周期日志 (默认关)\r\n");
    Bsp_Serial_Printf("  status                          打印一行状态\r\n");
    Bsp_Serial_Printf("  version                         版本信息\r\n");
    Bsp_Serial_Printf("  zone [0|1]                      红/蓝区参数：查询 / 切换\r\n");
    Bsp_Serial_Printf("  track                           视觉跟随状态\r\n");
    Bsp_Serial_Printf("  track on|off                    进入 / 退出跟随（需先 motor on）\r\n");
    Bsp_Serial_Printf("  track d <dx> <dy>               手动发增量(mm)，空中验证跟随之用\r\n");
    Bsp_Serial_Printf("  track goto <x> <y>              手动设绝对目标(mm)\r\n");
    Bsp_Serial_Printf("\r\n");
    Bsp_Serial_Printf("  motor                           电机 / CAN 诊断\r\n");
    Bsp_Serial_Printf("  motor on|off                    使能 / 失能输出 (默认关)\r\n");
    Bsp_Serial_Printf("  motor test <关节> <电流> [毫秒]  开环点动, 限时自动停\r\n");
    Bsp_Serial_Printf("  motor stop                      立刻停点动, 电流清零\r\n");
    Bsp_Serial_Printf("  zero                            把当前位置设为机械零点\r\n");
    Bsp_Serial_Printf("  ratio                           减速比标定（转子圈数 / 度）\r\n");
    Bsp_Serial_Printf("  limit <关节> <下界> <上界>       设软限位 rad（越界切断输出）\r\n");
    Bsp_Serial_Printf("  pos <关节> <目标rad> | pos off   位置闭环走到目标\r\n");
    Bsp_Serial_Printf("  ff <关节> <up> <down>            摩擦补偿（分方向，现场调）\r\n");
    Bsp_Serial_Printf("  db <关节> <rad>                 死区（粘滞系统要够大）\r\n");
    Bsp_Serial_Printf("  bias <关节> <rad>               死区误差补偿偏置\r\n");
    Bsp_Serial_Printf("  hold <关节> <电流>              冻结保持电流（顶住重力）\r\n");
    Bsp_Serial_Printf("  bucket <关节> <格号>            重置单格（清爬飞的坏值）\r\n");
    Bsp_Serial_Printf("  stall <关节> <ms>               停爬时间（防爬飞）\r\n");
    Bsp_Serial_Printf("  slack <关节> <omega> <decay>    降值判据（治「只增不减」）\r\n");
    Bsp_Serial_Printf("  export [关节]                  打出可粘贴进代码的表\r\n");
    Bsp_Serial_Printf("  brake <关节> <zone> <omega>      制动区（治回程过冲）\r\n");
    Bsp_Serial_Printf("  brakep <关节> <current> <gain>   制动强度（底噪+比例）\r\n");
    Bsp_Serial_Printf("  adapt <关节> on|off              自适应补偿（默认开）\r\n");
    Bsp_Serial_Printf("  adaptp <关节> <start> <max> <step>  自适应参数\r\n");
    Bsp_Serial_Printf("  comm [echo|test|send|seq]       香橙派通信（USART1 PA9/PB7）\r\n");
    Bsp_Serial_Printf("  prog [dry|run <n>|runall|stop|pnt <n>]  夹取任务层\r\n");
    Bsp_Serial_Printf("  table                            看两个关节的补偿表\r\n");
    Bsp_Serial_Printf("  table <关节> [clear|reset]       清空 / 恢复出厂表\r\n");
    Bsp_Serial_Printf("  table reset                      两个关节都恢复出厂表\r\n");
    Bsp_Serial_Printf("  dir <关节> <+|->                 设置安装方向（现场翻转向）\r\n");
    Bsp_Serial_Printf("\r\n");
    Bsp_Serial_Printf("    <关节> = 0|1 或 shoulder|elbow\r\n");
    Bsp_Serial_Printf("    <电流> = -16384..16384, 先用 100~300 试\r\n");
    Bsp_Serial_Printf("\r\n");
}

/* ---- 内部：打印一行状态 ---- */
static void console_status(void)
{
    uint32_t up_s = (uint32_t)(xTaskGetTickCount() / configTICK_RATE_HZ);

    /* 堆剩余：FreeRTOS 的 heap_4 提供，能反映还有多少动态内存可用 */
    size_t heap_free = xPortGetFreeHeapSize();

    Bsp_Serial_Printf("uptime=%lus  log=%s  rx=%lu  drop=%lu  heap=%luB\r\n",
                      (unsigned long)up_s,
                      s_log_on ? "on" : "off",
                      (unsigned long)Bsp_Serial_RxTotal(),
                      (unsigned long)Bsp_Serial_RxDropped(),
                      (unsigned long)heap_free);
}

/* ---- 内部：把关节参数解析成关节号 ----
 * 接受 0/1/s/e/shoulder/elbow。返回 0 = 成功。 */
static uint8_t console_parse_joint(const char *tok, Enum_App_Joint *out)
{
    if ((tok == NULL) || (out == NULL))
    {
        return 1U;
    }

    if ((strcmp(tok, "0") == 0) || (strcmp(tok, "s") == 0) ||
        (strcmp(tok, "shoulder") == 0))
    {
        *out = APP_JOINT_SHOULDER;
        return 0U;
    }

    if ((strcmp(tok, "1") == 0) || (strcmp(tok, "e") == 0) ||
        (strcmp(tok, "elbow") == 0))
    {
        *out = APP_JOINT_ELBOW;
        return 0U;
    }

    return 1U;
}

/* ---- 内部：解析一个 2 位十六进制字节 ----
 * 接受 "AA" / "aa" / "0xAA"。返回 -1 = 失败。 */
static int32_t console_parse_hex_byte(const char *tok)
{
    if (tok == NULL)
    {
        return -1;
    }

    const char *p = tok;
    if ((p[0] == '0') && ((p[1] == 'x') || (p[1] == 'X')))
    {
        p += 2;
    }

    uint32_t v = 0U;
    uint8_t  n = 0U;
    while ((*p != '\0') && (n < 2U))
    {
        char ch = *p;
        uint8_t d;
        if ((ch >= '0') && (ch <= '9'))      { d = (uint8_t)(ch - '0'); }
        else if ((ch >= 'a') && (ch <= 'f')) { d = (uint8_t)(ch - 'a' + 10); }
        else if ((ch >= 'A') && (ch <= 'F')) { d = (uint8_t)(ch - 'A' + 10); }
        else { return -1; }

        v = (v << 4) | d;
        p++;
        n++;
    }

    if ((n == 0U) || (*p != '\0'))
    {
        return -1;   /* 空串或多于 2 位 */
    }
    return (int32_t)v;
}

/* ---- 内部：把点位参数解析成下标 ----
 * 接受 0~5 或 A~F（大小写都行）。返回 -1 = 失败。 */
static int32_t console_parse_point(const char *tok)
{
    if (tok == NULL)
    {
        return -1;
    }

    /* 字母形式：A~F */
    char ch = tok[0];
    if (((ch >= 'A') && (ch <= 'F')) || ((ch >= 'a') && (ch <= 'f')))
    {
        if (tok[1] != '\0')
        {
            return -1;   /* 只接受单字母 */
        }
        int32_t n = ((ch >= 'a') ? (ch - 'a') : (ch - 'A'));
        return (n < (int32_t)PROG_POINT_COUNT) ? n : -1;
    }

    /* 数字形式 */
    int32_t n = atoi(tok);
    if ((n < 0) || (n >= (int32_t)PROG_POINT_COUNT))
    {
        return -1;
    }
    return n;
}

/* ---- 内部：把通道参数解析成舵机通道号 ----
 * 接受 1/2/3 或 ch1/ch2/ch3。返回 -1 = 失败。 */
static int32_t console_parse_servo(const char *tok)
{
    if (tok == NULL)
    {
        return -1;
    }

    /* 允许 "ch1" / "CH1" 形式：跳过前两个字母 */
    const char *p = tok;
    if (((p[0] == 'c') || (p[0] == 'C')) &&
        ((p[1] == 'h') || (p[1] == 'H')))
    {
        p += 2;
    }

    int32_t n = atoi(p);
    if ((n < 1) || (n > (int32_t)BSP_SERVO_COUNT))
    {
        return -1;
    }
    return n - 1;   /* 转成 0 起 */
}

/* ---- 内部：motor test <关节> <电流> [毫秒] ---- */
static void console_motor_test(char *args)
{
    char *joint_tok = strtok(args, " ");
    char *cur_tok   = strtok(NULL, " ");
    char *ms_tok    = strtok(NULL, " ");

    if ((joint_tok == NULL) || (cur_tok == NULL))
    {
        Bsp_Serial_Printf("用法: motor test <关节> <电流> [毫秒]\r\n");
        Bsp_Serial_Printf("      <关节> = 0/1 或 shoulder/elbow\r\n");
        Bsp_Serial_Printf("      <电流> = -16384..16384 (建议先用 100~300 试)\r\n");
        Bsp_Serial_Printf("      例: motor test 0 200   -> 肩关节 3%% 电流, 3 秒后自动停\r\n");
        return;
    }

    Enum_App_Joint joint;
    if (console_parse_joint(joint_tok, &joint) != 0U)
    {
        Bsp_Serial_Printf("关节只能是 0/1 或 shoulder/elbow, 收到: %s\r\n", joint_tok);
        return;
    }

    int32_t cur = atoi(cur_tok);
    if ((cur > DVC_M3508_OUTPUT_MAX) || (cur < -DVC_M3508_OUTPUT_MAX))
    {
        Bsp_Serial_Printf("电流超范围(+-%d), 收到 %ld\r\n",
                          (int)DVC_M3508_OUTPUT_MAX, (long)cur);
        return;
    }

    uint32_t ms = (ms_tok != NULL) ? (uint32_t)atoi(ms_tok) : 0U;

    /* 点动必须使能, 否则控制环走失能分支、电流会被清零 */
    if (!App_Motor_IsEnabled())
    {
        Bsp_Serial_Printf(">> 自动使能电机 (点动必须使能)\r\n");
        App_Motor_Enable(1U);
    }

    App_Motor_JogStart(joint, (float)cur, ms);

    Bsp_Serial_Printf(">> jog %s current=%ld (%ld%% 满量程) %lums\r\n",
                      (joint == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                      (long)cur,
                      (long)(cur * 100 / DVC_M3508_OUTPUT_MAX),
                      (unsigned long)App_Motor_JogLeftMs());
    Bsp_Serial_Printf("   到点自动停; 要立刻停就敲 motor stop\r\n");
}

/* ---- 内部：执行一行命令 ---- */
static void console_exec(char *line)
{
    if (line[0] == '\0')
    {
        return;   /* 空行，忽略 */
    }

    if ((strcmp(line, "help") == 0) || (strcmp(line, "?") == 0))
    {
        console_help();
    }
    else if (strcmp(line, "log on") == 0)
    {
        s_log_on = 1U;
        Bsp_Serial_Printf("log on\r\n");
    }
    else if (strcmp(line, "log off") == 0)
    {
        /* 先把确认打出去，再关 —— 否则这句话自己也被吞掉 */
        Bsp_Serial_Printf("log off\r\n");
        s_log_on = 0U;
    }
    else if (strcmp(line, "status") == 0)
    {
        console_status();
    }
    else if (strcmp(line, "version") == 0)
    {
        Bsp_Serial_Printf("RA arm controller  built %s %s\r\n", __DATE__, __TIME__);
    }
    else if ((strncmp(line, "zone", 4) == 0) && ((line[4] == '\0') || (line[4] == ' ')))
    {
        /* zone            → 查询当前红/蓝区
         * zone 0 | zone 1 → 切红区 / 蓝区（并重灌参数，运行时字段立刻生效） */
        if ((line[5] == '0') || (line[5] == '1'))
        {
            uint8_t z = (uint8_t)(line[5] - '0');
            if (App_Params_SetZone(z) != 0U)
            {
                App_Params_Apply();
            }
            Bsp_Serial_Printf("zone -> %s\r\n", App_Params_ZoneName());
        }
        else
        {
            Bsp_Serial_Printf("zone = %s (%u)   用法: zone 0(红) | zone 1(蓝)\r\n",
                              App_Params_ZoneName(),
                              (unsigned)App_Params_GetZone());
        }
    }
    else if (strncmp(line, "track", 5) == 0)
    {
        /* track                     查询状态
         * track on | off            进入 / 退出跟随（需先 motor on）
         * track d <dx> <dy>         手动增量（mm），空中验证跟随之用
         * track goto <x> <y>        手动设绝对目标（mm） */
        int i1 = 0;
        int i2 = 0;

        if (strcmp(line, "track") == 0)
        {
            App_Track_Status();
        }
        else if (strcmp(line, "track on") == 0)
        {
            Bsp_Serial_Printf((App_Track_Start() != 0U) ? "track on\r\n"
                                                        : "!! track on 失败：先 motor on\r\n");
        }
        else if (strcmp(line, "track off") == 0)
        {
            App_Track_Stop();
            Bsp_Serial_Printf("track off\r\n");
        }
        else if (sscanf(line, "track d %d %d", &i1, &i2) == 2)
        {
            App_Track_SetDeltaMm((int16_t)i1, (int16_t)i2);
            Bsp_Serial_Printf("track d %d %d\r\n", i1, i2);
        }
        else if (sscanf(line, "track goto %d %d", &i1, &i2) == 2)
        {
            App_Track_SetTargetMm((float)i1, (float)i2);
            Bsp_Serial_Printf("track goto %d %d\r\n", i1, i2);
        }
        else if (sscanf(line, "track dbg %d", &i1) == 1)
        {
            /* ★ 跟随链路观测开关（2026-10-16 新增）：
             *   0=关(默认) / 1=每 500ms 一行汇总 / 2=另加逐帧超窗丢弃行
             *   真正打印由 5ms 协议任务节流调用 App_Track_DumpStats() 完成
             *   —— 1kHz 的 Tick 里绝不打印（9600 波特 ≈1.04ms/字节）。 */
            App_Track_SetDebug((uint8_t)i1);
            Bsp_Serial_Printf(">> track dbg = %u\r\n", (unsigned)App_Track_GetDebug());
        }
        else if (strcmp(line, "track stats clr") == 0)
        {
            App_Track_ResetStats();
            Bsp_Serial_Printf(">> track 计数器已清零\r\n");
        }
        else
        {
            Bsp_Serial_Printf("用法: track | track on|off | track d <dx> <dy> | track goto <x> <y>\r\n");
            Bsp_Serial_Printf("      track dbg <0|1|2>   (跟随链路观测开关) | track stats clr\r\n");
        }
    }
    else if (strcmp(line, "motor") == 0)
    {
        App_Motor_PrintStatus();
    }
    else if (strcmp(line, "motor on") == 0)
    {
        /* 使能前先把状态打出来，让操作者看清"现在关节在哪、在线没在"
         * —— 一按 on 电机就会开始按目标输出电流。 */
        App_Motor_PrintStatus();
        App_Motor_Enable(1U);
        Bsp_Serial_Printf(">> motor ENABLED\r\n");
    }
    else if (strcmp(line, "motor off") == 0)
    {
        App_Motor_Enable(0U);
        Bsp_Serial_Printf(">> motor DISABLED (current forced to 0)\r\n");
    }
    else if (strncmp(line, "do", 2) == 0)
    {
        /* do                 列出全部动作（名字/走位/步数/补偿）
         * do <名字>          跑一个动作
         *   例: do cmd00     标零
         *       do cmd01     复位（走位到折叠位 + 舵机归位）
         *       do cmd02     开始作业（走位到立起位 + 夹爪 + 开补偿）
         *       do cmd0300   03 00 到位任务
         *       do cmd0301   03 01 舵机任务
         *       do boot      上电初始位置
         *
         * 执行顺序固定为：走位 -> 等停稳 -> 舵机步骤 -> 补偿收尾
         *
         * ⚠ strtok 会把分隔符原地改成 '\0' 且用全局状态，
         *   这里只取一个参数，够用。 */
        char *a1 = strtok(line + 2, " ");

        if (a1 == NULL)
        {
            App_Do_List();
        }
        else
        {
            (void)App_Do_RunByName(a1);
        }
    }
    else if (strncmp(line, "comm", 4) == 0)
    {
        /* comm                             看状态（端口/统计/指令表）
         * comm echo on|off                 收到帧时是否在调试台打印
         * comm test <6个hex字节>           注入一帧自测（不接香橙派）
         * comm send <CMD> [A1 A2 A3]       主动发一帧给香橙派
         *   例: comm test AA 01 00 00 00 55
         *       comm send 01 00 00 00 */
        char *a1 = strtok(line + 4, " ");
        char *a2 = strtok(NULL, " ");

        /* ★ 关键：在**原始 line 缓冲区**里找到参数的真实起点。
         *
         * 为什么要这么做：strtok 会把分隔符**原地改成 '\0'**，
         * 它返回的指针不能用来反推"下一个 token 在哪"——
         * 尤其当 a2 是最后一个 token 时，它后面全是 '\0'。
         *
         * strstr 只读不写，而 "test"/"send" 本身没被改过（改的是它后面的
         * 空格），所以 strstr 能稳定找到它，再 +5 就是参数起点。
         * 区域内的 '\0' 在扫描时当空格跳过即可。 */
        const char *arg_base = NULL;
        {
            const char *k = (a1 != NULL) ? strstr(line, a1) : NULL;
            if (k != NULL)
            {
                arg_base = k + strlen(a1);   /* 指向 token 后面的空格/'\0' */
            }
        }

        if (a1 == NULL)
        {
            App_Comm_Dump();
        }
        else if ((strcmp(a1, "echo") == 0) && (a2 != NULL))
        {
            uint8_t on = (strcmp(a2, "on") == 0) ? 1U : 0U;
            App_Comm_SetEcho(on);
            Bsp_Serial_Printf(">> 调试台回显 %s\r\n", on ? "on" : "off");
        }
        else if (strcmp(a1, "test") == 0)
        {
            /* 收 6 个 hex 字节。
             *
             * ⚠️ 这里**不用 strtok 的续取**！
             *    strtok 是全局状态的，而且它会把分隔符原地改成 '\0'，
             *    外层取完 a1/a2 之后，字符串已经被切碎了。
             *    最省心的做法是**自己在这个子串里扫 token**：
             *    从 a2 之后开始，跳过空格，逐个取十六进制字节。
             *
             *    踩过的坑：
             *      strtok(NULL) 续取          -> 少 1 个字节（"收到 5 个"）
             *      重新 strtok(line+4) 复位     -> 仍然不对（历史缓冲区已被改）
             *    自己扫就没有这些问题。 */
            uint8_t frame[6];
            uint8_t n = 0U;

            /* 起点 = arg_base（见上面：strstr 找到的原始位置）。
             * 扫描时把 '\0' 也当分隔符跳过 —— strtok 把空格
             * 改成了 '\0'，不跳它就会提前停下。 */
            const char *p = (arg_base != NULL) ? arg_base : (line + strlen(line));

            while (n < 6U)
            {
                /* 跳过空格和 strtok 留下的 '\0' */
                while ((*p == ' ') || (*p == '\t') || (*p == '\0')) { p++; }
                if (*p == '\0') { break; }   /* 真到字符串尾了 */

                /* 收集连续的非空格字符（最多 7 个，够 "0xAA")） */
                char tok[8];
                uint8_t k = 0U;
                while ((*p != '\0') && (*p != ' ') && (*p != '\t') &&
                       (k < (uint8_t)(sizeof(tok) - 1U)))
                {
                    tok[k] = *p;
                    k++;
                    p++;
                }
                tok[k] = '\0';

                int32_t v = console_parse_hex_byte(tok);
                if (v < 0)
                {
                    Bsp_Serial_Printf(">> 不是合法十六进制字节: \"%s\"\r\n", tok);
                    n = 0U;
                    break;
                }
                frame[n] = (uint8_t)v;
                n++;
            }

            if (n != 6U)
            {
                Bsp_Serial_Printf(">> 需要 6 个字节，收到 %u 个\r\n", (unsigned)n);
                Bsp_Serial_Printf("   例: comm test AA 01 00 00 00 55\r\n");
            }
            else
            {
                /* 整帧交给协议层：它自己逐字节喂解析器并处理结果 */
                (void)App_Comm_TestFrame(frame);
            }
        }
        else if (strcmp(a1, "send") == 0)
        {
            int32_t cmd = console_parse_hex_byte(a2);
            if (cmd < 0)
            {
                Bsp_Serial_Printf("用法: comm send <CMD> [A1 A2 A3]   例: comm send 01 00 00 00\r\n");
            }
            else
            {
                /* ⚠️ 同样不用 strtok 续取：自己从 a2 前一个空格开始扫。 */
                uint8_t arg[3] = { 0U, 0U, 0U };
                /* CMD 已经用 a2 取过了，这里只扫它**后面**的参数。
                 * 所以跳过 CMD 本身：从 arg_base 开始先吃一个 token。 */
                const char *p = (arg_base != NULL) ? arg_base : (line + strlen(line));
                uint8_t k = 0U;
                {
                    while ((*p == ' ') || (*p == '\t') || (*p == '\0')) { p++; }
                    while ((*p != '\0') && (*p != ' ') && (*p != '\t')) { p++; }  /* 吃掉 CMD */
                }

                while (k < 3U)
                {
                    while ((*p == ' ') || (*p == '\t') || (*p == '\0')) { p++; }
                    if (*p == '\0') { break; }

                    char tok[8];
                    uint8_t m = 0U;
                    while ((*p != '\0') && (*p != ' ') && (*p != '\t') &&
                           (m < (uint8_t)(sizeof(tok) - 1U)))
                    {
                        tok[m] = *p;
                        m++;
                        p++;
                    }
                    tok[m] = '\0';

                    int32_t v = console_parse_hex_byte(tok);
                    if (v < 0) { break; }
                    arg[k] = (uint8_t)v;
                    k++;
                }
                App_Comm_SendFrame((uint8_t)cmd, arg);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: comm                        看状态\r\n");
            Bsp_Serial_Printf("      comm echo on|off            调试台回显\r\n");
            Bsp_Serial_Printf("      comm test <6个hex>          注入一帧自测\r\n");
            Bsp_Serial_Printf("      comm seq [set <n> <值>]   舵机序列表\r\n");
            Bsp_Serial_Printf("      comm act                   看作业动作表（0x00/0x01/0x02）\r\n");
            Bsp_Serial_Printf("      comm send <CMD> [A1 A2 A3]  主动发一帧\r\n");
        }
    }
    else if (strncmp(line, "prog", 4) == 0)
    {
        /* prog                        看任务层状态（点位/路径/进度）
         * prog dry                    空跑校验（不动机器）
         * prog run <n>                跑第 n 个点位（0~5 或 A~F）
         * prog runall                 依次跑完所有点
         * prog stop                   中止
         * prog pnt <n>                看第 n 个点的详细路径 */
        char *a1 = strtok(line + 4, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        (void)a3;

        /* 解析点位：支持 0~5 和 A~F */
        if (a1 == NULL)
        {
            App_Prog_Dump();
        }
        else if (strcmp(a1, "dry") == 0)
        {
            (void)App_Prog_DryRun();
        }
        else if (strcmp(a1, "runall") == 0)
        {
            (void)App_Prog_RunAll();
        }
        else if (strcmp(a1, "stop") == 0)
        {
            App_Prog_Stop();
        }
        else if ((strcmp(a1, "run") == 0) && (a2 != NULL))
        {
            int32_t n = console_parse_point(a2);
            if (n < 0)
            {
                Bsp_Serial_Printf("点位: 0~%u 或 A~F\r\n",
                                  (unsigned)(PROG_POINT_COUNT - 1U));
            }
            else
            {
                (void)App_Prog_Run((uint8_t)n);
            }
        }
        else if ((strcmp(a1, "pnt") == 0) && (a2 != NULL))
        {
            int32_t n = console_parse_point(a2);
            if (n < 0)
            {
                Bsp_Serial_Printf("点位: 0~%u 或 A~F\r\n",
                                  (unsigned)(PROG_POINT_COUNT - 1U));
            }
            else
            {
                App_Prog_DumpPoint((uint8_t)n);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: prog                        看状态\r\n");
            Bsp_Serial_Printf("      prog dry                    空跑校验（不动机器）\r\n");
            Bsp_Serial_Printf("      prog run <0~%u | A~F>      跑单个点位\r\n",
                              (unsigned)(PROG_POINT_COUNT - 1U));
            Bsp_Serial_Printf("      prog runall                 依次跑完所有点\r\n");
            Bsp_Serial_Printf("      prog stop                   中止\r\n");
            Bsp_Serial_Printf("      prog pnt <n>                看某点的详细路径\r\n");
        }
    }
    else if (strncmp(line, "grip", 4) == 0)
    {
        /* grip on=夹取  grip off=松手  grip cfg <0前|1后> <松手度> <夹取度> */
        char *a1 = strtok(line + 4, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        char *a4 = strtok(NULL, " ");

        if (a1 == NULL)
        {
            App_Grip_Dump();
        }
        else if (strcmp(a1, "on") == 0)
        {
            App_Grip_Do(APP_GRIP_CLOSE);
            Bsp_Serial_Printf(">> 夹取\r\n");
            App_Grip_Dump();
        }
        else if (strcmp(a1, "off") == 0)
        {
            App_Grip_Do(APP_GRIP_OPEN);
            Bsp_Serial_Printf(">> 松手\r\n");
            App_Grip_Dump();
        }
        else if ((strcmp(a1, "strike") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            /* grip strike <0前|1后> <度>   标定拍打位 */
            int32_t ch = atoi(a2);
            if ((ch < 0) || (ch > 1))
            {
                Bsp_Serial_Printf("通道: 0=前爪 1=后爪\r\n");
            }
            else if (App_Grip_SetStrike((uint8_t)ch, strtof(a3, NULL)) != 0U)
            {
                Bsp_Serial_Printf(">> 角度非法（0~270）\r\n");
            }
            else
            {
                Bsp_Serial_Printf(">> %s 拍打位 = %s 度\r\n",
                                  (ch == 0) ? "前爪" : "后爪", a3);
                App_Grip_Dump();
            }
        }
        else if ((strcmp(a1, "loose") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            /* grip loose <0前|1后> <度>   标定松开位 */
            int32_t ch = atoi(a2);
            if ((ch < 0) || (ch > 1))
            {
                Bsp_Serial_Printf("通道: 0=前爪 1=后爪\r\n");
            }
            else if (App_Grip_SetLoose((uint8_t)ch, strtof(a3, NULL)) != 0U)
            {
                Bsp_Serial_Printf(">> 角度非法（0~270）\r\n");
            }
            else
            {
                Bsp_Serial_Printf(">> %s 松开位 = %s 度\r\n",
                                  (ch == 0) ? "前爪" : "后爪", a3);
                App_Grip_Dump();
            }
        }
        else if (strcmp(a1, "openl") == 0)
        {
            App_Grip_DoLoose();
            Bsp_Serial_Printf(">> 松开（两个爪一起）\r\n");
            App_Grip_Dump();
        }
        else if (strcmp(a1, "tap") == 0)
        {
            App_Grip_Tap();
            Bsp_Serial_Printf(">> 拍打（张开 -> 拍下去 -> 回位）\r\n");
        }
        else if ((strcmp(a1, "cfg") == 0) && (a2 != NULL) &&
                 (a3 != NULL) && (a4 != NULL))
        {
            int32_t ch = atoi(a2);
            if ((ch < 0) || (ch > 1))
            {
                Bsp_Serial_Printf("通道: 0=前爪 1=后爪\r\n");
            }
            else if (App_Grip_SetPos((uint8_t)ch, (uint16_t)atoi(a3),
                                     (uint16_t)atoi(a4)) != 0U)
            {
                Bsp_Serial_Printf(">> 参数非法（脉宽须在 500~2500us 内）\r\n");
            }
            else
            {
                Bsp_Serial_Printf(">> %s 松手=%s 夹取=%s us\r\n",
                                  (ch == 0) ? "前爪" : "后爪", a3, a4);
                App_Grip_Dump();
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: grip                       看状态\r\n");
            Bsp_Serial_Printf("      grip on                    夹取\r\n");
            Bsp_Serial_Printf("      grip off                   松手\r\n");
            Bsp_Serial_Printf("      grip cfg <0前|1后> <松手度> <夹取度>   标定\r\n");
            Bsp_Serial_Printf("      grip strike <0前|1后> <度>  标定拍打位\r\n");
            Bsp_Serial_Printf("      grip tap                   试一次拍打\r\n");
            Bsp_Serial_Printf("      grip loose <0前|1后> <度>  标定松开位\r\n");
            Bsp_Serial_Printf("      grip openl                 试一次松开\r\n");
        }
    }
    else if (strncmp(line, "open", 4) == 0)
    {
        App_Grip_Do(APP_GRIP_OPEN);
        Bsp_Serial_Printf(">> 松手\r\n");
    }
    else if (strncmp(line, "motor test", 10) == 0)
    {
        /* "motor test <关节> <电流> [ms]" -> 把参数交给解析器 */
        char *args = line + 10;
        while (*args == ' ')
        {
            args++;   /* 跳过 "test" 后面的空格 */
        }
        console_motor_test(args);
    }
    else if (strcmp(line, "motor stop") == 0)
    {
        App_Motor_JogStop();
        Bsp_Serial_Printf(">> jog stopped, current = 0\r\n");
    }
    else if (strncmp(line, "dir", 3) == 0)
    {
        /* dir <关节> <+|-|1|0>  设置安装方向
         * 用途：点动时发现转向和约定相反，不用改代码重烧，现场就能翻。 */
        char *jt = strtok(line + 3, " ");
        char *st = strtok(NULL, " ");

        if ((jt == NULL) || (st == NULL))
        {
            Bsp_Serial_Printf("用法: dir <关节> <+|->   例如 dir 0 -  (关节0 反向)\r\n");
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) != 0U)
            {
                Bsp_Serial_Printf("关节只能是 0/1 或 shoulder/elbow\r\n");
            }
            else
            {
                int8_t sign = ((st[0] == '-') || (st[0] == '0')) ? -1 : +1;
                App_Motor_SetDir(j, sign);
                Bsp_Serial_Printf(">> %s dir = %+d\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                                  (int)sign);
                Bsp_Serial_Printf("   改完记得重新 zero（零点跟着一起翻）\r\n");
            }
        }
    }
    else if (strncmp(line, "kin", 3) == 0)
    {
        /* kin                         看几何参数 + 当前正解末端
         * kin fwd <t1> <t2>           正解（关节角 -> 末端坐标）
         * kin inv <x> <y>             逆解（末端坐标 -> 关节角）
         * kin check                   闭环自检（验证算法）
         * kin set <L1> <L2> <L3> <t1_off_deg> <phi_off_deg>   标定几何 */
        char *a1 = strtok(line + 3, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        char *a4 = strtok(NULL, " ");
        char *a5 = strtok(NULL, " ");
        char *a6 = strtok(NULL, " ");

        if (a1 == NULL)
        {
            App_Kin_Dump();
        }
        else if ((strcmp(a1, "fwd") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            App_Kin_Forward(strtof(a2, NULL), strtof(a3, NULL));
        }
        else if ((strcmp(a1, "inv") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            App_Kin_Inverse(strtof(a2, NULL), strtof(a3, NULL));
        }
        else if (strcmp(a1, "check") == 0)
        {
            App_Kin_Check();
        }
        else if ((strcmp(a1, "sign") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            /* kin sign <s1> <s2>   设转向符号（只取 ±1） */
            App_Kin_SetSigns(strtof(a2, NULL), strtof(a3, NULL));
            Bsp_Serial_Printf(">> 转向符号已更新\r\n");
            App_Kin_Dump();
        }
        else if ((strcmp(a1, "vmove") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            /* kin vmove <x> <y目标> [段数]   垂直直线移动 */
            uint16_t steps = (a4 != NULL) ? (uint16_t)atoi(a4) : 30U;
            (void)App_Kin_VMove(strtof(a2, NULL), strtof(a3, NULL), steps);
        }
        else if (strcmp(a1, "stop") == 0)
        {
            App_Kin_Stop();
            Bsp_Serial_Printf(">> 轨迹已中止\r\n");
        }
        else if (strcmp(a1, "traj") == 0)
        {
            App_Kin_TrajStatus();
        }
        else if ((strcmp(a1, "goto") == 0) && (a2 != NULL) && (a3 != NULL))
        {
            /* kin goto <x> <y>   末端定位（mm） */
            (void)App_Kin_Goto(strtof(a2, NULL), strtof(a3, NULL));
        }
        else if ((strcmp(a1, "set") == 0) && (a2 != NULL) && (a3 != NULL) &&
                 (a4 != NULL) && (a5 != NULL) && (a6 != NULL))
        {
            if (App_Kin_Set(strtof(a2, NULL), strtof(a3, NULL), strtof(a4, NULL),
                            strtof(a5, NULL), strtof(a6, NULL)) != 0U)
            {
                Bsp_Serial_Printf(">> 参数非法（连杆长度必须 > 0）\r\n");
            }
            else
            {
                Bsp_Serial_Printf(">> 几何参数已更新\r\n");
                App_Kin_Dump();
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: kin                              看参数\r\n");
            Bsp_Serial_Printf("      kin fwd <t1> <t2>                正解 (rad)\r\n");
            Bsp_Serial_Printf("      kin inv <x> <y>                  逆解 (mm)\r\n");
            Bsp_Serial_Printf("      kin check                        闭环自检\r\n");
            Bsp_Serial_Printf("      kin sign <s1> <s2>               设转向符号 (±1)\r\n");
            Bsp_Serial_Printf("      kin goto <x> <y>                 末端定位到 (x,y) mm\r\n");
            Bsp_Serial_Printf("      kin vmove <x> <y> [段数]         垂直直线移动\r\n");
            Bsp_Serial_Printf("      kin stop / kin traj              中止 / 看轨迹状态\r\n");
            Bsp_Serial_Printf("      kin set <L1> <L2> <L3> <t1_deg> <phi_deg>   标定\r\n");
        }
    }
    else if (strncmp(line, "wrist", 5) == 0)
    {
        /* wrist                        看状态
         * wrist on|off                 开关联动
         * wrist gain <0..1>            设联动增益（标定用，从 0 慢慢加）
         * wrist k <k1> <k2> <bias>     设联动系数
         * 公式: 腕角 = K1*大臂 + K2*小臂 + bias，再按 gain 缩放 */
        char *a1 = strtok(line + 5, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        char *a4 = strtok(NULL, " ");

        if (a1 == NULL)
        {
            App_Wrist_Dump();
        }
        else if (strcmp(a1, "on") == 0)
        {
            App_Wrist_Enable(1U);
            Bsp_Serial_Printf(">> 腕关节联动 ON\r\n");
            App_Wrist_Dump();
        }
        else if (strcmp(a1, "off") == 0)
        {
            App_Wrist_Enable(0U);
            Bsp_Serial_Printf(">> 腕关节联动 OFF（舵机停在当前位置）\r\n");
        }
        else if ((strcmp(a1, "gain") == 0) && (a2 != NULL))
        {
            App_Wrist_SetGain(strtof(a2, NULL));
            App_Wrist_Dump();
        }
        else if ((strcmp(a1, "k") == 0) && (a2 != NULL) && (a3 != NULL) && (a4 != NULL))
        {
            App_Wrist_SetCoef(strtof(a2, NULL), strtof(a3, NULL), strtof(a4, NULL));
            App_Wrist_Dump();
        }
        else
        {
            Bsp_Serial_Printf("用法: wrist                     看状态\r\n");
            Bsp_Serial_Printf("      wrist on|off              开关联动\r\n");
            Bsp_Serial_Printf("      wrist gain <0..1>         联动增益（标定用）\r\n");
            Bsp_Serial_Printf("      wrist k <k1> <k2> <bias>  联动系数\r\n");
        }
    }
    else if (strncmp(line, "servo", 5) == 0)
    {
        /* servo                              看所有通道状态
         * servo <ch> <角度>                 设角度（度）—— 统一口径
         *                                  例: servo 1 200 = 舵机1 到 200 度
         * servo range <ch> <min> <max> <deg> 标定量程（高级）
         * servo center [<ch> <us>]           回中位 / 设中位
         * <ch> = 1|2|3 或 ch1|ch2|ch3
         * 通道: CH1 = 腕关节, CH2/CH3 = 夹爪 */
        char *a1 = strtok(line + 5, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        char *a4 = strtok(NULL, " ");

        if (a1 == NULL)
        {
            Bsp_Servo_Dump();
        }
        else if (strcmp(a1, "center") == 0)
        {
            if (a2 == NULL)
            {
                Bsp_Servo_CenterAll();
                Bsp_Serial_Printf(">> 三个通道都回中位\r\n");
            }
            else
            {
                int32_t ch = console_parse_servo(a2);
                if ((ch < 0) || (a3 == NULL))
                {
                    Bsp_Serial_Printf("用法: servo center <ch> <us>\r\n");
                }
                else
                {
                    (void)Bsp_Servo_SetCenter((Enum_Bsp_Servo)ch, (uint16_t)atoi(a3));
                    Bsp_Serial_Printf(">> %s center=%s us\r\n",
                                      Bsp_Servo_Name((Enum_Bsp_Servo)ch), a3);
                }
            }
        }
        else if (strcmp(a1, "range") == 0)
        {
            char *a5 = strtok(NULL, " ");
            int32_t ch = (a2 != NULL) ? console_parse_servo(a2) : -1;
            if ((ch < 0) || (a3 == NULL) || (a4 == NULL) || (a5 == NULL))
            {
                Bsp_Serial_Printf("用法: servo range <ch> <min_us> <max_us> <deg>  (高级，改量程)\r\n");
                Bsp_Serial_Printf("      例: servo range 3 500 2500 270\r\n");
            }
            else if (Bsp_Servo_SetRange((Enum_Bsp_Servo)ch, (uint16_t)atoi(a3),
                                        (uint16_t)atoi(a4), strtof(a5, NULL)) != 0U)
            {
                Bsp_Serial_Printf(">> 参数非法（脉宽须在 500~2500us 内且 min<max）\r\n");
            }
            else
            {
                Bsp_Serial_Printf(">> %s range=%s~%s us / %s deg\r\n",
                                  Bsp_Servo_Name((Enum_Bsp_Servo)ch), a3, a4, a5);
            }
        }
        else
        {
            int32_t ch = console_parse_servo(a1);
            if (ch < 0)
            {
                Bsp_Serial_Printf("通道只能是 1/2/3（或 ch1/ch2/ch3）\r\n");
            }
            else if (a2 == NULL)
            {
                Bsp_Serial_Printf("用法: servo <ch> <角度>\r\n");
                Bsp_Serial_Printf("      例: servo 1 200   -> 舵机1 到 200 度\r\n");
            }
            else
            {
                /* ★ 一个数就是**角度**。为了兼容老习惯，
                 *   仍接受 `servo <ch> a <角度>` 的写法（a 可有可无）。 */
                const char *val = (strcmp(a2, "a") == 0) ? a3 : a2;
                if (val == NULL)
                {
                    Bsp_Serial_Printf("用法: servo <ch> <角度>\r\n");
                }
                else
                {
                    float deg = strtof(val, NULL);

                    /* ⚠️ 防止把旧的脉宽写法当角度用：
                     *   `servo 2 1800` 会被当成 1800 度 -> 钳到 270 度，跑到头。
                     *   所以 > 270 直接拒绝，并提示。 */
                    if ((deg < 0.0f) || (deg > 270.0f))
                    {
                        Bsp_Serial_Printf(">> %s 超范围: %s 度（只接受 0~270）\r\n",
                                          Bsp_Servo_Name((Enum_Bsp_Servo)ch), val);
                        Bsp_Serial_Printf("   ⚠️ 现在参数是**角度**，不是脉宽\r\n");
                        {
                            char d1800[12];
                            App_Console_FmtF(d1800, (int)sizeof(d1800),
                                             (1800.0f - 500.0f) / 2000.0f * 270.0f, 1U);
                            Bsp_Serial_Printf("      脉宽 1800us 对应 %s 度\r\n", d1800);
                        }
                    }
                    else
                    {
                        (void)Bsp_Servo_SetAngle((Enum_Bsp_Servo)ch, deg);
                        Bsp_Serial_Printf(">> %s -> %s 度 (pulse=%u us)\r\n",
                                          Bsp_Servo_Name((Enum_Bsp_Servo)ch), val,
                                          (unsigned)Bsp_Servo_GetPulse((Enum_Bsp_Servo)ch));
                    }
                }
            }
        }
    }
    else if (strncmp(line, "pos", 3) == 0)
    {
        /* pos <关节> <目标rad>   位置闭环走到目标
         * pos off                退出位置模式
         * pos                    查看定点状态 */
        char *jt = strtok(line + 3, " ");
        char *tt = strtok(NULL, " ");

        if (jt == NULL)
        {
            App_Motor_PrintPos();
        }
        else if (strcmp(jt, "off") == 0)
        {
            App_Motor_PosStop(APP_JOINT_SHOULDER);
            App_Motor_PosStop(APP_JOINT_ELBOW);
            Bsp_Serial_Printf(">> 位置模式已退出\r\n");
        }
        else if (tt == NULL)
        {
            Bsp_Serial_Printf("用法: pos <关节> <目标rad>   或  pos off\r\n");
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) != 0U)
            {
                Bsp_Serial_Printf("关节只能是 0/1 或 shoulder/elbow\r\n");
            }
            else
            {
                float tgt = strtof(tt, NULL);
                float lo = 0.0f, hi = 0.0f;
                App_Motor_GetLimit(j, &lo, &hi);

                if ((tgt < lo) || (tgt > hi))
                {
                    /* 打出实际限位值，别用字面量 "lo"/"hi" */
                    char lo_s[16], hi_s[16];
                    App_Console_FmtF(lo_s, (int)sizeof(lo_s), lo, 3U);
                    App_Console_FmtF(hi_s, (int)sizeof(hi_s), hi, 3U);
                    Bsp_Serial_Printf(">> 目标超软限位 [%s, %s]，拒绝\r\n", lo_s, hi_s);
                }
                else
                {
                    App_Motor_PosStart(j, tgt);

                    /* ⚠️ 不用 %.3f —— nano.specs 不支持 %f，会打成空白 */
                    char tgt_s[16];
                    App_Console_FmtF(tgt_s, (int)sizeof(tgt_s), tgt, 3U);

                    Bsp_Serial_Printf(">> %s 走向目标 %s rad\r\n",
                                      (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                                      tgt_s);
                    Bsp_Serial_Printf("   敲 pos 看状态，pos off 退出\r\n");
                }
            }
        }
    }
    else if (strncmp(line, "ff", 2) == 0)
    {
        /* ff <关节> <up> <down>   分方向设摩擦补偿
         *   up   = ang 增大方向（大臂抬升，对抗重力）-> 需要大
         *   down = ang 减小方向（大臂下落，重力帮忙）-> 需要小 */
        char *jt = strtok(line + 2, " ");
        char *ut = strtok(NULL, " ");
        char *dt = strtok(NULL, " ");

        if ((jt != NULL) && (ut != NULL) && (dt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetBreakaway(j, strtof(ut, NULL), strtof(dt, NULL));
                Bsp_Serial_Printf(">> %s ff: up=%s down=%s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", ut, dt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: ff <关节> <up> <down>   例: ff 0 780 500\r\n");
            Bsp_Serial_Printf("      up=ang增大方向(抬升,对抗重力) down=ang减小方向(下落)\r\n");
        }
    }
    else if (strncmp(line, "table", 5) == 0)
    {
        /* table                打印两个关节的补偿表
         * table <关节>         打印指定关节
         * table <关节> clear   只清指定关节
         * table clear          **清空两个关节**（慎用！会丢掉已学好的表） */
        char *a1 = strtok(line + 5, " ");
        char *a2 = strtok(NULL, " ");

        if (a1 == NULL)
        {
            App_Motor_DumpAdaptTable(APP_JOINT_SHOULDER);
            App_Motor_DumpAdaptTable(APP_JOINT_ELBOW);
        }
        else if (strcmp(a1, "clear") == 0)
        {
            App_Motor_ClearAdaptTable(APP_JOINT_SHOULDER);
            App_Motor_ClearAdaptTable(APP_JOINT_ELBOW);
            Bsp_Serial_Printf(">> [警告] 两个关节的补偿表都已清空，需要重新学\r\n");
            Bsp_Serial_Printf("   (只想清一个请用: table <关节> clear)\r\n");
        }
        else if ((strcmp(a1, "reset") == 0) || (strcmp(a1, "factory") == 0))
        {
            App_Motor_ResetAdaptTable(APP_JOINT_SHOULDER);
            App_Motor_ResetAdaptTable(APP_JOINT_ELBOW);
            Bsp_Serial_Printf(">> 已恢复出厂表（大臂回到实机学的值）\r\n");
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(a1, &j) == 0U)
            {
                if (a2 != NULL)
                {
                    if (strcmp(a2, "clear") == 0)
                    {
                        App_Motor_ClearAdaptTable(j);
                        Bsp_Serial_Printf(">> 已清空为爬升起点\r\n");
                    }
                    else if ((strcmp(a2, "reset") == 0) || (strcmp(a2, "factory") == 0))
                    {
                        App_Motor_ResetAdaptTable(j);
                        Bsp_Serial_Printf(">> 已恢复出厂表\r\n");
                    }
                }
                else
                {
                    App_Motor_DumpAdaptTable(j);
                }
            }
        }
    }
    else if (strncmp(line, "adaptp", 6) == 0)
    {
        /* adaptp <关节> <start> <max> <step> */
        char *jt = strtok(line + 6, " ");
        char *a1 = strtok(NULL, " ");
        char *a2 = strtok(NULL, " ");
        char *a3 = strtok(NULL, " ");
        if ((jt != NULL) && (a1 != NULL) && (a2 != NULL) && (a3 != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetAdaptParam(j, strtof(a1, NULL), strtof(a2, NULL), strtof(a3, NULL));
                Bsp_Serial_Printf(">> %s adapt: start=%s max=%s step=%s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", a1, a2, a3);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: adaptp <关节> <start> <max> <step>   例: adaptp 0 300 2000 1.5\r\n");
        }
    }
    else if (strncmp(line, "adapt", 5) == 0)
    {
        /* adapt <关节> on|off */
        char *jt = strtok(line + 5, " ");
        char *vt = strtok(NULL, " ");
        if ((jt != NULL) && (vt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                uint8_t on = (strcmp(vt, "on") == 0) ? 1U : 0U;
                App_Motor_SetAdaptive(j, on);
                Bsp_Serial_Printf(">> %s 自适应 %s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                                  on ? "ON" : "OFF");
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: adapt <关节> on|off\r\n");
        }
    }
    else if (strncmp(line, "bias", 4) == 0)
    {
        /* bias <关节> <rad>   设死区误差补偿偏置
         * 有效目标 = 用户目标 - bias */
        char *jt = strtok(line + 4, " ");
        char *vt = strtok(NULL, " ");
        if ((jt != NULL) && (vt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetPosBias(j, strtof(vt, NULL));
                Bsp_Serial_Printf(">> %s 偏置 = %s rad (有效目标 = 用户目标 - %s)\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", vt, vt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: bias <关节> <rad>   例: bias 1 0.045\r\n");
            Bsp_Serial_Printf("      误差稳定偏负(多走) -> 偏置取正值\r\n");
        }
    }
    else if (strncmp(line, "hold", 4) == 0)
    {
        /* hold <关节> <电流>   设冻结保持电流（带符号）
         * 冻结时输出这个电流顶住重力。0 = 不给（自锁的关节用）。*/
        char *jt = strtok(line + 4, " ");
        char *vt = strtok(NULL, " ");
        if ((jt != NULL) && (vt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetHold(j, strtof(vt, NULL));
                Bsp_Serial_Printf(">> %s 保持电流 = %s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", vt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: hold <关节> <电流>   例: hold 1 -400\r\n");
            Bsp_Serial_Printf("      冻结时输出该电流顶住重力；0 = 不给\r\n");
            Bsp_Serial_Printf("      ⚠️ 符号要能顶住重力（小臂往上需要负电流）\r\n");
        }
    }
    else if (strncmp(line, "slack", 5) == 0)
    {
        /* slack <关节> <omega> <decay>   设「力给多了」判据 */
        char *jt = strtok(line + 5, " ");
        char *ot = strtok(NULL, " ");
        char *dt = strtok(NULL, " ");
        if ((jt != NULL) && (ot != NULL) && (dt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetSlackParam(j, strtof(ot, NULL), strtof(dt, NULL));
                Bsp_Serial_Printf(">> %s slack: omega=%s decay=%s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", ot, dt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: slack <关节> <omega> <decay>   例: slack 1 0.5 3\r\n");
        }
    }
    else if (strncmp(line, "export", 6) == 0)
    {
        /* export [关节]   打出可粘贴进代码的表 */
        char *jt = strtok(line + 6, " ");
        if (jt == NULL)
        {
            App_Motor_ExportTable(APP_JOINT_SHOULDER);
            App_Motor_ExportTable(APP_JOINT_ELBOW);
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_ExportTable(j);
            }
        }
    }
    else if (strncmp(line, "bucket", 6) == 0)
    {
        /* bucket <关节> <格号>          重置单格
         * bucket <关节> <格号> <值>     直接设值 */
        char *jt = strtok(line + 6, " ");
        char *bt = strtok(NULL, " ");
        char *vt = strtok(NULL, " ");

        if ((jt == NULL) || (bt == NULL))
        {
            Bsp_Serial_Printf("用法: bucket <关节> <格号> [值]   例: bucket 1 6\r\n");
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                int32_t b = atoi(bt);
                if ((b < 0) || (b >= 15))
                {
                    Bsp_Serial_Printf("格号 0..14\r\n");
                }
                else if (vt != NULL)
                {
                    /* 暂不支持直接设值（需要 up/down 两个），提示用重置 */
                    Bsp_Serial_Printf("暂不支持直接设值，请用 bucket %s %ld 重置后让它重新学\r\n", jt, (long)b);
                }
                else
                {
                    App_Motor_ResetBucket(j, (uint8_t)b);
                    Bsp_Serial_Printf(">> %s 第 %ld 格已重置为 300\r\n",
                                      (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", (long)b);
                }
            }
        }
    }
    else if (strncmp(line, "stall", 5) == 0)
    {
        /* stall <关节> <ms>   设停爬时间 */
        char *jt = strtok(line + 5, " ");
        char *vt = strtok(NULL, " ");
        if ((jt != NULL) && (vt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetAdaptStall(j, strtof(vt, NULL));
                Bsp_Serial_Printf(">> %s 停爬时间 = %s ms\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", vt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: stall <关节> <ms>   例: stall 1 1500\r\n");
        }
    }
    else if (strncmp(line, "db", 2) == 0)
    {
        /* db <关节> <rad>   设死区 */
        char *jt = strtok(line + 2, " ");
        char *vt = strtok(NULL, " ");
        if ((jt != NULL) && (vt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetDeadband(j, strtof(vt, NULL));
                Bsp_Serial_Printf(">> %s 死区 = %s rad\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", vt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: db <关节> <rad>   例: db 1 0.05\r\n");
        }
    }
    else if (strncmp(line, "brakep", 6) == 0)
    {
        /* brakep <关节> <current> <gain>   设制动强度 */
        char *jt = strtok(line + 6, " ");
        char *ct = strtok(NULL, " ");
        char *gt = strtok(NULL, " ");
        if ((jt != NULL) && (ct != NULL) && (gt != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetBrakeParam(j, strtof(ct, NULL), strtof(gt, NULL));
                Bsp_Serial_Printf(">> %s brake: %s + %s*|w|\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", ct, gt);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: brakep <关节> <current> <gain>   例: brakep 1 500 250\r\n");
        }
    }
    else if (strncmp(line, "brake", 5) == 0)
    {
        /* brake <关节> <zone_rad> <omega_rad/s>   设刹车区 */
        char *jt = strtok(line + 5, " ");
        char *zt = strtok(NULL, " ");
        char *ot = strtok(NULL, " ");
        if ((jt != NULL) && (zt != NULL) && (ot != NULL))
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) == 0U)
            {
                App_Motor_SetBrake(j, strtof(zt, NULL), strtof(ot, NULL));
                Bsp_Serial_Printf(">> %s brake: zone=%s rad, omega=%s rad/s\r\n",
                                  (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow", zt, ot);
            }
        }
        else
        {
            Bsp_Serial_Printf("用法: brake <关节> <zone_rad> <omega>   例: brake 0 0.25 0.3\r\n");
            Bsp_Serial_Printf("      zone=0 关闭刹车\r\n");
        }
    }
    else if (strncmp(line, "limit", 5) == 0)
    {
        /* limit <关节> <下界> <上界>   例: limit 0 -0.8 1.803
         * 用途：软限位现场标定，不用改代码重烧。 */
        char *jt = strtok(line + 5, " ");
        char *lo = strtok(NULL, " ");
        char *hi = strtok(NULL, " ");

        if ((jt == NULL) || (lo == NULL) || (hi == NULL))
        {
            Bsp_Serial_Printf("用法: limit <关节> <下界rad> <上界rad>\r\n");
            Bsp_Serial_Printf("      例: limit 0 -0.8 1.803\r\n");
            Bsp_Serial_Printf("      当前值可敲 motor 查看 (limit=[.., ..])\r\n");
        }
        else
        {
            Enum_App_Joint j;
            if (console_parse_joint(jt, &j) != 0U)
            {
                Bsp_Serial_Printf("关节只能是 0/1 或 shoulder/elbow\r\n");
            }
            else
            {
                float vlo = strtof(lo, NULL);
                float vhi = strtof(hi, NULL);
                if (App_Motor_SetLimit(j, vlo, vhi) != 0U)
                {
                    Bsp_Serial_Printf(">> 参数非法: 要求 下界<上界 且 区间<=整圈(6.2832)\r\n");
                }
                else
                {
                    Bsp_Serial_Printf(">> %s limit = [%s, %s]\r\n",
                                      (j == APP_JOINT_SHOULDER) ? "shoulder" : "elbow",
                                      lo, hi);
                }
            }
        }
    }
    else if (strcmp(line, "ratio") == 0)
    {
        App_Motor_PrintRatio();
    }
    else if (strcmp(line, "zero") == 0)
    {
        /* 把当前位置设为机械零点。
         * 先打一遍状态，让操作者确认"零的就是想要的位置"。 */
        Bsp_Serial_Printf("zeroing at current position...\r\n");
        App_Motor_PrintStatus();
        App_Motor_SetZero();
        Bsp_Serial_Printf(">> zero set (both joints now read 0.000 rad)\r\n");
    }
    else
    {
        Bsp_Serial_Printf("unknown: %s  (输入 help 看命令)\r\n", line);
    }
}

/* 内部：处理一个完整行，并回显「已执行」确认 */
static void console_feed_line(void)
{
    if (s_overflow)
    {
        Bsp_Serial_Printf("\r\nline too long (%u max), discarded\r\n", CONSOLE_LINE_MAX - 1U);
        s_overflow = 0U;
        s_len = 0U;
        return;
    }

    if (s_len == 0U)
    {
        return;   /* 空行 */
    }

    s_line[s_len] = '\0';

    /* 先回显我们收到的完整命令。
     * 这条确认很重要：它把「命令收到了、正在执行」和「什么都没发生」区分开，
     * 否则终端上只有自己的本地回显，看不出 MCU 到底收到没有。 */
    Bsp_Serial_Printf(">> %s\r\n", s_line);

    console_exec(s_line);
    s_len = 0U;
}

/* ---- 内部：处理一个收到的字节 ---- */
static void console_feed_byte(uint8_t c)
{
    /* 回车 / 换行 -> 一行结束。
     * 有些终端发 CR，有些发 LF，有些发 CRLF。
     * 收到 CRLF 时会连续触发两次：第二次因为 s_len==0 直接返回，无副作用。 */
    if ((c == '\r') || (c == '\n'))
    {
        console_echo('\r');
        console_echo('\n');
        console_feed_line();
        console_prompt();
        return;
    }

    /* 退格：从缓冲里去掉一个字符，并在终端上擦掉它 */
    if ((c == 0x08U) || (c == 0x7FU))
    {
        if (s_len > 0U)
        {
            s_len--;
            console_echo(0x08U);   /* 光标左移 */
            console_echo(' ');     /* 用空格覆盖 */
            console_echo(0x08U);   /* 光标再左移 */
        }
        return;
    }

    /* 只接受可打印 ASCII，其它一律忽略（避免二进制噪声污染命令） */
    if ((c < 0x20U) || (c > 0x7EU))
    {
        return;
    }

    if (s_len >= (CONSOLE_LINE_MAX - 1U))
    {
        s_overflow = 1U;   /* 超长：标记，等换行时整行丢弃 */
        return;
    }

    s_line[s_len] = (char)c;
    s_len++;
    console_echo(c);
}

/* ==================================================================
 * 对外接口
 * ================================================================== */

/* 空闲多久就把已输入的内容当一条命令执行（ms）
 *
 * 为什么要这个兜底：
 *   不同终端发的行结束符不一样（CR / LF / CRLF / 甚至不发），
 *   依赖行结束符会导致「字符回显了但命令没执行」这种难查的现象。
 *   加了空闲超时后，**不管终端发不发换行，命令都能跑**。
 *
 * 副作用：没法用"打一半停一下再接着打"的方式输入 —— 但这在调参场景里
 * 反而是好事（打了就会执行，反馈及时）。 */
#define CONSOLE_IDLE_EXEC_MS 400U

void App_Console_Init(void)
{
    s_len = 0U;
    s_overflow = 0U;
    s_idle_ms = 0U;
    s_last_rx_total = Bsp_Serial_RxTotal();

    /* 周期日志默认**关闭** —— 不然每秒一行 tick 会把命令输出冲散。
     * 想看的时候敲 `log on`。
     * 注意：这里只关周期日志，提示符和回显不受影响。 */
    s_log_on = 0U;

    Bsp_Serial_Printf("\r\n可输入命令（输入 help 看列表）：\r\n");
    console_help();
    console_prompt();
}

void App_Console_Poll(void)
{
    uint8_t c;
    uint8_t got_any = 0U;

    /* 一次取完缓冲里的所有字节。控制台是人工输入，量很小，不会长时间占用。 */
    while (Bsp_Serial_RxPop(&c) != 0)
    {
        console_feed_byte(c);
        got_any = 1U;
    }

    /* 空闲超时兜底：有内容但一段时间没有新字节 -> 当作一条命令执行。
     * 这条路径覆盖了「终端不发行结束符」的情况。 */
    if (got_any)
    {
        uint32_t total = Bsp_Serial_RxTotal();

        /* 有新字节就刷新空闲计时。
         * 用"总字节数是否变化"判断有没有新输入，比单独维护时间戳简单。 */
        if (total != s_last_rx_total)
        {
            s_last_rx_total = total;
            s_idle_ms = 0U;
        }
    }

    if (s_len > 0U)
    {
        s_idle_ms += CONSOLE_POLL_PERIOD_MS;

        if (s_idle_ms >= CONSOLE_IDLE_EXEC_MS)
        {
            s_idle_ms = 0U;
            console_echo('\r');
            console_echo('\n');
            console_feed_line();
            console_prompt();
        }
    }
    else
    {
        s_idle_ms = 0U;
    }
}

/* ==================================================================
 * 定点格式化（不依赖 %f）
 * ------------------------------------------------------------------
 * 纯整数运算：把浮点乘以 10^decimals 后四舍五入成整数，再手工插小数点。
 * 好处：不用给链接器加 -u _printf_float（省约 10KB Flash），
 *       而且结果在编译期就确定，不会因库配置不同而变。
 * ================================================================== */
int App_Console_FmtF(char *buf, int n, float v, uint8_t decimals)
{
    if ((buf == NULL) || (n <= 0))
    {
        return 0;
    }
    if (decimals > 3U)
    {
        decimals = 3U;
    }

    /* 防 NaN / inf：钳到一个安全值，避免 (int32_t) 转换出垃圾 */
    if (!(v > -1.0e9f) || !(v < 1.0e9f))
    {
        v = 0.0f;
    }

    uint8_t neg = 0U;
    if (v < 0.0f)
    {
        neg = 1U;
        v = -v;
    }

    /* 放大到整数 */
    int32_t scale = 1;
    for (uint8_t i = 0U; i < decimals; i++)
    {
        scale *= 10;
    }

    int32_t scaled = (int32_t)((v * (float)scale) + 0.5f);

    int32_t ip = scaled / scale;          /* 整数部分 */
    int32_t fp = scaled % scale;          /* 小数部分 */

    if (decimals == 0U)
    {
        return snprintf(buf, (size_t)n, "%s%ld", neg ? "-" : "", (long)ip);
    }

    return snprintf(buf, (size_t)n, "%s%ld.%0*ld",
                    neg ? "-" : "",
                    (long)ip,
                    (int)decimals, (long)fp);
}

uint8_t App_Console_IsLogOn(void)
{
    return s_log_on;
}
