/**
 * @file    app_do.c
 * @brief   舵机 + 机械臂动作编排实现：表驱动、非阻塞、事件沿触发。
 *
 * 执行器照搬 RC 工程 `User/app_servo.c`（那套跑得很稳、只有约 40 行）：
 *     写一个角 -> 保持 Hold_Ms 毫秒 -> 下一步
 * 外面套一层"可选的机械臂走位"：走位 -> 等停稳 -> 跑舵机步骤 -> 补偿收尾。
 *
 * ⚠⚠ **要改的东西只有下面 `s_act_table[]` 这张表**。
 */

#include "app_do.h"

#include "bsp_servo.h"
#include "bsp_serial.h"
#include "app_console.h"     /* App_Console_FmtF：不用 %f */
#include "app_wrist.h"
#include "app_grip.h"   /* App_Grip_RestDeg */
#include "app_motor.h"
#include "app_prog.h"

#include "cmsis_os.h"

#include <stddef.h>          /* NULL */
#include <string.h>          /* strcmp */
#include <stdio.h>           /* snprintf */

/* ================================================================== */
/* ★★★ 要填的表 ★★★                                                   */
/* ================================================================== */
/* 通道号（= bsp_servo 的 Enum_Bsp_Servo），三个通道统一 0~270 度：
 *   0 = CH1  腕关节（保持末端姿态）    1 = CH2  前爪    2 = CH3  后爪
 *
 * 一步一步来：**写角度 -> 保持 Hold_Ms 毫秒 -> 下一步**。
 *   例（两步、中间停 300ms）：{ {1, 175.0f, 300U}, {2, 60.0f, 0U} }
 *   不想动那一轴就整步省掉；只想等一会儿就写 { DO_CH_NONE, 0.0f, 500U }。
 *   角度越界会被驱动钳到 0~270 度，不会打坏舵机。
 */

/* ---- 上电初始位置 ----
 * ★ **这张表是"上电角度"的唯一来源。**
 *   `App_Comm_BootDeg()` 直接读它，用于 PWM 启动前的预装载 ——
 *   这样"上电第一个脉冲"和"boot 动作第一步"必然是同一个值，不会来回摆。
 *
 * ⚠️ 后爪**上电是 54 度**，跟它的"松手位"（app_grip 的 130 度）**不是一回事**：
 *     上电 54 度  = 收得很紧的初始姿态
 *     松手 130 度 = 夹取动作完成后放开的姿态
 *   **所以这里必须写明确的 54.0f** —— 写 0 会去取 app_grip 的 130，上电就会摆。
 *
 *   前爪两处一致，写 0（取 app_grip 的松手位 168.5）即可。 */
static const Struct_Do_Step s_step_boot[] = {
    { 0U,            143.0f, 500U },   /* 腕关节（= 联动 bias）*/
    { DO_CH_REST_B,   54.0f, 300U },   /* 后爪：**上电 54 度**（≠ 松手位 130）*/
    { DO_CH_REST_F,    168.0f, 300U },   /* 前爪：0 = 取 app_grip 松手位（168.5）*/
};

/**
 * @brief 上电时该给某个舵机什么角度 —— 直接读 s_step_boot[]。
 *
 * ★ 为什么要这个函数：
 *   TIM1 启动那一刻的 compare 值决定舵机收到的**第一个脉冲**。
 *   如果预装载的值和 boot 动作的值不一致，舵机会先被拽到一个位置、
 *   224ms 后再被拉到另一个位置 —— **看起来就是"刚上电来回摆一下"**。
 *   （踩过：后爪预装载 130、boot 动作 54，差 76 度，摆得非常明显。）
 *
 *   现在两边读**同一张表**，物理上不可能不一致。
 *
 * @param ch  Enum_Bsp_Servo 下标（0=CH1 腕关节 1=CH2 前爪 2=CH3 后爪）
 * @return 该通道上电角度（度）；该通道不在表里则返回 -1
 */
float App_Do_BootDeg(uint8_t ch)
{
    for (uint8_t i = 0U; i < DO_STEPS(s_step_boot); i++)
    {
        /* ★ 必须把**哨兵**解析成物理通道号再比 ——
         *   s_step_boot[] 里前爪/后爪写的是 DO_CH_REST_F(0xFB) / DO_CH_REST_B(0xFA)，
         *   直接拿 ch（0/1/2）去比**永远匹配不上**，函数会返回 -1，
         *   于是预装载全部退化成中位 135 度 —— 上电先到中位、
         *   224ms 后 boot 动作再拉到 54/168.5，**看起来就是来回摆**。
         *   （踩过这个坑。） */
        uint8_t step_ch = s_step_boot[i].Ch;

        if (step_ch == DO_CH_REST_F)      { step_ch = 1U; }   /* 前爪 = CH2 */
        else if (step_ch == DO_CH_REST_B) { step_ch = 2U; }   /* 后爪 = CH3 */

        if (step_ch == ch)
        {
            const Struct_Do_Step *st = &s_step_boot[i];

            /* 写 0 表示"去取 app_grip 的标定值" */
            return (st->Angle_Deg > 0.5f) ? st->Angle_Deg
                                          : App_Grip_RestDeg(ch);
        }
    }
    return -1.0f;
}

/* ---- 0x01 复位 ----
 * ★ 执行顺序：**先取消腕关节补偿 -> 舵机归位 -> 机械臂折叠**
 *
 * 为什么补偿要在**舵机段第一步**就关掉，而不是等收尾：
 *   补偿一开着，腕关节就跟着大臂/小臂角度联动。
 *   复位时机械臂要折叠回 (135,152)，如果补偿还开着，
 *   折叠过程中腕关节会一直被公式改来改去，
 *   "舵机归位到 143 度"这个动作等于白做。
 *   所以先关，再摆舵机，最后才让机械臂动。 */
static const Struct_Do_Step s_step_reset[] = {
    { DO_CH_COUPLE_OFF, 0.0f,   0U },   /* ① 先取消补偿 */
    { 0U, 143.0f, 500U },               /* ② 腕关节回 bias */
    { DO_CH_REST_B, 54.0f, 300U },       /* ③ 后爪：收起位 */
    { DO_CH_REST_F, 0.0f, 300U },       /* ④ 前爪：grip off */
};

/* ---- 0x02 开始作业（立起）----
 * ★ 夹爪动作**不写死角度**，用 DO_CH_REST_* 让运行时去 app_grip 取标定值：
 *   以前这里写死 {1U, 175.5f} 和 {2U, 130.0f}，
 *   而 app_grip.c 的标定是 168.5 / 收起 54 ——
 *   **同一个位置两份数据、还互相打架**：
 *     · 前爪：0x02 拉到 175.5，而 grip off 是 168.5 -> 回不到 grip off
 *     · 后爪：0x02 拉到 130，把已经收起的后爪又拉出来
 *   改成哨兵后 `grip cfg` 一改，这里自动跟着变。 */
static const Struct_Do_Step s_step_stand[] = {
    { DO_CH_REST_B, 0.0f, 200U },   /* 后爪：保持收起位 */
    { DO_CH_REST_F, 0.0f, 200U },   /* 前爪：grip off */
};

/* ---- 0x03 00 到位任务（★ 待你填）---- */
static const Struct_Do_Step s_step_t3_arm[] = {
    /* { 1U, 202.5f, 300U }, */
    {2U, 74.0f, 300U},
};

/* ---- 0x03 01 舵机任务（★ 待你填）---- */
static const Struct_Do_Step s_step_t3_servo[] = {
    { 1U, 215.0f, 200U },
    { 1U, 175.0f, 0U },
};

/* ---- 0x04 点位任务（★ 舵机动作待你填）----
 * 走位坐标在下面动作表的 arm_x / arm_y。
 *
 * 格式：{ 通道, 角度, 保持ms }
 *   通道 0 = CH1 腕关节    1 = CH2 前爪    2 = CH3 后爪
 *   想只延时不动舵机 -> { DO_CH_NONE, 0.0f, 500U }
 *   想在步骤里开关补偿 -> { DO_CH_COUPLE_OFF, 0.0f, 0U }
 *
 * ★ 加一步就多写一行，**步数自动算**（表格里用 DO_STEPS）。 */
static const Struct_Do_Step s_step_c04[] = {
    {1U, 175.5f, 0U}, /* 夹爪 -> grip off */
    {2U, 130.0f, 0U},

};

/* ---- 0x08 点位任务（★ 坐标 + 舵机动作都待你填）----
 * 走位坐标在下面动作表的 arm_x / arm_y。
 *
 * 格式：{ 通道, 角度, 保持ms }
 *   通道 0 = CH1 腕关节    1 = CH2 前爪    2 = CH3 后爪
 *   想只延时不动舵机 -> { DO_CH_NONE, 0.0f, 500U }
 *   想在步骤里开关补偿 -> { DO_CH_COUPLE_OFF, 0.0f, 0U }
 *
 * ★ 加一步就多写一行，**步数自动算**（表格里用 DO_STEPS）。 */
static const Struct_Do_Step s_step_c08[] = {
    /* ★ 待你填，例如： */
    /* { 1U, 202.5f, 300U },    前爪 -> 夹取 */
    /* { 2U, 162.0f, 300U },    后爪 -> 夹取 */
};

/* ---- 0x09 点位任务（★ 坐标 + 舵机动作都待你填）----
 * 走位坐标在下面动作表的 arm_x / arm_y。
 * 和 0x08 同构：先走位，到位后再跑下面的舵机步骤。
 *
 * 格式：{ 通道, 角度, 保持ms }
 *   通道 0 = CH1 腕关节    1 = CH2 前爪    2 = CH3 后爪（收起不用）
 *   特殊通道：
 *     DO_CH_NONE        只延时，不动舵机
 *     DO_CH_TAP         拍打一次（只前爪，非阻塞）
 *     DO_CH_COUPLE_OFF  关腕关节补偿
 *     DO_CH_COUPLE_ON   开腕关节补偿
 *
 * ★ 加一步就多写一行，**步数自动算**（表格里用 DO_STEPS）。 */
static const Struct_Do_Step s_step_c09[] = {
    /* ★ 待你填，例如： */
    {2U, 80.0f, 0U}
    /* { 1U, 202.5f, 300U },    前爪 -> 夹取 */
    /* { DO_CH_TAP, 0.0f, 0U }, 拍打一次 */
};

/* ================================================================== */
/* 动作表                                                              */
/* ================================================================== */
/* 字段：
 *   名字, 走位x, 走位y（DO_NO_ARM = 不走位）, 步骤数组, **DO_STEPS(步骤数组)**,
 *   Wait_Done（1=流程等它跑完）, Zero_Arm（1=先标零）,
 *   Arm_First（1=先走位再动舵机  0=先动舵机再走位）,
 *   Couple_After（0=跑完关补偿  1=跑完开补偿  2=不动）
 *
 * ★ 步数一律写 `DO_STEPS(数组名)` —— **不要手填数字**。
 *   手填的话"加了一步忘了改 Count"会让那一步永远不执行（踩过）。
 *
 * 三种用法：
 *   ① 只走位        : Count=0，arm_x/arm_y 填坐标
 *   ② 只动舵机      : arm_x/arm_y = DO_NO_ARM，Steps 填步骤
 *   ③ 走位 + 舵机   : 两者都填，顺序由 Arm_First 决定
 *
 * ★ 走位一律用 **vmove（笛卡尔直线插补）**
 *   —— 见 app_prog.c 的 App_Prog_RunPath()，它把每个点都设成
 *   `PROG_MOVE_LINE`（展开成一段轨迹、每步逆解）。
 *   不是 goto 的关节直走 —— 关节直走会让末端画弧线、
 *   可能半路撞到台面或工件。
 *
 * ⚠️ 走位坐标是**绝对坐标**（原点 = 肩关节），
 *   不是"相对当前位置"。不可达会报
 *   `# !! do: '名字' 走位启动失败（不可达？）`。
 */
static const Struct_Do_Act s_act_table[DO_ACT_COUNT] = {
    /*                    名字         走位x       走位y      步骤             步数 等? 标零? 先走位? 补偿 */
    /* 0x00 校准机械臂（标零）：只把当前位置设为机械零点，不动执行器。
     * ★ Couple_After=0（**标零后关补偿**）：
     *   标零会把关节角归零，如果补偿还开着，腕关节会立刻按公式跳到
     *   另一个角度 —— 标完零末端会猛地动一下。 */
    [DO_ACT_CMD_00]    = { "cmd00",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 1U, 1U, 0U },
    /* 0x01 复位：★ **先取消补偿 -> 舵机归位 -> 机械臂折叠**
     *   Arm_First=0：舵机段先跑。
     *   Couple_After=2：收尾不动补偿 —— 它在**步骤第 1 步**就关掉了，
     *   这样机械臂折叠全程补偿都是关的。 */
    [DO_ACT_CMD_01]    = { "cmd01",  135.0f,    152.0f,    s_step_reset,     DO_STEPS(s_step_reset),  1U, 0U, 0U, 2U },  /* vmove */
    /* 0x02 开始作业：★ **先立起来，再动夹爪，最后开补偿**
     *   Arm_First=1。机械臂先到位，夹爪再动作，避免半路碰到东西。 */
    [DO_ACT_CMD_02]    = { "cmd02",  270.0f,    350.0f,    s_step_stand,     DO_STEPS(s_step_stand),  1U, 0U, 1U, 1U },  /* vmove */
    /* 0x03 00 到位任务：先走位，到位后再动舵机 */
    [DO_ACT_CMD_03_00] = { "cmd0300",200.0f,    300.0f,    s_step_t3_arm,    DO_STEPS(s_step_t3_arm), 1U, 0U, 1U, 2U },  /* vmove */
    /* 0x03 01 舵机任务：不走位，Arm_First 无所谓 */
    [DO_ACT_CMD_03_01] = { "cmd0301",DO_NO_ARM, DO_NO_ARM, s_step_t3_servo,  DO_STEPS(s_step_t3_servo), 1U, 0U, 1U, 2U },
    /* 0x04 点位任务：先走位，到位后再动舵机
     *   Arm_First=1（默认，先走位）*/
    [DO_ACT_CMD_04]    = { "cmd04",  370.0f,    390.0f,    s_step_c04,       DO_STEPS(s_step_c04),    1U, 0U, 1U, 2U },  /* vmove */
    [DO_ACT_CMD_05]    = { "cmd05",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    [DO_ACT_CMD_06]    = { "cmd06",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    [DO_ACT_CMD_07]    = { "cmd07",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    /* 0x08 点位任务：先走位，到位后再动舵机
     *   ★ arm_x / arm_y 待你填（现在 DO_NO_ARM = 不走位，只跑舵机）
     *   填法例：把 DO_NO_ARM 换成 370.0f / 390.0f */
    [DO_ACT_CMD_08]    = { "cmd08",  360.0f, 370.0f, s_step_c08,       DO_STEPS(s_step_c08),    1U, 0U, 1U, 2U },  /* vmove */
    /* 0x09 点位任务：先走位，到位后再动舵机
     *   ★ arm_x / arm_y 待你填（现在 DO_NO_ARM = 不走位，只跑舵机）
     *   填法例：把 DO_NO_ARM 换成 280.0f / 380.0f */
    [DO_ACT_CMD_09]    = { "cmd09",  260.0f, 370.0f, s_step_c09,       DO_STEPS(s_step_c09),    1U, 0U, 1U, 2U },  /* vmove */
    /* 上电：只摆舵机，不动机械臂 */
    [DO_ACT_BOOT]      = { "boot",   DO_NO_ARM, DO_NO_ARM, s_step_boot,      DO_STEPS(s_step_boot),   0U, 0U, 1U, 2U },
};

/* ================================================================== */
/* 运行状态                                                            */
/* ================================================================== */

typedef enum
{
    DO_ST_IDLE = 0,
    DO_ST_ARM_EN,     /* 使能电机 + 等 C620 反馈 */
    DO_ST_ARM_GO,     /* 启动走位 */
    DO_ST_ARM_WAIT,   /* 等机械臂到位 */
    DO_ST_STEP,       /* 跑舵机步骤 */
    DO_ST_COUPLE      /* 收尾：处理补偿开关 */
} Enum_Do_State;

static Enum_Do_Act   s_cur_act   = DO_ACT_COUNT;
static Enum_Do_State s_state     = DO_ST_IDLE;
static uint8_t       s_cur_step  = 0U;
static uint32_t      s_step_tick = 0U;
static uint8_t       s_step_done = 0U;
static uint16_t      s_en_wait   = 0U;
static uint32_t      s_arm_ms    = 0U;

#define DO_EN_SETTLE_MS     200U      /* 使能后等 C620 反馈 */
#define DO_ARM_TIMEOUT_MS   20000U    /* 走位超时 */
#define DO_TICK_MS          10U       /* 调用周期 */

/* ================================================================== */
/* 内部工具                                                            */
/* ================================================================== */

static uint8_t do_act_ok(Enum_Do_Act act)
{
    return ((uint32_t)act < (uint32_t)DO_ACT_COUNT) ? 1U : 0U;
}

static uint8_t do_has_arm(const Struct_Do_Act *d)
{
    return (d->arm_x > (DO_NO_ARM + 1.0f)) ? 1U : 0U;
}

static uint8_t do_apply_step(const Struct_Do_Act *def, uint8_t idx)
{
    const Struct_Do_Step *st = &def->Steps[idx];

    if (st->Ch == DO_CH_NONE)
    {
        return 1U;   /* 只做延时的空步 */
    }

    /* ★ 步骤级的补偿开关 —— 让"取消补偿"成为舵机段的第一步，
     *   而不是等整条动作收尾才做。 */
    if (st->Ch == DO_CH_COUPLE_OFF)
    {
        App_Wrist_Enable(0U);
        Bsp_Serial_Printf("# do: '%s' 第 %u 步 -> 腕关节补偿 **已关**\r\n",
                          def->Name, (unsigned)(idx + 1U));
        return 1U;
    }
    if (st->Ch == DO_CH_COUPLE_ON)
    {
        App_Wrist_Enable(1U);
        Bsp_Serial_Printf("# do: '%s' 第 %u 步 -> 腕关节补偿 **已开**\r\n",
                          def->Name, (unsigned)(idx + 1U));
        return 1U;
    }

    /* ★ "夹爪回到 grip off 姿态" ——
     *   角度**运行时从 app_grip 取**，不写死。
     *   这样 `grip cfg` 改了标定，上电/复位步骤也跟着变。 */
    if (st->Ch == DO_CH_REST_F)
    {
        /* ★ 角度取法：步骤里写了非 0 就用它；
         *   写 0 才去 app_grip 取标定值。
         *   踩过的坑：以前**无条件**用 app_grip 的值，
         *   步骤里写的角度被完全忽略。 */
        float deg = (st->Angle_Deg > 0.5f) ? st->Angle_Deg
                                          : App_Grip_RestDeg(0U);   /* 前爪 */
        (void)Bsp_Servo_SetAngle(BSP_SERVO_CH2, deg);
        {
            char a[16];
            App_Console_FmtF(a, (int)sizeof(a), deg, 1U);
            Bsp_Serial_Printf("# do: '%s' 第 %u 步 -> 前爪 grip off = %s度\r\n",
                              def->Name, (unsigned)(idx + 1U), a);
        }
        return 1U;
    }
    if (st->Ch == DO_CH_REST_B)
    {
        float deg = (st->Angle_Deg > 0.5f) ? st->Angle_Deg
                                          : App_Grip_RestDeg(1U);   /* 后爪 */
        (void)Bsp_Servo_SetAngle(BSP_SERVO_CH3, deg);
        {
            char a[16];
            App_Console_FmtF(a, (int)sizeof(a), deg, 1U);
            Bsp_Serial_Printf("# do: '%s' 第 %u 步 -> 后爪收起 = %s度\r\n",
                              def->Name, (unsigned)(idx + 1U), a);
        }
        return 1U;
    }

    /* ★ 约定：**0 = 成功**，非 0 = 失败。
     *   踩过的坑：这里写成 `== 0U` 报错 ——
     *   舵机其实转了，日志却报"通道不存在"，
     *   而且返回值 0 让执行器以为这一步没做。 */
    uint8_t rc = Bsp_Servo_SetAngle((Enum_Bsp_Servo)st->Ch, st->Angle_Deg);
    if (rc != 0U)
    {
        if (rc == 1U)
        {
            Bsp_Serial_Printf("# !! do: '%s' 第 %u 步 Ch=%u 越界"
                              "（合法 0~%u）-> 跳过该步\r\n",
                              def->Name, (unsigned)(idx + 1U), (unsigned)st->Ch,
                              (unsigned)(BSP_SERVO_COUNT - 1U));
        }
        else
        {
            Bsp_Serial_Printf("# !! do: '%s' 第 %u 步 Ch=%u 量程为 0"
                              "（用 servo range 设定）-> 跳过该步\r\n",
                              def->Name, (unsigned)(idx + 1U), (unsigned)st->Ch);
        }
        return 0U;
    }

    {
        char a[16];
        App_Console_FmtF(a, (int)sizeof(a), st->Angle_Deg, 1U);
        /* \u2605 \u8fde**\u5b9e\u9645\u8109\u5bbd**\u4e00\u8d77\u6253\uff1a\u4e0a\u7535\u8bca\u65ad\u65f6\u80fd\u76f4\u63a5\u770b\u51fa
         *   "\u9884\u88c5\u8f7d\u7ed9\u7684\u503c"\u548c"\u8fd9\u4e00\u6b65\u5199\u7684\u503c"\u5230\u5e95\u5dee\u4e0d\u5dee\u3002 */
        Bsp_Serial_Printf("# do: '%s' \u7b2c %u/%u \u6b65 -> %s = %s\u5ea6\uff08\u4fdd\u6301 %ums\uff09"
                          " \u5b9e\u9645\u8109\u5bbd=%uus\r\n",
                          def->Name, (unsigned)(idx + 1U), (unsigned)def->Count,
                          Bsp_Servo_Name((Enum_Bsp_Servo)st->Ch), a,
                          (unsigned)st->Hold_Ms,
                          (unsigned)Bsp_Servo_GetPulse((Enum_Bsp_Servo)st->Ch));
    }
    return 1U;
}

static void do_idle(void)
{
    s_cur_act   = DO_ACT_COUNT;
    s_state     = DO_ST_IDLE;
    s_cur_step  = 0U;
    s_step_done = 0U;
    s_en_wait   = 0U;
    s_arm_ms    = 0U;
}

/* ================================================================== */
/* 生命周期 / 触发                                                     */
/* ================================================================== */

void App_Do_Init(void)
{
    /* ⚠ 直接赋值：调度器启动前没有并发。 */
    s_cur_act   = DO_ACT_COUNT;
    s_state     = DO_ST_IDLE;
    s_cur_step  = 0U;
    s_step_done = 0U;
    s_en_wait   = 0U;
    s_arm_ms    = 0U;
    s_step_tick = 0U;
}

uint8_t App_Do_Run(Enum_Do_Act act)
{
    const Struct_Do_Act *d;
    uint8_t has_arm;

    if (do_act_ok(act) == 0U)
    {
        Bsp_Serial_Printf("# !! do: 槽位 %u 非法（0~%u）\r\n",
                          (unsigned)act, (unsigned)(DO_ACT_COUNT - 1U));
        return 0U;
    }

    d       = &s_act_table[act];
    has_arm = do_has_arm(d);

    /* ---- 标零（0x00 专用）---- */
    if (d->Zero_Arm != 0U)
    {
        App_Motor_SetZero();
        Bsp_Serial_Printf("# do: '%s' 已标零（当前位置 = 机械零点）\r\n", d->Name);
    }

    /* ---- 什么都没配置 = 安全空动作 ---- */
    if ((has_arm == 0U) && ((d->Steps == NULL) || (d->Count == 0U)))
    {
        if (d->Zero_Arm == 0U)
        {
            Bsp_Serial_Printf("# do: '%s' 未配置（没走位也没步骤）-> 什么都不做\r\n",
                              d->Name);
        }
        if (s_cur_act == act)
        {
            do_idle();
        }
        return 1U;
    }

    /* ---- 重触发 = 抢占 ---- */
    if (s_cur_act != DO_ACT_COUNT)
    {
        if (s_cur_act != act)
        {
            Bsp_Serial_Printf("# do: '%s' 被 '%s' 抢占\r\n",
                              s_act_table[s_cur_act].Name, d->Name);
        }
        if (App_Prog_IsRunning() != 0U)
        {
            App_Prog_Stop();
        }
    }

    s_cur_act   = act;
    s_cur_step  = 0U;
    s_step_done = 0U;
    s_en_wait   = 0U;
    s_arm_ms    = 0U;

    {
        char xs[12], ys[12];
        uint8_t has_step = ((d->Steps != NULL) && (d->Count != 0U)) ? 1U : 0U;

        if (has_arm != 0U)
        {
            App_Console_FmtF(xs, (int)sizeof(xs), d->arm_x, 0U);
            App_Console_FmtF(ys, (int)sizeof(ys), d->arm_y, 0U);
        }

        if ((has_arm != 0U) && (d->Arm_First != 0U))
        {
            /* 走位优先 */
            Bsp_Serial_Printf("# do: 开始 '%s' -> 先走位到 (%s, %s)%s\r\n",
                              d->Name, xs, ys, has_step ? "，再动舵机" : "");
            s_state = DO_ST_ARM_EN;
        }
        else if (has_step != 0U)
        {
            /* 舵机优先（或不走位）*/
            if (has_arm != 0U)
            {
                Bsp_Serial_Printf("# do: 开始 '%s' -> 先动舵机（%u 步），再走位到 (%s, %s)\r\n",
                                  d->Name, (unsigned)d->Count, xs, ys);
            }
            else
            {
                Bsp_Serial_Printf("# do: 开始 '%s'（%u 步舵机）\r\n",
                                  d->Name, (unsigned)d->Count);
            }
            s_state = DO_ST_STEP;
        }
        else
        {
            /* 只有走位 */
            Bsp_Serial_Printf("# do: 开始 '%s' -> 走位到 (%s, %s)\r\n", d->Name, xs, ys);
            s_state = DO_ST_ARM_EN;
        }
    }
    return 1U;
}

/* ================================================================== */
/* 推进                                                                */
/* ================================================================== */

static void do_finish(void)
{
    const Struct_Do_Act *d = &s_act_table[s_cur_act];

    if (d->Couple_After == 0U)
    {
        App_Wrist_Enable(0U);
        Bsp_Serial_Printf("# do: '%s' 完成 -> 腕关节补偿 **已关**\r\n", d->Name);
    }
    else if (d->Couple_After == 1U)
    {
        App_Wrist_Enable(1U);
        Bsp_Serial_Printf("# do: '%s' 完成 -> 腕关节补偿 **已开**\r\n", d->Name);
    }
    else
    {
        Bsp_Serial_Printf("# do: '%s' 完成\r\n", d->Name);
    }

    do_idle();
}

void App_Do_TaskLoop(void)
{
    const Struct_Do_Act *d;
    const Struct_Do_Step *st;

    if (s_cur_act == DO_ACT_COUNT)
    {
        return;   /* 空闲：零开销 */
    }

    d = &s_act_table[s_cur_act];

    switch (s_state)
    {
        case DO_ST_ARM_EN:
        {
            if (s_en_wait == 0U)
            {
                if (App_Motor_IsEnabled() == 0U)
                {
                    App_Motor_Enable(1U);
                    Bsp_Serial_Printf("# do: 自动使能电机\r\n");
                }
                s_en_wait = (uint16_t)(DO_EN_SETTLE_MS / DO_TICK_MS);
                break;
            }
            s_en_wait--;
            if (s_en_wait == 0U)
            {
                s_state = DO_ST_ARM_GO;
            }
            break;
        }

        case DO_ST_ARM_GO:
        {
            Struct_Prog_Pnt pt;
            pt.x = d->arm_x;
            pt.y = d->arm_y;

            if (App_Prog_RunPath(&pt, 1U) != 0U)
            {
                Bsp_Serial_Printf("# !! do: '%s' 走位启动失败（不可达？）\r\n", d->Name);
                do_idle();
                break;
            }
            s_arm_ms = 0U;
            s_state  = DO_ST_ARM_WAIT;
            break;
        }

        case DO_ST_ARM_WAIT:
        {
            if (App_Prog_IsRunning() != 0U)
            {
                s_arm_ms += DO_TICK_MS;
                if (s_arm_ms >= DO_ARM_TIMEOUT_MS)
                {
                    Bsp_Serial_Printf("# !! do: '%s' 走位 %ums 未完成 -> 中止\r\n",
                                      d->Name, (unsigned)DO_ARM_TIMEOUT_MS);
                    App_Prog_Stop();
                    do_idle();
                }
                break;
            }

            /* 区分"跑完"和"被中止"。只在电机确实还使能时才判失败 ——
             * 否则自动使能刚发出、C620 还没回 Status 的那几毫秒会误判。 */
            if ((App_Motor_IsEnabled() != 0U) && (App_Prog_LastOk() == 0U))
            {
                Bsp_Serial_Printf("# !! do: '%s' 走位中途失败\r\n", d->Name);
                do_idle();
                break;
            }

            /* 走位到位了：还要不要跑舵机？ */
            if ((d->Steps != NULL) && (d->Count != 0U) && (s_cur_step < d->Count))
            {
                Bsp_Serial_Printf("# do: '%s' 到位 -> 开始舵机动作\r\n", d->Name);
                s_state = DO_ST_STEP;
            }
            else
            {
                Bsp_Serial_Printf("# do: '%s' 到位（无后续舵机）\r\n", d->Name);
                s_state = DO_ST_COUPLE;
            }
            break;
        }

        case DO_ST_STEP:
        {
            if ((d->Steps == NULL) || (d->Count == 0U))
            {
                /* 没步骤：舵机优先模式下还要去走位 */
                if ((d->Arm_First == 0U) && (do_has_arm(d) != 0U) && (s_arm_ms == 0U))
                {
                    s_arm_ms = 1U;   /* 标记"走位还没做"，避免来回跳 */
                    s_state  = DO_ST_ARM_EN;
                }
                else
                {
                    s_state = DO_ST_COUPLE;
                }
                break;
            }

            if (s_step_done == 0U)
            {
                (void)do_apply_step(d, s_cur_step);
                s_step_tick = (uint32_t)osKernelGetTickCount();
                s_step_done = 1U;
                break;
            }

            st = &d->Steps[s_cur_step];

            /* ⚠ 无符号差值比较，天然处理 tick 回绕 */
            if ((uint32_t)((uint32_t)osKernelGetTickCount() - s_step_tick)
                < (uint32_t)st->Hold_Ms)
            {
                break;   /* 还在保持 */
            }

            s_cur_step++;
            if (s_cur_step >= d->Count)
            {
                /* ★ 舵机跑完了：如果这个动作是"舵机优先 + 还要走位"，
                 *   现在才去走位；否则直接收尾。 */
                if ((d->Arm_First == 0U) && (do_has_arm(d) != 0U))
                {
                    s_arm_ms = 0U;
                    s_state  = DO_ST_ARM_EN;
                }
                else
                {
                    s_state = DO_ST_COUPLE;
                }
                break;
            }

            (void)do_apply_step(d, s_cur_step);
            s_step_tick = (uint32_t)osKernelGetTickCount();
            s_step_done = 1U;
            break;
        }

        case DO_ST_COUPLE:
            do_finish();
            break;

        default:
            do_idle();
            break;
    }
}

uint8_t App_Do_Busy(void)
{
    return (s_cur_act != DO_ACT_COUNT) ? 1U : 0U;
}

uint8_t App_Do_WaitBusy(void)
{
    if (s_cur_act == DO_ACT_COUNT)
    {
        return 0U;
    }
    return (s_act_table[s_cur_act].Wait_Done != 0U) ? 1U : 0U;
}

void App_Do_Abort(void)
{
    if (s_cur_act != DO_ACT_COUNT)
    {
        Bsp_Serial_Printf("# do: '%s' 被取消\r\n", s_act_table[s_cur_act].Name);
    }
    if (App_Prog_IsRunning() != 0U)
    {
        App_Prog_Stop();
    }
    do_idle();
}

Enum_Do_Act App_Do_Current(void)
{
    return s_cur_act;
}

/* ================================================================== */
/* 查询 / 台架                                                         */
/* ================================================================== */

const char *App_Do_ActName(Enum_Do_Act act)
{
    if (do_act_ok(act) == 0U)
    {
        return "?";
    }
    return (s_act_table[act].Name != NULL) ? s_act_table[act].Name : "?";
}

uint8_t App_Do_ActConfigured(Enum_Do_Act act)
{
    if (do_act_ok(act) == 0U)
    {
        return 0U;
    }
    return ((s_act_table[act].Count != 0U) || (do_has_arm(&s_act_table[act]) != 0U))
           ? 1U : 0U;
}

uint8_t App_Do_StepCount(Enum_Do_Act act)
{
    if (do_act_ok(act) == 0U)
    {
        return 0U;
    }
    return s_act_table[act].Count;
}

uint8_t App_Do_GetStep(Enum_Do_Act act, uint8_t idx, Struct_Do_Step *out)
{
    if (do_act_ok(act) == 0U)
    {
        return 0U;
    }
    if ((idx >= s_act_table[act].Count) || (s_act_table[act].Steps == NULL))
    {
        return 0U;
    }
    if (out != NULL)
    {
        *out = s_act_table[act].Steps[idx];
    }
    return 1U;
}

void App_Do_List(void)
{
    static const char *cpl[3] = { "关", "开", "不动" };

    Bsp_Serial_Printf("--- 动作编排（app_do.c 的 s_act_table）---\r\n");
    Bsp_Serial_Printf("  当前: %s\r\n",
                      (s_cur_act == DO_ACT_COUNT) ? "空闲" : s_act_table[s_cur_act].Name);
    Bsp_Serial_Printf("  腕关节补偿: %s\r\n", App_Wrist_IsEnabled() ? "ON" : "OFF");
    Bsp_Serial_Printf("\r\n  名字       走位            舵机步数  等?  顺序      跑完补偿\r\n");

    for (uint8_t i = 0U; i < (uint8_t)DO_ACT_COUNT; i++)
    {
        const Struct_Do_Act *d = &s_act_table[i];
        char pos[32];

        if (do_has_arm(d) != 0U)
        {
            char xs[12], ys[12];
            App_Console_FmtF(xs, (int)sizeof(xs), d->arm_x, 0U);
            App_Console_FmtF(ys, (int)sizeof(ys), d->arm_y, 0U);
            (void)snprintf(pos, sizeof(pos), "(%s,%s)", xs, ys);
        }
        else
        {
            (void)snprintf(pos, sizeof(pos), "-");
        }

        Bsp_Serial_Printf("  %-9s  %-14s  %u        %s   %-8s  %s%s\r\n",
                          (d->Name != NULL) ? d->Name : "?", pos,
                          (unsigned)d->Count,
                          d->Wait_Done ? "是" : "否",
                          (d->Arm_First != 0U) ? "走位先" : "舵机先",
                          cpl[(d->Couple_After < 3U) ? d->Couple_After : 2U],
                          (s_cur_act == (Enum_Do_Act)i) ? "  **正在跑**" : "");
    }

    Bsp_Serial_Printf("\r\n  顺序由 Arm_First 决定: 走位先 = 走位->舵机 / 舵机先 = 舵机->走位\r\n");
    Bsp_Serial_Printf("  收尾: 按 Couple_After 开/关/不动腕关节补偿\r\n");
    Bsp_Serial_Printf("  用法: do <名字>    例: do cmd02   do boot\r\n");
    Bsp_Serial_Printf("  填表: App/App/app_do.c 的 s_act_table[] + 上面步骤数组\r\n");
    Bsp_Serial_Printf("  空动作(走位和步骤都没配) = 什么都不做、不阻塞流程\r\n");
}

uint8_t App_Do_RunByName(const char *name)
{
    if (name == NULL)
    {
        return 0U;
    }

    for (uint8_t i = 0U; i < (uint8_t)DO_ACT_COUNT; i++)
    {
        const char *n = s_act_table[i].Name;
        if ((n != NULL) && (strcmp(n, name) == 0))
        {
            return App_Do_Run((Enum_Do_Act)i);
        }
    }

    Bsp_Serial_Printf("# do: 不认识动作名 '%s'\r\n", name);
    return 0U;
}
