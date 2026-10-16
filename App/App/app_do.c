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
#include "dvc_m3508.h"   /* Dvc_M3508_Get */
#include "app_prog.h"
#include "app_params.h" /* g_params.servo_boot_deg：上电位唯一来源 */

#include "cmsis_os.h"

#include <stddef.h>          /* NULL */
#include <string.h>          /* strcmp */
#include <stdio.h>
#include <math.h>        /* fabsf */           /* snprintf */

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
 * ★ deg 列**仅供参考** —— 上电位唯一来源是 `g_params.servo_boot_deg`
 *   （App/Params/app_params.c）。`App_Do_BootDeg()` 直接读它，
 *   preload（`App_Params_ApplyServoPreload`）也读它，两者同源。
 *   ⚠️ 本表 deg 列的角度**必须与 `g_params.servo_boot_deg` 一致** ——
 *   **改上电角度请改 `g_params`**，不要改这里的 deg 列。
 *   本表只保留 **时序 ms**（boot 动作各步保持时间）。
 *
 * ⚠️ 后爪**上电是 54 度**，跟它的"松手位"（app_grip 的 130 度）**不是一回事**：
 *     上电 54 度  = 收得很紧的初始姿态
 *     松手 130 度 = 夹取动作完成后放开的姿态
 *   前爪两处一致（168 ≈ 松手位 168.5）。 */
static const Struct_Do_Step s_step_boot[] = {
    { 0U,            143.0f, 500U },   /* 腕关节（= 联动 bias）*/
    { DO_CH_REST_B,   54.0f, 300U },   /* 后爪：**上电 54 度**（≠ 松手位 130）*/
    { DO_CH_REST_F,    168.0f, 300U },   /* 前爪：≈ 松手位 168.5 */
};

/**
 * @brief 上电时该给某个舵机什么角度 —— 直接读 `g_params.servo_boot_deg`
 *        （App/Params/app_params.c）。
 *
 * ★ 为什么要这个函数：
 *   TIM1 启动那一刻的 compare 值决定舵机收到的**第一个脉冲**。
 *   如果预装载的值和 boot 动作的值不一致，舵机会先被拽到一个位置、
 *   224ms 后再被拉到另一个位置 —— **看起来就是"刚上电来回摆一下"**。
 *   （踩过：后爪预装载 130、boot 动作 54，差 76 度，摆得非常明显。）
 *
 *   ★ **上电角度的唯一来源是 `App/Params/app_params.c` 的
 *     `g_params.servo_boot_deg`** —— preload（`App_Params_ApplyServoPreload`）
 *     与本函数都读它同一份数据，物理上不可能不一致。
 *
 * @param ch  BSP 通道（0=CH1 腕关节 1=CH2 前爪 2=CH3 后爪）
 * @return 该通道上电角度（度）；ch 越界返回 -1
 */
float App_Do_BootDeg(uint8_t ch)
{
    if (ch >= BSP_SERVO_COUNT)
    {
        return -1.0f;
    }
    return g_params.servo_boot_deg[ch];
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
    { DO_CH_REST_F, 175.0f, 300U },       /* ④ 前爪：grip off */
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
    { 2U, 74.0f, 0U },   /* 后爪：保持收起位 */
    { 1U, 175.0f, 200U },   /* 前爪：grip off */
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
/* ★★ 红/蓝区两套动作表（2026-10-16）
 * ------------------------------------------------------------------
 * 红蓝真正要区分的是"**每次要跑到的坐标**"（如 cmd0300 / cmd04 / cmd08 / cmd09 的
 * `arm_x` / `arm_y`）⇒ 同一张表写两份，**要改哪一区就直接改那一份**：
 *     [0] = 红区（下面第一份）
 *     [1] = 蓝区（下面第二份，格式与红区完全一样）
 *
 * ★ 改法：**只动需要不同的字段**，通常就是 `arm_x` / `arm_y` 两个数；
 *   其余字段（名字、步骤指针、步数、各开关、`Run_Point`）必须与红区保持一致。
 * ★ `DO_NO_ARM` = 不走位；`DO_ARM_ZERO` = 两个关节角直接归零（复位用，不走逆解）。
 * ★ 区域由协议帧第 3 字节选择（0x00 红 / 0x10 蓝，见 app_params.h）；
 *   `s_act_table` 指向"当前区域那一行" ⇒ 下面所有 `s_act_table[...]` 用法自动
 *   跟随区域；切区后**下一次动作就走新坐标**（不需要重灌参数）。
 * ------------------------------------------------------------------
 * 字段顺序（见表头注释）：
 *   名字, 走位x, 走位y, 步骤, 步数, [Run_Point], 等?, 标零?, 走位先?, 补偿
 *   （`Run_Point` 只有委派 `prog run N` 的条目才有，必须是结构体最后一个字段）
 */
static const Struct_Do_Act s_act_table_all[2][DO_ACT_COUNT] = {

    /* ==================================================================
     * [0] 红区
     * ================================================================== */
    [0] = {
    /*                    名字         走位x       走位y      步骤             步数 等? 标零? 先走位? 补偿 */
    /* 0x00 校准机械臂（标零）：只把当前位置设为机械零点，不动执行器。
     * ★ Couple_After=0（**标零后关补偿**）：
     *   标零会把关节角归零，如果补偿还开着，腕关节会立刻按公式跳到
     *   另一个角度 —— 标完零末端会猛地动一下。 */
    [DO_ACT_CMD_00]    = { "cmd00",  DO_NO_ARM, DO_NO_ARM, NULL,0U,                      0U, 1U, 1U, 0U },
    /* 0x01 复位：★ **先取消补偿 -> 舵机归位 -> 机械臂折叠**
     *   Arm_First=0：舵机段先跑。
     *   Couple_After=2：收尾不动补偿 —— 它在**步骤第 1 步**就关掉了，
     *   这样机械臂折叠全程补偿都是关的。 */
    /* 0x01 复位：★ **两个关节角直接归零**（DO_ARM_ZERO）。
     *   不走逆解 -> 不依赖运动学标定，编码器零点变了也能回到折叠位。
     *   （以前写坐标 (135,152)，编码器零点一变就复不回去了。）*/
    [DO_ACT_CMD_01]    = { "cmd01",  DO_ARM_ZERO, 0.0f,    s_step_reset,     DO_STEPS(s_step_reset),  1U, 0U, 0U, 2U },
    /* 0x02 开始作业：★ **先立起来，再动夹爪，最后开补偿**
     *   Arm_First=1。机械臂先到位，夹爪再动作，避免半路碰到东西。 */
    [DO_ACT_CMD_02]    = { "cmd02",  270.0f,    400.0f,    s_step_stand,     DO_STEPS(s_step_stand),  1U, 0U, 1U, 1U },  /* vmove */
    /* 0x03 00 到位任务：先走位，到位后再动舵机 */
    [DO_ACT_CMD_03_00] = { "cmd0300",220.0f,    300.0f,    s_step_t3_arm,    DO_STEPS(s_step_t3_arm), 1U, 0U, 1U, 2U },  /* vmove */
    /* 0x03 01 舵机任务：不走位，Arm_First 无所谓 */
    [DO_ACT_CMD_03_01] = { "cmd0301",DO_NO_ARM, DO_NO_ARM, s_step_t3_servo,  DO_STEPS(s_step_t3_servo), 1U, 0U, 1U, 2U },
    /* 0x04 点位任务：先走位，到位后再动舵机
     *   Arm_First=1（默认，先走位）*/
    [DO_ACT_CMD_04]    = { "cmd04",  310.0f,    390.0f,    s_step_c04,       DO_STEPS(s_step_c04),    1U, 0U, 1U, 2U },  /* vmove */
    [DO_ACT_CMD_05]    = { "cmd05",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    [DO_ACT_CMD_06]    = { "cmd06",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    [DO_ACT_CMD_07]    = { "cmd07",  DO_NO_ARM, DO_NO_ARM, NULL,             0U,                      0U, 0U, 1U, 2U },
    /* 0x08 点位任务：先走位，到位后再动舵机
     *   ★ arm_x / arm_y 待你填（现在 DO_NO_ARM = 不走位，只跑舵机）
     *   填法例：把 DO_NO_ARM 换成 370.0f / 390.0f */
    [DO_ACT_CMD_08]    = { "cmd08",  340.0f, 370.0f, s_step_c08,       DO_STEPS(s_step_c08),    1U, 0U, 1U, 2U },  /* vmove */
    /* 0x08 01 抓取：**委派给 prog run 4**（立柱中点）
     *   路径数据只在 app_prog_data.c 一份，改一处两边同时生效。
     *   字段顺序：名字, 走位x, 走位y, 步骤, 步数, Run_Point, 等?, 标零?, 走位先?, 补偿 */
    [DO_ACT_CMD_08_01] = { "cmd0801", DO_NO_ARM, DO_NO_ARM, NULL, 0U, 1U, 0U, 1U, 2U, 5U },
    /* 0x09 点位任务：先走位，到位后再动舵机
     *   ★ arm_x / arm_y 待你填（现在 DO_NO_ARM = 不走位，只跑舵机）
     *   填法例：把 DO_NO_ARM 换成 280.0f / 380.0f */
    [DO_ACT_CMD_09]    = { "cmd09",  240.0f, 370.0f, s_step_c09,       DO_STEPS(s_step_c09),    1U, 0U, 1U, 2U },  /* vmove */
    /* 0x09 01 抓取：**委派给 prog run 5**（立柱环绕点）
     *   那个点里有 `ACT_TAP` 拍打动作。 */
    [DO_ACT_CMD_09_01] = { "cmd0901", DO_NO_ARM, DO_NO_ARM, NULL, 0U, 1U, 0U, 1U, 2U, 6U },
    /* 上电：只摆舵机，不动机械臂 */
    [DO_ACT_BOOT]      = { "boot",   DO_NO_ARM, DO_NO_ARM, s_step_boot,      DO_STEPS(s_step_boot),   0U, 0U, 1U, 2U },
    },

    /* ==================================================================
     * [1] 蓝区  ★★ **要区分红蓝就改这里** ★★
     * ------------------------------------------------------------------
     * 字段顺序与红区**完全一致**；下面当前值 = 红区值（还没区分）。
     * 需要区分时：**只改带 `★` 那几行的 `arm_x` / `arm_y` 两个数**，
     * 其余字段原样别动（改了会让步骤/开关错位）。
     * ================================================================== */
    [1] = {
        [DO_ACT_CMD_00]    = { "cmd00",  DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      0U, 1U, 1U, 0U },
        [DO_ACT_CMD_01]    = { "cmd01",  DO_ARM_ZERO, 0.0f,      s_step_reset,    DO_STEPS(s_step_reset),  1U, 0U, 0U, 2U },
        [DO_ACT_CMD_02]    = { "cmd02",  270.0f,      400.0f,    s_step_stand,    DO_STEPS(s_step_stand),  1U, 0U, 1U, 1U },  /* ★ 立起位坐标 */
        [DO_ACT_CMD_03_00] = { "cmd0300",220.0f,      300.0f,    s_step_t3_arm,   DO_STEPS(s_step_t3_arm), 1U, 0U, 1U, 2U },  /* ★ 0x03 00 走位坐标 */
        [DO_ACT_CMD_03_01] = { "cmd0301",DO_NO_ARM,   DO_NO_ARM, s_step_t3_servo, DO_STEPS(s_step_t3_servo), 1U, 0U, 1U, 2U },
        [DO_ACT_CMD_04]    = { "cmd04",  310.0f,      390.0f,    s_step_c04,      DO_STEPS(s_step_c04),    1U, 0U, 1U, 2U },  /* ★ 0x04 走位坐标 */
        [DO_ACT_CMD_05]    = { "cmd05",  DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      0U, 0U, 1U, 2U },
        [DO_ACT_CMD_06]    = { "cmd06",  DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      0U, 0U, 1U, 2U },
        [DO_ACT_CMD_07]    = { "cmd07",  DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      0U, 0U, 1U, 2U },
        [DO_ACT_CMD_08]    = { "cmd08",  340.0f,      370.0f,    s_step_c08,      DO_STEPS(s_step_c08),    1U, 0U, 1U, 2U },  /* ★ 0x08 走位坐标 */
        [DO_ACT_CMD_08_01] = { "cmd0801",DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      1U, 0U, 1U, 2U, 5U },  /* 委派 prog run 4 */
        [DO_ACT_CMD_09]    = { "cmd09",  240.0f,      370.0f,    s_step_c09,      DO_STEPS(s_step_c09),    1U, 0U, 1U, 2U },  /* ★ 0x09 走位坐标 */
        [DO_ACT_CMD_09_01] = { "cmd0901",DO_NO_ARM,   DO_NO_ARM, NULL,            0U,                      1U, 0U, 1U, 2U, 6U },  /* 委派 prog run 5 */
        [DO_ACT_BOOT]      = { "boot",   DO_NO_ARM,   DO_NO_ARM, s_step_boot,     DO_STEPS(s_step_boot),   0U, 0U, 1U, 2U },
    },
};

/* ★ 当前区域那一行（0 = 红、1 = 蓝）；既有 `s_act_table[...]` 用法自动跟随区域。 */
#define s_act_table (s_act_table_all[g_app_zone])

/* ================================================================== */
/* 运行状态                                                            */
/* ================================================================== */

typedef enum
{
    DO_ST_IDLE = 0,
    DO_ST_ARM_EN,     /* 使能电机 + 等 C620 反馈 */
    DO_ST_ARM_GO,     /* 启动走位 */
    DO_ST_ARM_WAIT,   /* 等机械臂到位 */
    DO_ST_ZERO_SH,    /* 复位阶段一：**限速把大臂归零** */
    DO_ST_ZERO_EL,    /* 复位阶段二：**限速把小臂归零** */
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

/** 诊断：App_Do_Run 被调用的次数。 */
static uint32_t      s_run_calls = 0U;

/** 归零限速用：**当前下发的目标角**（不是实际角）。
 *  每拖一拍就往 0 挪一小步，避免一次性下发 0 导致全速冲。 */
static float         s_ramp[2]   = { 0.0f, 0.0f };

/**
 * ★ **本次动作的"走位阶段已经做过"锁存标志**。
 *
 * 踩过的坑：`DO_ST_STEP` 里判断"舵机优先 + 还要走位"时
 * 只看 `Arm_First == 0 && do_has_arm()`，**从不检查走位做过没有** ——
 * 于是每次进 STEP 都又回 `ARM_EN`，形成**死循环**：
 *     STEP -> ARM_EN -> ARM_GO -> ZERO_SH -> ZERO_EL -> STEP -> ARM_EN -> ...
 * 实测现象：一直刷"归零 -> 大臂已归零 -> 归零完成"，复位永远跑不完。
 *
 * 有了它：走位只会做**一次**，做完就去 COUPLE 收尾。
 */
static uint8_t       s_arm_done = 0U;

/** 1 = 本次动作委派给了 prog（完成判定要看 prog）。 */
static uint8_t       s_delegated = 0U;

/** ★ **到位结果**：1 = 本次动作已确认到位完成；0 = 未完成 / 超时 / 被抢占 / 被取消。
 *
 *  用途：协议层（app_comm）在**发完成回执（DONE）之前**用它核实到位 ——
 *        只看"不忙了"是不够的：走位超时中止后同样不忙，但那不叫到位。
 *
 *  生命周期：动作启动时清 0（见 App_Do_Run 里设 s_cur_act 处）；
 *            正常走完 do_finish() 时置 1（委派型取 App_Prog_LastOk()）；
 *            所有失败分支**不动它**，因此保持 0。
 */
static uint8_t       s_last_ok   = 0U;

/** ★ **走位/归零的重跑次数**：未到位时"重新跑到目标位置"用掉了几次。
 *  动作启动时清 0；每次重跑 +1；上限 = g_params.pos_retry_max。
 *  次数用完仍不到位 -> 判失败（s_last_ok 保持 0 -> 回执前核实不过）。 */
static uint8_t       s_arm_retry = 0U;

/** 诊断：状态名字。 */
static const char *do_state_name(Enum_Do_State st)
{
    static const char *n[] = { "IDLE", "ARM_EN", "ARM_GO", "ARM_WAIT",
                               "ZERO_SH", "ZERO_EL", "STEP", "COUPLE" };
    return ((uint32_t)st < 8U) ? n[st] : "?";
}

/** 诊断：记录状态变化并打印。 */
static void do_set_state(Enum_Do_State next)
{
    if (next != s_state)
    {
        Bsp_Serial_Printf("# do: [%s] -> [%s]\r\n",
                          do_state_name(s_state), do_state_name(next));
        s_state = next;
    }
}

#define DO_EN_SETTLE_MS     200U      /* 使能后等 C620 反馈 */
#define DO_ARM_TIMEOUT_MS   20000U    /* 走位超时 */
#define DO_TICK_MS          10U       /* 调用周期 */

/** 归零到位容差（rad）。比死区（小臂 0.052）略大，
 *
 *  否则死区冻结时永远进不了容差。 */
#define DO_ZERO_TOL_RAD     0.070f

/** 归零限速（rad/s）。
 *
 * ★ 为什么要限：
 *   `App_Motor_PosStart()` **没有速度限制** ——
 *   目标离当前很远时，角度环 PID 会输出很大的目标角速度，
 *   电机全速冲过去，**小臂会冲过软限位**（实测踩过）。
 *
 *   做法：不直接把目标设成 0，而是**每拍把目标向 0 靠一小步**。
 *   误差始终很小 -> PID 不会饱和 -> 平稳慢速走。
 *
 *   0.35 rad/s 约 20 度/s：大臂 1.25 rad 约 3.6s，小臂 1.2 rad 约 3.4s。 */
#define DO_ZERO_RATE_RAD_S  0.5f

/* ================================================================== */
/* 内部工具                                                            */
/* ================================================================== */

static uint8_t do_act_ok(Enum_Do_Act act)
{
    return ((uint32_t)act < (uint32_t)DO_ACT_COUNT) ? 1U : 0U;
}

static uint8_t do_has_arm(const Struct_Do_Act *d)
{
    /* ★ DO_ARM_ZERO 也算"要走位"（走法是直接归零，不是坐标）*/
    if (d->arm_x == DO_ARM_ZERO)
    {
        return 1U;
    }
    return (d->arm_x > (DO_NO_ARM + 1.0f)) ? 1U : 0U;
}

/** 这个动作是不是"关节角直接归零"。 */
/** 读某关节的**实际角度**（rad）。 */
static float s_joint_angle(Enum_App_Joint joint)
{
    Struct_Dvc_M3508 *m = Dvc_M3508_Get((uint8_t)joint);
    return (m != NULL) ? m->Now_Angle : 0.0f;
}

static uint8_t do_is_arm_zero(const Struct_Do_Act *d)
{
    return (d->arm_x == DO_ARM_ZERO) ? 1U : 0U;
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
    if (st->Ch == DO_CH_LOOSE)
    {
        /* 两个爪一起到松开位（app_grip 的 loose_deg）*/
        App_Grip_DoLoose();
        Bsp_Serial_Printf("# do: '%s' 第 %u 步 -> 夹爪松开"
                          "（前爪 %.1f度 / 后爪 %.1f度）\r\n",
                          def->Name, (unsigned)(idx + 1U),
                          (double)App_Grip_LooseDeg(0U),
                          (double)App_Grip_LooseDeg(1U));
        return 1U;
    }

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

/**
 * @brief 把某关节的目标角**每拍向 0 靠一小步**（限速）。
 *
 * ★ 关键：不直接 `PosStart(0)`（会全速冲），
 *   而是把目标当前值往 0 挪 `max_step`，再下发。
 *   误差始终≤ max_step，PID 不会全速输出。
 *
 * @return 1 = 已经在 0 上（到位）；0 = 还在挪
 */
static uint8_t do_ramp_to_zero(Enum_App_Joint joint, float max_step)
{
    float cur = s_ramp[joint];

    if (cur > max_step)       { cur -= max_step; }
    else if (cur < -max_step) { cur += max_step; }
    else                      { cur = 0.0f; }

    s_ramp[joint] = cur;
    App_Motor_PosStart(joint, cur);

    return (cur == 0.0f) ? 1U : 0U;
}

/**
 * @brief 子命令 -> 另一个动作槽位。
 *
 * ★ 为什么要它：一条命令可以有多个子命令，
 *   每个子命令是一个**独立的动作槽位**（可以有自己的走位/步骤）。
 *
 *   `0x08 00` -> DO_ACT_CMD_08     （走位 + 舵机）
 *   `0x08 01` -> DO_ACT_CMD_08_01  （抓取 = prog run 4）
 *
 * @return 对应槽位；没有子命令则返回 DO_ACT_COUNT
 */
static Enum_Do_Act do_act_for_sub(Enum_Do_Act act, uint8_t sub)
{
    if ((act == DO_ACT_CMD_08) && (sub == 0x01U))
    {
        return DO_ACT_CMD_08_01;
    }
    if ((act == DO_ACT_CMD_09) && (sub == 0x01U))
    {
        return DO_ACT_CMD_09_01;
    }
    return DO_ACT_COUNT;
}

static void do_idle(void)
{
    s_cur_act   = DO_ACT_COUNT;
    s_state     = DO_ST_IDLE;
    s_cur_step  = 0U;
    s_step_done = 0U;
    s_en_wait   = 0U;
    s_arm_ms    = 0U;
    s_arm_done  = 0U;
    s_delegated = 0U;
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

uint8_t App_Do_Run(Enum_Do_Act act, uint8_t sub)
{
    const Struct_Do_Act *d;
    uint8_t has_arm;

    /* ★ 上电诊断：记录本函数被调用了多少次。
     *   如果这个数字一直涨，说明**有人在反复调用**，
     *   而不是执行器自己重启。 */
    s_run_calls++;
    Bsp_Serial_Printf("# do: App_Do_Run(第 %u 次调用) act=%u sub=%u\r\n",
                      (unsigned)s_run_calls, (unsigned)act, (unsigned)sub);

    /* ★ 两级命令：某些动作有子命令（0x08 00 / 0x08 01）。
     *   子命令对应另一个槽位时，换过去。 */
    {
        Enum_Do_Act alt = do_act_for_sub(act, sub);
        if (alt != DO_ACT_COUNT)
        {
            act = alt;
        }
    }

    if (do_act_ok(act) == 0U)
    {
        Bsp_Serial_Printf("# !! do: 槽位 %u 非法（0~%u）\r\n",
                          (unsigned)act, (unsigned)(DO_ACT_COUNT - 1U));
        return 0U;
    }

    d       = &s_act_table[act];
    has_arm = do_has_arm(d);

    /* ---- ★ 委派给 prog run <n> ----
     *   这个动作的流程就是某个点位的完整闭环时，
     *   直接交给 app_prog 跑 —— 路径数据只保留一份。 */
    if (d->Run_Point != DO_NO_POINT)
    {
        if (App_Prog_IsRunning() != 0U)
        {
            Bsp_Serial_Printf("# do: '%s' 机械臂正忙，拒绝\r\n", d->Name);
            return 0U;
        }

        if (App_Motor_IsEnabled() == 0U)
        {
            App_Motor_Enable(1U);
        }

        if (App_Prog_Run((uint8_t)(d->Run_Point - 1U)) != 0U)
        {
            Bsp_Serial_Printf("# !! do: '%s' prog run %u 启动失败\r\n",
                              d->Name, (unsigned)d->Run_Point);
            return 0U;
        }

        Bsp_Serial_Printf("# do: '%s' 委派给 prog run %u（%s）\r\n",
                          d->Name, (unsigned)d->Run_Point,
                          App_Prog_PointName((uint8_t)(d->Run_Point - 1U)));
        s_delegated = 1U;
        return 1U;
    }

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

    /* ---- 重触发处理 ---- */
    if (s_cur_act != DO_ACT_COUNT)
    {
        if (s_cur_act == act)
        {
            /* ★ **同一个动作正在跑 -> 忽略本次重触发，不要重启！**
             *
             * 踩过的坑：香橙派把同一帧重发（或调试台重复注入），
             * 每次都会把序列**从头再来** —— 复位就永远跑不完，
             * 串口一直刷"归零 -> 大臂已归零 -> 归零完成"。
             *
             * ⚠️ 重传屏蔽（500ms 窗口）挡不住间隔 >500ms 的重发，
             *   所以必须在**这一层**做幂等。
             *
             * 想强行重跑：先 `do stop`（或等它跑完）再发。 */
            Bsp_Serial_Printf("# do: '%s' 正在跑，忽略本次重触发（不重启）\r\n",
                              d->Name);
            return 1U;   /* 返回"已受理"，上层不会当失败 */
        }

        Bsp_Serial_Printf("# do: '%s' 被 '%s' 抢占\r\n",
                          s_act_table[s_cur_act].Name, d->Name);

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
    s_arm_done  = 0U;   /* ★ 新动作：走位还没做 */
    s_last_ok   = 0U;   /* ★ 新动作：还没确认到位（成功才置 1） */
    s_arm_retry = 0U;   /* ★ 新动作：重跑次数从 0 起 */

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
            do_set_state(DO_ST_ARM_EN);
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
            do_set_state(DO_ST_STEP);
        }
        else
        {
            /* 只有走位 */
            Bsp_Serial_Printf("# do: 开始 '%s' -> 走位到 (%s, %s)\r\n", d->Name, xs, ys);
            do_set_state(DO_ST_ARM_EN);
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

    /* ★★ 到位确认：能走到这里说明本次动作的每一步都过了到位判据 ——
     *   走位/归零用 App_Motor_GetPosError() 比容差（归零 DO_ZERO_TOL_RAD），
     *   舵机步骤按每步的保持时间跑完（舵机无位置反馈，只能按时间推断）。
     *   委派型（Run_Point）的到位与否以 app_prog 的结果为准。 */
    s_last_ok = (s_delegated != 0U) ? App_Prog_LastOk() : 1U;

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
                do_set_state(DO_ST_ARM_GO);
            }
            break;
        }

        case DO_ST_ARM_GO:
        {
            /* ★ 复位：**两个关节角直接归零**，不走逆解。
             *   不依赖运动学标定，编码器零点/偏角怎么变都能回到折叠位。 */
            if (do_is_arm_zero(d) != 0U)
            {
                /* ★ 归零：**从当前实际角开始挪**，不直接下发 0。
                 *   顺序：**先大臂 -> 再小臂**（小臂先动会和台面/自身干涉）。 */
                s_ramp[APP_JOINT_SHOULDER] = s_joint_angle(APP_JOINT_SHOULDER);
                s_ramp[APP_JOINT_ELBOW]    = s_joint_angle(APP_JOINT_ELBOW);

                {
                    /* ⚠️ 不能用 %.2f —— nano.specs 砍掉了 %f，会打成空白 */
                    char rs[12];
                    App_Console_FmtF(rs, (int)sizeof(rs), DO_ZERO_RATE_RAD_S, 2U);
                    Bsp_Serial_Printf("# do: '%s' 归零：**先大臂 -> 再小臂**，"
                                      "限速 %s rad/s\r\n", d->Name, rs);
                }
                s_arm_ms = 0U;
                do_set_state(DO_ST_ZERO_SH);
                break;
            }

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
            }
            s_arm_ms = 0U;
            do_set_state(DO_ST_ARM_WAIT);
            break;
        }

        case DO_ST_ARM_WAIT:
        {
            if (App_Prog_IsRunning() != 0U)
            {
                s_arm_ms += DO_TICK_MS;
                if (s_arm_ms >= DO_ARM_TIMEOUT_MS)
                {
                    /* ★★ 超时还没到位 -> **重新跑到这个位置**：
                     *    重发同一目标坐标（App_Prog_RunPath）。
                     *    次数上限 g_params.pos_retry_max；用完才中止。 */
                    if (s_arm_retry < g_params.pos_retry_max)
                    {
                        Struct_Prog_Pnt pt2;
                        pt2.x = d->arm_x;
                        pt2.y = d->arm_y;
                        s_arm_retry++;
                        Bsp_Serial_Printf("# do: '%s' 走位 %ums 未到位 -> "
                                          "第 %u 次重跑到该点\r\n",
                                          d->Name, (unsigned)DO_ARM_TIMEOUT_MS,
                                          (unsigned)s_arm_retry);
                        App_Prog_Stop();          /* 先清掉旧任务 */
                        if (App_Prog_RunPath(&pt2, 1U) != 0U)
                        {
                            Bsp_Serial_Printf("# !! do: '%s' 重跑启动失败（不可达？）\r\n",
                                              d->Name);
                            do_idle();
                        }
                        else
                        {
                            s_arm_ms = 0U;        /* 重新计时 */
                        }
                    }
                    else
                    {
                        Bsp_Serial_Printf("# !! do: '%s' 走位 %ums 未完成 -> 中止\r\n",
                                          d->Name, (unsigned)DO_ARM_TIMEOUT_MS);
                        App_Prog_Stop();
                        do_idle();
                    }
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
                s_arm_done = 1U;   /* ★ 走位已完成 */
                do_set_state(DO_ST_STEP);
            }
            else
            {
                Bsp_Serial_Printf("# do: '%s' 到位（无后续舵机）\r\n", d->Name);
                do_set_state(DO_ST_COUPLE);
            }
            break;
        }

        /* ---- 复位阶段一：限速把**大臂**归零 ---- */
        case DO_ST_ZERO_SH:
        {
            uint8_t done = do_ramp_to_zero(APP_JOINT_SHOULDER,
                                           DO_ZERO_RATE_RAD_S * (DO_TICK_MS / 1000.0f));

            s_arm_ms += DO_TICK_MS;

            /* 限速挪完 + 实际误差也进容差 -> 进下一步 */
            if ((done != 0U) &&
                (fabsf(App_Motor_GetPosError(APP_JOINT_SHOULDER)) < DO_ZERO_TOL_RAD))
            {
                Bsp_Serial_Printf("# do: '%s' 大臂已归零 -> 开始小臂\r\n", d->Name);
                s_arm_ms = 0U;
                do_set_state(DO_ST_ZERO_EL);
                break;
            }

            if (s_arm_ms >= DO_ARM_TIMEOUT_MS)
            {
                char a[16];
                App_Console_FmtF(a, (int)sizeof(a),
                                 App_Motor_GetPosError(APP_JOINT_SHOULDER), 4U);

                /* ★ 大臂没归到位 -> **从当前实际角重新往 0 跑**（重跑），
                 *   上限 g_params.pos_retry_max；用完才判失败。 */
                if (s_arm_retry < g_params.pos_retry_max)
                {
                    s_arm_retry++;
                    s_ramp[APP_JOINT_SHOULDER] = s_joint_angle(APP_JOINT_SHOULDER);
                    s_ramp[APP_JOINT_ELBOW]    = s_joint_angle(APP_JOINT_ELBOW);
                    s_arm_ms = 0U;
                    Bsp_Serial_Printf("# do: '%s' 大臂归零未到位（残差 %s rad）"
                                      "-> 第 %u 次重跑\r\n", d->Name, a,
                                      (unsigned)s_arm_retry);
                    break;
                }

                Bsp_Serial_Printf("# !! do: '%s' 大臂归零 %ums 未完成"
                                  "（残差 %s rad）\r\n",
                                  d->Name, (unsigned)DO_ARM_TIMEOUT_MS, a);
                do_idle();
            }
            break;
        }

        /* ---- 复位阶段二：限速把**小臂**归零 ---- */
        case DO_ST_ZERO_EL:
        {
            uint8_t done = do_ramp_to_zero(APP_JOINT_ELBOW,
                                           DO_ZERO_RATE_RAD_S * (DO_TICK_MS / 1000.0f));

            s_arm_ms += DO_TICK_MS;

            if ((done != 0U) &&
                (fabsf(App_Motor_GetPosError(APP_JOINT_ELBOW)) < DO_ZERO_TOL_RAD))
            {
                char a0[16], a1s[16];
                App_Console_FmtF(a0,  (int)sizeof(a0),
                                 App_Motor_GetPosError(APP_JOINT_SHOULDER), 4U);
                App_Console_FmtF(a1s, (int)sizeof(a1s),
                                 App_Motor_GetPosError(APP_JOINT_ELBOW), 4U);
                Bsp_Serial_Printf("# do: '%s' 归零完成"
                                  "（残差 %s / %s rad）\r\n", d->Name, a0, a1s);
                s_arm_done = 1U;   /* ★ 走位（归零）已完成 */
                do_set_state(DO_ST_STEP);
                break;
            }

            if (s_arm_ms >= DO_ARM_TIMEOUT_MS)
            {
                char a[16];
                App_Console_FmtF(a, (int)sizeof(a),
                                 App_Motor_GetPosError(APP_JOINT_ELBOW), 4U);

                /* ★ 小臂没归到位 -> **从当前实际角重新往 0 跑**（重跑），
                 *   上限 g_params.pos_retry_max；用完才判失败。 */
                if (s_arm_retry < g_params.pos_retry_max)
                {
                    s_arm_retry++;
                    s_ramp[APP_JOINT_SHOULDER] = s_joint_angle(APP_JOINT_SHOULDER);
                    s_ramp[APP_JOINT_ELBOW]    = s_joint_angle(APP_JOINT_ELBOW);
                    s_arm_ms = 0U;
                    Bsp_Serial_Printf("# do: '%s' 小臂归零未到位（残差 %s rad）"
                                      "-> 第 %u 次重跑\r\n", d->Name, a,
                                      (unsigned)s_arm_retry);
                    break;
                }

                Bsp_Serial_Printf("# !! do: '%s' 小臂归零 %ums 未完成"
                                  "（残差 %s rad）\r\n",
                                  d->Name, (unsigned)DO_ARM_TIMEOUT_MS, a);
                do_idle();
            }
            break;
        }

        case DO_ST_STEP:
        {
            if ((d->Steps == NULL) || (d->Count == 0U))
            {
                /* 没步骤：舵机优先模式下还要去走位 */
                if ((d->Arm_First == 0U) && (do_has_arm(d) != 0U) && (s_arm_done == 0U))
                {
                    do_set_state(DO_ST_ARM_EN);
                }
                else
                {
                    do_set_state(DO_ST_COUPLE);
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
                 *   现在才去走位；否则直接收尾。
                 *
                 * ⚠️ **必须加 `s_arm_done == 0U`**！
                 *   不然每次进 STEP 都回 ARM_EN -> 死循环。（见 s_arm_done 的注释）*/
                if ((d->Arm_First == 0U) && (do_has_arm(d) != 0U) && (s_arm_done == 0U))
                {
                    do_set_state(DO_ST_ARM_EN);
                }
                else
                {
                    do_set_state(DO_ST_COUPLE);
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
    /* 委派给 prog 的动作，"忙"由 prog 决定 */
    if ((s_cur_act != DO_ACT_COUNT) && (s_delegated != 0U))
    {
        return App_Prog_IsRunning();
    }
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

/* ==================================================================
 * 对外：本次动作是否**确认到位完成**
 * ------------------------------------------------------------------
 * @return 1 = 到位完成；0 = 未完成 / 走位超时 / 归零超时 / 被抢占 / 被取消
 *
 * ★ 协议层用它决定"回 OK 还是回 ERR_EXEC"：
 *   未到位就不许发 OK（OK 的语义已从"已受理"改成"已到位"）。
 * ================================================================== */
uint8_t App_Do_LastOk(void)
{
    return s_last_ok;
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

uint8_t App_Do_DelegatesToProg(Enum_Do_Act act)
{
    if (do_act_ok(act) == 0U)
    {
        return 0U;
    }
    return (s_act_table[act].Run_Point != DO_NO_POINT) ? 1U : 0U;
}

uint8_t App_Do_RunSimple(Enum_Do_Act act)
{
    return App_Do_Run(act, 0x00U);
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
            return App_Do_Run((Enum_Do_Act)i, 0x00U);
        }
    }

    Bsp_Serial_Printf("# do: 不认识动作名 '%s'\r\n", name);
    return 0U;
}
