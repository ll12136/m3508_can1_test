/**
 * @file    app_comm_data.c
 * @brief   香橙派指令表 —— **协议层只需要知道"哪条命令干什么"**。
 *
 * ★ 舵机动作和机械臂走位**已经全部搬到 `app_do.c`** ——
 *   那个文件是唯一的"动作表"（走位坐标 + 舵机步骤 + 补偿开关）。
 *   这里只剩：命令字节 -> 动作类型 的映射。
 *
 *   好处：协议层不再持有任何机械动作的细节，改动作不用碰协议。
 */

#include "app_comm_data.h"

#include "bsp_serial.h"
#include "app_prog.h"
#include "app_grip.h"
#include "app_do.h"      /* App_Do_BootDeg */   /* App_Grip_RestDeg */        /* App_Prog_PointName */

#include <stddef.h>          /* NULL */

/* ==================================================================
 * 上电初始角度
 * ================================================================== */
float App_Comm_BootDeg(uint8_t ch)
{
    /* ★ 直接读 app_do 的 s_step_boot[] ——
     *   "上电角度"只有**一处定义**，
     *   预装载和 boot 动作物理上不可能不一致。
     *
     *   ⚠️ 踩过的坑：以前这里用独立的 SERVO_BOOT_DEG_* 宏，
     *     后爪写 54、而 boot 动作跑 130 —— 差 76 度，
     *     上电先到 54 再被拉到 130，看起来就是来回摆。 */
    float deg = App_Do_BootDeg(ch);
    return (deg >= 0.0f) ? deg : 135.0f;   /* 不在表里 -> 中位 */
}

/* ==================================================================
 * ★★★ 指令表 ★★★
 * ------------------------------------------------------------------
 * cmd_id  = 帧的第 2 字节
 * action  = Enum_Comm_Action
 * param   = COMM_ACT_ACTION 时是**子命令**；COMM_ACT_RUN_POINT 时是**点位下标**
 * need_resp = 1 表示跑完主动回一帧 DONE
 *
 * 命令 -> 具体动作的映射在 app_do.c 的 s_act_table[]，
 * 那里才是"改动作"的地方。
 * ================================================================== */
static const Struct_Comm_Cmd s_cmds[] = {
    /* cmd_id  action             param  need_resp */
    /* ---- 0x00：校准机械臂（标零 = 当前位置设为机械零点）---- */
    {0x00U, COMM_ACT_ACTION, 0U, 1U},

    /* ---- 0x01：复位（走位到折叠位 + 舵机归位 + 关补偿）---- */
    {0x01U, COMM_ACT_ACTION, 0U, 1U},

    /* ---- 0x02：开始作业（走位到立起位 + 夹爪 grip off + 开补偿）---- */
    {0x02U, COMM_ACT_ACTION, 0U, 1U},

    /* ---- 0x03：**两级命令**，param = 子命令 ----
     *   0x03 00 -> 到位任务（机械臂 + 舵机）
     *   0x03 01 -> 舵机任务（只动舵机）
     *
     * ⚠️ param 对 0x03 是**子命令**，不是点位下标。 */
    {0x03U, COMM_ACT_ACTION, 0x00U, 1U},

    /* ---- 0x04 ~ 0x08：点位任务（★ 待填）----
     * 两种做法，选一种：
     *   ① 走 app_do（和 0x03 一样）：改成 COMM_ACT_ACTION，
     *      动作在 app_do.c 的 s_act_table[] 里填（cmd04 / cmd05 ...）
     *      —— 走位坐标 + 舵机步骤都在那一张表里
     *   ② 走抓取点位：改成 { 0x0NU, COMM_ACT_RUN_POINT, <点位下标 0~5>, 1U }
     *      数据在 app_prog_data.c 的 s_legs[]，
     *      —— 那是**完整的"去程/回程 + 夹取/松手"闭环**
     *
     * ⚠️ 抓取前必须先发 0x02（否则腕关节没补偿，末端姿态是错的）。 */
    {0x04U, COMM_ACT_ACTION, 0x00U, 1U}, /* ★ 已接 app_do 的 cmd04 */
    /* ---- 0x05：**复用 `prog run 1` 的执行逻辑** ----
     * param = 点位下标（这里 1 -> B 点 -> app_prog_data.c 的 s_legs[1]）
     *
     * 这条路走的是**完整闭环**：
     *   去程 -> 夹取 -> 回程 -> 松手（都在 s_legs[1] 里定义）
     *
     * 改路径就去改 app_prog_data.c 的 B 点。
     * 想换其它点位，把这个 1U 改成 0~5（0=A 1=B ... 5=F）。 */
    {0x05U, COMM_ACT_RUN_POINT, 1U, 1U}, /* ★ = prog run 1（B 点）*/
    {0x06U, COMM_ACT_RUN_POINT, 2U, 1U}, /* ★ = prog run 2（C 点）*/
    {0x07U, COMM_ACT_RUN_POINT, 3U, 1U}, /* ★ = prog run 3（D 点）*/
    {0x08U, COMM_ACT_ACTION,      0x00U, 1U},   /* ★ 已接 app_do 的 cmd08（走位 + 舵机）*/
    /* 0x09 也是两级命令：
     *   0x09 00 -> cmd09（走位 + 舵机）
     *   0x09 01 -> cmd0901（抓取 = prog run 5　立柱环绕点）*/
    {0x09U, COMM_ACT_ACTION, 0x00U, 1U}, /* ★ 已接 app_do 的 cmd09（走位 + 舵机）*/

    /* ★★ 0x0A / 0x0B / 0x0C 夹爪就地动作（**不移动机械臂**）——
     *   视觉跟到位后由上位机发 0x0A 抓球；松手/放球发 0x0B/0x0C */
    {0x0AU, COMM_ACT_GRIP,       0U, 1U},   /* 夹取（闭合） */
    {0x0BU, COMM_ACT_OPEN,       0U, 1U},   /* 松手（张开） */
    {0x0CU, COMM_ACT_OPEN_LOOSE, 0U, 1U},   /* 松开位（更开） */
    /* ★ 0x0D 电机使能：A1 = 1 开 / 0 关。视觉流程可由上位机自行控制起停
     *   （开 = 电机上电保持；关 = 失能，小臂会因重力下沉 ⇒ 只在确实要停时发 0）*/
    {0x0DU, COMM_ACT_MOTOR_EN,   0U, 1U},

    /* ★ 0x20 视觉跟随目标（每帧给增量，高频流）：
     *   帧 = AA 20 ZONE dx dy 55，dx/dy 是 **int8 增量（mm，±127）**
     *   need_resp = 0：不回帧，省带宽（香橙派按 30~50Hz 发）*/
    {0x20U, COMM_ACT_TRACK,    0U, 0U},
    /* ★ 0x21 跟随开关：SUB(帧第4字节) = 0 关 / 1 开（开成功回 OK，失败回 ERR_EXEC）*/
    {0x21U, COMM_ACT_TRACK_EN, 0U, 1U},
    /* ★★ 方案 A：绝对坐标（推荐）——两帧连发，SUB=低字节、A3=高字节（小端 int16 mm）
     *   AA 22 ZONE xL xH 55   （X）
     *   AA 23 ZONE yL yH 55   （Y）
     *   机械臂侧只在两帧于 20ms 内到齐时才更新目标（成对生效），丢帧/错序不会斜走。
     *   need_resp=0：不回帧，省带宽（视觉流 30~50Hz）*/
    {0x22U, COMM_ACT_TRACK_X,  0U, 0U},
    {0x23U, COMM_ACT_TRACK_Y,  0U, 0U},

    /* ★★ 0x0E 垂直下落抓取（新方案：小步平移 -> 发停 -> 下落抓取）
     *   帧 = `AA 0E ZONE dL dH 55`（A1/A2 = **小端 int16 下落深度 mm，正数向下**）
     *   深度 0 -> 用 `g_params.track_descend_mm` 兜底；两者都为 0 -> 回 ERR_EXEC。
     *   need_resp = 1：先回 OK，跑完（或失败）再回 DONE / ERR_EXEC ——
     *   香橙派必须等 DONE 才能发下一条。
     *   ⚠️ 只改 y、x 全程锁定（纯垂直、不横移），**到位核实后**才夹取。 */
    {0x0EU, COMM_ACT_TRACK_DESCEND, 0U, 1U},

    /* ★★ 0x24 单步平移（新方案主用：**每步距离是臂侧的变量**，香橙派只管方向）
     *   帧 = `AA 24 ZONE n DIR 55`
     *     A1(`n`  ) = 步数，**有符号 int8**（±1、±2…；0 = 空步）
     *     A2(`DIR`) = 方向码：`0`=+x、`1`=−x、`2`=+y、`3`=−y
     *   实际位移 = |n| × `g_params.track_step_mm`（该值为 0 时本指令回绝）。
     *   need_resp = 0：与 `0x20` 一致**不回帧**（高频流不占带宽）；
     *   香橙派靠相机闭环判断"够了没有"，够了就发 `0x21 A1=0` 停。
     *   ⚠️ 只在**已开跟随**（`0x21 A1=1` 且电机使能）时生效，
     *     未开时静默丢弃 —— 该情形由 `track dbg 1` 的 `in` 计数可见。 */
    {0x24U, COMM_ACT_TRACK_STEP, 0U, 0U},
};

#define COMM_CMD_COUNT (sizeof(s_cmds) / sizeof(s_cmds[0]))

/* ==================================================================
 * 访问接口
 * ================================================================== */
uint8_t App_Comm_CmdCount(void)
{
    return (uint8_t)COMM_CMD_COUNT;
}

const Struct_Comm_Cmd *App_Comm_Lookup(uint8_t cmd_id)
{
    for (uint8_t i = 0U; i < (uint8_t)COMM_CMD_COUNT; i++)
    {
        if (s_cmds[i].cmd_id == cmd_id)
        {
            return &s_cmds[i];
        }
    }
    return NULL;
}

void App_Comm_DumpTable(void)
{
    /* ★ 动作名按 Enum_Comm_Action 的顺序排列（原来只写 6 项，
     *   0x0A 之后的命令在 `comm` 里全被显示成"占位"——顺手补齐）。 */
    static const char *acts[] = {
        "占位", "编排动作", "跑点位", "夹取", "松手", "松开位",
        "电机使能", "跟随增量", "跟随开关", "跟随X", "跟随Y", "下落抓取",
        "单步平移", "中止"
    };
    const uint8_t acts_n = (uint8_t)(sizeof(acts) / sizeof(acts[0]));

    Bsp_Serial_Printf("--- 指令表（%u 条）---\r\n", (unsigned)COMM_CMD_COUNT);
    Bsp_Serial_Printf("  CMD    动作      参数              完成后回报\r\n");

    for (uint8_t i = 0U; i < (uint8_t)COMM_CMD_COUNT; i++)
    {
        const Struct_Comm_Cmd *c = &s_cmds[i];
        uint8_t a = (c->action < acts_n) ? c->action : 0U;

        Bsp_Serial_Printf("  0x%02X   %-8s  ", (unsigned)c->cmd_id, acts[a]);

        if (c->action == COMM_ACT_RUN_POINT)
        {
            Bsp_Serial_Printf("点位 %u (%s)        ",
                              (unsigned)c->param, App_Prog_PointName(c->param));
        }
        else if (c->action == COMM_ACT_ACTION)
        {
            Bsp_Serial_Printf("子命令 0x%02X         ", (unsigned)c->param);
        }
        else
        {
            Bsp_Serial_Printf("-                 ");
        }

        Bsp_Serial_Printf("  %s\r\n", c->need_resp ? "是" : "否");
    }

    Bsp_Serial_Printf("\r\n  改命令映射: App/App/app_comm_data.c\r\n");
    Bsp_Serial_Printf("  改具体动作: App/App/app_do.c 的 s_act_table[]\r\n");
}
