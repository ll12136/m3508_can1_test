/**
 * @file    app_comm.c
 * @brief   应用层：香橙派通信协议（USART1 PA9/PB7；6 字节指令帧，
 *          帧第 3 字节 = 区域 ZONE：0x00 红 / 0x10 蓝）。
 *
 * ==================================================================
 * 本层只做**协议**
 * ------------------------------------------------------------------
 *   收帧 -> 查表 -> 请求作业/动作 -> 发回应帧
 *
 * ★ **不持有任何机械动作的状态**。
 *   动作怎么分阶段、什么时候算完、超时了怎么办 —— 全在 app_action.c。
 *   所以每加一条指令，这里不需要再堆一套状态机。
 *
 * 帧格式与职责边界见 bsp_comm.h。
 */

#include "app_comm.h"
#include "app_comm_data.h"

#include "app_params.h"          /* ★ 红/蓝区参数（帧第 3 字节选区域） */
#include "app_params_apply.h"    /* App_Params_Apply()：换区后重灌 */
#include "bsp_comm.h"
#include "bsp_serial.h"
#include "app_prog.h"
#include "app_motor.h"   /* App_Motor_Enable / IsEnabled */
#include "app_grip.h"
#include "app_do.h"
#include "app_track.h"           /* ★ 视觉跟随 */

#include <stddef.h>   /* NULL */

/* ==================================================================
 * 可调参数
 * ================================================================== */

/** 任务 5ms 周期 -> 每轮累加多少毫秒。 */
#define COMM_TICK_MS   5U

/**
 * 重传判定窗口（ms）。
 *
 * 同一个 4 字节载荷在窗口内再次到达，视为香橙派重传 ——
 * 丢弃、不重复执行、不重复回应。
 */
#define COMM_DUP_WINDOW_MS   500U

/* ==================================================================
 * 状态（只剩协议相关的）
 * ================================================================== */

static uint8_t  s_echo_on = 0U;   /* 收到帧时是否在调试台打印 */

/* 重传判定 */
static uint8_t  s_last_payload[4] = { 0U, 0U, 0U, 0U };
static uint16_t s_dup_block_ms    = 0U;

/** 是否已做过 0x02（开过腕关节补偿）。抓取前必须为真；0x01 会清掉。 */
static uint8_t  s_ready_armed = 0U;

/* 抓取点位跑完后的异步回报（极简，不引入新状态机） */
static uint8_t  s_do_pending       = 0U;   /* 1 = 等 app_do 动作跑完 */
static uint8_t  s_do_pending_cmd   = 0U;   /* 要回报的命令 ID */

/** ★ 要回报的**动作槽位**。
 *
 * 为什么要存起来：以前报告时用 `App_Do_Current()` 取当前动作，
 * 但 `do_finish()` 里**先调了 `do_idle()`** ——
 * 等轮询到的时候 `s_cur_act` 已经是 `DO_ACT_COUNT` 了。
 * 于是 `do_report()` 里的 `act == DO_ACT_CMD_02` **永远不成立**，
 * `s_ready_armed` 永远置不上 —— 0x05/06/07 就一直被拒。
 * （实测踩过。）*/
static Enum_Do_Act s_do_pending_act = DO_ACT_COUNT;
static uint8_t  s_do_was_running   = 0U;   /* 是否见过它真正跑起来 */
static uint8_t  s_grab_pending     = 0U;   /* 1 = 等抓取跑完 */
static uint8_t  s_grab_pending_cmd = 0U;   /* 要回报的命令 ID */
static uint8_t  s_grab_was_running = 0U;   /* 是否见过它真正跑起来 */

/* ★★ 新方案（2026-10-16）：垂直下落抓取（0x0E）的完成回报。
 * 与"抓取点位"同一套模式（先见过它跑起来、再等它停下、停下后核实结果），
 * 但**单独一套变量** —— 不复用 s_grab_*，免得两条链互相踩状态。 */
static uint8_t  s_desc_pending     = 0U;
static uint8_t  s_desc_pending_cmd = 0U;
static uint8_t  s_desc_was_running = 0U;

/* 统计 */
static uint32_t s_rx_frames = 0U;   /* 处理的合法帧 */
static uint32_t s_dup_drop  = 0U;   /* 判定为重传而丢弃 */
static uint32_t s_resp_cnt  = 0U;   /* 发出的回应帧 */
static uint32_t s_exec_cnt  = 0U;   /* 实际执行的动作数 */

/* 前向声明 */
static void respond(uint8_t status, uint8_t cmd_id);

/* ==================================================================
 * 初始化
 * ================================================================== */
void App_Comm_Init(void)
{
    s_echo_on = 0U;

    s_last_payload[0] = 0U; s_last_payload[1] = 0U;
    s_last_payload[2] = 0U; s_last_payload[3] = 0U;
    s_dup_block_ms = 0U;

    s_ready_armed = 0U;   /* 上电未就绪，必须先发 0x02 */

    s_grab_pending     = 0U;
    s_grab_pending_cmd = 0U;
    s_grab_was_running = 0U;

    s_desc_pending     = 0U;
    s_desc_pending_cmd = 0U;
    s_desc_was_running = 0U;

    s_rx_frames = 0U;
    s_dup_drop  = 0U;
    s_resp_cnt  = 0U;
    s_exec_cnt  = 0U;
}

void App_Comm_StartRx(void)
{
    Bsp_Comm_StartRx();
}

void App_Comm_SetEcho(uint8_t on)
{
    s_echo_on = (on != 0U) ? 1U : 0U;
}

uint8_t App_Comm_GetEcho(void)
{
    return s_echo_on;
}

/* ==================================================================
 * 内部：回一个回应帧
 * ================================================================== */
static void respond(uint8_t status, uint8_t cmd_id)
{
    Bsp_Comm_SendResp(status, cmd_id);
    s_resp_cnt++;

    if (s_echo_on != 0U)
    {
        Bsp_Serial_Printf("   -> 回应 STATUS=0x%02X CMD=0x%02X\r\n",
                          (unsigned)status, (unsigned)cmd_id);
    }
}

/* ==================================================================
 * 内部：作业动作完成回调
 * ------------------------------------------------------------------
 * 由 app_action.c 在动作结束时调用**一次**。
 * ================================================================== */
/* app_do 不用回调 —— 它的完成由 App_Comm_TaskLoop 轮询 App_Do_Busy() 发现。
 * 这里只负责"完成时该改什么状态 + 回什么帧"。 */
static void do_report(uint8_t cmd_id, Enum_Do_Act act)
{
    /* ==============================================================
     * ★★ 发"完成回执"(DONE) 之前**再核实一次到位**
     * --------------------------------------------------------------
     * `OK` 已在上游受理时回过（语义不变 = **已受理**）；
     * 这里决定的是 **DONE 发不发**。
     *
     * 到位判据（全部复用既有机制，不新增魔数）：
     *   · 走位 / 归零：App_Motor_GetPosError() 进容差
     *     （归零 DO_ZERO_TOL_RAD = 0.070 rad）
     *   · 超时上限：走位 DO_ARM_TIMEOUT_MS = 20000ms、
     *     点位停稳 g_params.prog_settle_timeout_ms（默认 8000ms，运行时可变）
     *   · 舵机步骤：**三路舵机无位置反馈**（TIM1 开环输出），
     *     只能按每步的保持时间推断到位（s_step_* 第三列）
     * 未到位 / 超时 / 中止 -> App_Do_LastOk()==0
     *   -> 只回 ERR_EXEC，**不发 DONE**（也不再重复回 OK）
     * ============================================================== */
    if (App_Do_LastOk() == 0U)
    {
        Bsp_Serial_Printf(">> [到位核实] 动作 %u 未到位/超时 -> 回 ERR_EXEC，不发 DONE\r\n",
                          (unsigned)act);
        respond(COMM_ST_ERR_EXEC, cmd_id);
        return;
    }

    if (act == DO_ACT_CMD_02)
    {
        s_ready_armed = 1U;
        Bsp_Serial_Printf(">> [作业] 就绪（可以抓取了）\r\n");
    }
    else if (act == DO_ACT_CMD_01)
    {
        s_ready_armed = 0U;
        Bsp_Serial_Printf(">> [作业] 已复位；要抓取请先发 0x02\r\n");
    }

    respond(COMM_ST_DONE, cmd_id);
}

/* ==================================================================
 * 内部：执行一条指令的动作
 * ------------------------------------------------------------------
 * @return 0 = 已接受（回 OK），非 0 = 拒绝（已经回好对应的错误码）
 * ================================================================== */
static uint8_t dispatch(const Struct_Comm_Cmd *c, uint8_t sub, uint8_t a3)
{
    switch (c->action)
    {
        /* ---- 跑一条作业动作（0x00 标零 / 0x01 复位 / 0x02 立起 ...）----
         * 具体做什么由 app_comm_data.c 的 s_actions[] 决定。 */
        case COMM_ACT_ACTION:
        {
            /* 动作 ID = (命令 << 8) | 子命令
             *
             * ★ 子命令取**帧里的第 3 字节**（sub），
             *   **不是**命令表里的 c->param！
             *   命令表的 param 对 0x03 只是个占位值，
             *   用它的话 0x03 永远算成 0x0300，
             *   子命令 0x01 永远进不去。（踩过这个坑）*/
            uint16_t id = COMM_ACT_ID(c->cmd_id, sub);

            /* 把动作 ID 映射到 app_do 的槽位 */
            Enum_Do_Act act;
            switch (id)
            {
                case 0x0000U: act = DO_ACT_CMD_00;    break;
                case 0x0100U: act = DO_ACT_CMD_01;    break;
                case 0x0200U: act = DO_ACT_CMD_02;    break;
                case 0x0300U: act = DO_ACT_CMD_03_00; break;
                case 0x0301U: act = DO_ACT_CMD_03_01; break;
                case 0x0400U: act = DO_ACT_CMD_04;    break;
                /* ⚠️ 0x05 / 0x06 / 0x07 **不在这里** ——
                 *   它们在命令表里是 COMM_ACT_RUN_POINT（走 app_prog 的
                 *   抓取点位闭环），根本不进这个分支。
                 *   原来这里留着 0x0500/0600/0700 三个 case，
                 *   是**永远走不到的死代码**，还会让人误以为 0x05 属于
                 *   app_do。已删除。 */
                case 0x0800U: act = DO_ACT_CMD_08;    break;
                case 0x0900U: act = DO_ACT_CMD_09;    break;
                /* ★ 子命令：0x08 01 / 0x09 01 是独立的动作槽位（拉取）*/
                case 0x0801U: act = DO_ACT_CMD_08_01; break;
                case 0x0901U: act = DO_ACT_CMD_09_01; break;
                default:
                    /* ⚠️ 这里必须打 **sub**（帧里的第 3 字节），
                     *   不能打 c->param（命令表里的占位值，永远是 0）
                     *   —— 不然日志会误导（实测踩过）。 */
                    Bsp_Serial_Printf(">> 无此动作 CMD=0x%02X SUB=0x%02X\r\n",
                                      (unsigned)c->cmd_id, (unsigned)sub);
                    respond(COMM_ST_ERR_EXEC, c->cmd_id);
                    return 1U;
            }

            /* 忙就别打断 */
            if (App_Do_Busy() != 0U)
            {
                respond(COMM_ST_BUSY, c->cmd_id);
                return 1U;
            }

            if (App_Do_Run(act, sub) == 0U)
            {
                respond(COMM_ST_ERR_EXEC, c->cmd_id);
                return 1U;
            }

            s_exec_cnt++;

            /* 先回 OK（= **已受理**，语义不变）；跑完在发完成回执(DONE)之前
             * **再核实一次到位**（见 do_report()）：未到位回 ERR_EXEC、不发 DONE。 */
            respond(COMM_ST_OK, c->cmd_id);

            /* ★★ 委派型动作（0x08 01 / 0x09 01）：**走"点位"那条完成回报路径**。
             *
             * 为什么不能走 app_do 那条：
             *   它要求"先观察到忙（s_do_was_running=1）、再观察到停"。
             *   而委派的活在 `App_Prog` 里，**可能在第一次轮询前就已经跑完**
             *   —— 那样 `s_do_was_running` 永远置不上，**`DONE` 永远不发**。
             *   （现场实测：`0x0901` 收到 OK、臂也真拍了，就是没 DONE。）
             *
             * 点位那条路只看 `App_Prog_IsRunning()` 的**当前值**，
             * 拿到就回 DONE —— 不依赖"曾经观察到过忙"，靠谱得多。
             * `s_grab_was_running = 1U` 直接置位：动作已经启动了，不用再等。 */
            if (App_Do_DelegatesToProg(act) != 0U)
            {
                s_do_pending       = 0U;   /* 占不到 app_do 那条路 */
                s_do_was_running   = 0U;
                s_grab_pending_cmd = c->cmd_id;
                s_grab_pending     = (c->need_resp != 0U) ? 1U : 0U;
                s_grab_was_running = 1U;   /* ★ 已启动 -> 直接置位 */
                return 2U;
            }

            s_do_pending_cmd = c->cmd_id;
            s_do_pending_act = act;   /* ★ 存起动作 ID，回报时用 */
            s_do_was_running = 0U;
            /* 动作可能瞬间就完成（空动作 / 只标零），所以立刻查一次 */
            s_do_pending = (App_Do_Busy() != 0U) ? 1U : 0U;
            if (s_do_pending == 0U)
            {
                do_report(c->cmd_id, act);   /* 已跑完，马上回报 */
            }
            return 2U;
        }

        /* ---- 跑一个抓取点位 ---- */
        case COMM_ACT_RUN_POINT:
        {
            /* ★ 抓取前必须先做 0x02（开腕关节补偿）。
             *   没开补偿就抓，末端姿态是错的 —— 会抓歪。 */
            if (s_ready_armed == 0U)
            {
                Bsp_Serial_Printf(">> [抓取] 还没做 0x02 作业准备，拒绝\r\n");
                respond(COMM_ST_ERR_EXEC, c->cmd_id);
                return 1U;
            }

            if (App_Prog_IsRunning() != 0U)
            {
                respond(COMM_ST_BUSY, c->cmd_id);
                return 1U;
            }

            /* ★ 自动使能电机 ——
             *   `App_Prog_Run()` 的前置检查会拒绝"电机未使能"。
             *   作业层收到指令就该自己干活，
             *   不应该要求用户先敲 `motor on`。 */
            if (App_Motor_IsEnabled() == 0U)
            {
                App_Motor_Enable(1U);
                Bsp_Serial_Printf(">> [点位] 自动使能电机\r\n");
            }

            uint8_t rc = App_Prog_Run(c->param);
            if (rc != 0U)
            {
                /* 1=正忙 2=前置条件不满足 3=路径校验失败 4=下标非法 */
                if (rc == 3U)
                {
                    Bsp_Serial_Printf(">> [点位] %s 点路径校验未通过"
                                      "（不可达 / 超软限位）\r\n",
                                      App_Prog_PointName(c->param));
                }
                respond((rc == 1U) ? COMM_ST_BUSY : COMM_ST_ERR_EXEC, c->cmd_id);
                return 1U;
            }

            s_exec_cnt++;
            /* 抓取点位是**同步登记的**：这里回 OK（已受理，语义不变），
             * 跑完由 TaskLoop 在发完成回执前核实到位（见抓取完成分支）。 */
            s_grab_pending_cmd = c->cmd_id;
            s_grab_pending     = (c->need_resp != 0U) ? 1U : 0U;
            break;
        }

        case COMM_ACT_GRIP:
            App_Grip_Do(APP_GRIP_CLOSE);
            s_exec_cnt++;
            break;

        case COMM_ACT_OPEN:
            App_Grip_Do(APP_GRIP_OPEN);
            s_exec_cnt++;
            break;

        case COMM_ACT_OPEN_LOOSE:
            App_Grip_Do(APP_GRIP_OPEN_LOOSE);
            s_exec_cnt++;
            break;

        case COMM_ACT_MOTOR_EN:
            App_Motor_Enable((sub != 0U) ? 1U : 0U);
            s_exec_cnt++;
            /* ★ 跟随的前置条件就是"电机已使能"，所以这个结果必须可见：
             *   0x21 开跟随失败时，真因在这里，不在 0x02。 */
            Bsp_Serial_Printf(">> [电机] 使能 -> %s\r\n",
                              (sub != 0U) ? "ON" : "OFF");
            break;

        case COMM_ACT_STOP:
            App_Do_Abort();
            App_Prog_Stop();
            s_exec_cnt++;
            break;

        case COMM_ACT_TRACK:
            /* sub(payload[2]) / a3(payload[3]) 当作 int8 增量（mm） */
            App_Track_SetDeltaMm((int16_t)(int8_t)sub, (int16_t)(int8_t)a3);
            s_exec_cnt++;
            break;

        case COMM_ACT_TRACK_EN:
            if (sub != 0U)
            {
                if (App_Track_Start() == 0U)
                {
                    /* ★ 打印**真因**：前置条件是"电机已使能"（App_Track_Start()
                     *   会查 App_Motor_IsEnabled()），达成手段是 0x0D A1=1 **或** 0x02。
                     *   上位机侧的提示曾写成"还没完成 0x02"，与固件实际门控不符。 */
                    Bsp_Serial_Printf(">> [跟随] 开启失败 -> ERR_EXEC"
                                      "（真因：电机未使能，先发 0x0D A1=1 或 0x02）\r\n");
                    return 0U;      /* 电机未使能 ⇒ 回 ERR_EXEC */
                }
                Bsp_Serial_Printf(">> [跟随] 已进入跟随（0x21 A1=1）\r\n");
            }
            else
            {
                App_Track_Stop();
                Bsp_Serial_Printf(">> [跟随] 已退出跟随（0x21 A1=0）\r\n");
            }
            s_exec_cnt++;
            break;

        case COMM_ACT_TRACK_X:
            /* 小端 int16 mm：SUB=低字节、A3=高字节 */
            App_Track_SetAbsX((int16_t)((uint16_t)sub | ((uint16_t)a3 << 8)));
            s_exec_cnt++;
            break;

        case COMM_ACT_TRACK_Y:
            App_Track_SetAbsY((int16_t)((uint16_t)sub | ((uint16_t)a3 << 8)));
            s_exec_cnt++;
            break;

        /* ---- ★★ 新方案：垂直下落抓取（0x0E）----
         * 深度 = SUB/A3 组成的小端 int16（mm，**正数 = 向下**）；
         * 传 0 则由 app_track 用 `g_params.track_descend_mm` 兜底，
         * 两者都没有 -> `App_Track_StartDescend()` 返回 0 -> 这里回 ERR_EXEC。 */
        case COMM_ACT_TRACK_DESCEND:
        {
            int16_t depth = (int16_t)((uint16_t)sub | ((uint16_t)a3 << 8));

            if (App_Track_StartDescend(depth) == 0U)
            {
                respond(COMM_ST_ERR_EXEC, c->cmd_id);   /* 原因已由 app_track 打印 */
                return 1U;
            }

            s_desc_pending_cmd = c->cmd_id;
            s_desc_pending     = (c->need_resp != 0U) ? 1U : 0U;
            s_desc_was_running = 1U;   /* 已启动 -> 直接置位（同委派型动作的理由） */
            s_exec_cnt++;
            break;                     /* 交由 handle_frame 回 OK，跑完走 TaskLoop */
        }

        /* ---- ★★ 新方案：单步平移（0x24）----
         * A1 = 步数（有符号 int8）、A2 = 方向码（0=+x 1=−x 2=+y 3=−y）；
         * **实际位移 = |步数| × `g_params.track_step_mm`**（臂侧变量，
         * 所以香橙派不必知道 mm 刻度、也不必做像素→mm 标定）。
         * need_resp=0（与 0x20 一致）：高频流不回帧，靠相机闭环判断"够了没有"。
         * 未配置步长 / 方向码非法 -> `App_Track_Step()` 返回 0 -> 如实回 ERR_EXEC。 */
        case COMM_ACT_TRACK_STEP:
            if (App_Track_Step((int8_t)sub, a3) == 0U)
            {
                respond(COMM_ST_ERR_EXEC, c->cmd_id);
                return 1U;
            }
            s_exec_cnt++;
            break;

        case COMM_ACT_NONE:
        default:
            /* 占位：不做事，但仍然接受（回 OK）*/
            break;
    }

    return 0U;
}

/* ==================================================================
 * 内部：处理一个已解析的帧
 * ================================================================== */
static void handle_frame(const uint8_t *payload)
{
    uint8_t cmd_id = payload[0];   /* 帧第 2 字节 = 命令
                                    * 帧第 3 字节 payload[1] = ★ **区域**（0x00 红区 / 0x10 蓝区）
                                    * 帧第 4 字节 payload[2] = 子命令（原 A1 位置，0x03 等用）
                                    * 帧第 5 字节 payload[3] = 备用
                                    * —— 子命令在 dispatch() 里取用 */

    s_rx_frames++;

    /* ---- ★ 区域选择：上位机**每条指令**都带区域位 ---- */
    if (App_Params_SetZone((payload[1] == 0x10U) ? 1U : 0U) != 0U)
    {
        App_Params_Apply();   /* 换区后重灌参数：运行时能生效的字段立刻生效 */
        if (s_echo_on != 0U)
        {
            Bsp_Serial_Printf("   [zone] 已切到 %s 区，参数已重灌\r\n",
                              App_Params_ZoneName());
        }
    }

    if (s_echo_on != 0U)
    {
        Bsp_Serial_Printf("<- RX CMD=0x%02X ZONE=%02X SUB=%02X A3=%02X\r\n",
                          (unsigned)cmd_id,
                          (unsigned)payload[1], (unsigned)payload[2],
                          (unsigned)payload[3]);
    }

    /* ---- 重传判定：窗口内同载荷 -> 丢 ----
     * ★ 例外：视觉跟随是高频流，且"球的绝对坐标没变"本来就是正常情况，
     *   不能当重传丢掉 ⇒ 0x20/0x22/0x23 不做重传过滤。 */
    if ((s_dup_block_ms > 0U) &&
        (cmd_id != 0x20U) && (cmd_id != 0x22U) && (cmd_id != 0x23U))
    {
        uint8_t same = 1U;
        for (uint8_t i = 0U; i < 4U; i++)
        {
            if (payload[i] != s_last_payload[i]) { same = 0U; break; }
        }
        if (same != 0U)
        {
            s_dup_drop++;
            if (s_echo_on != 0U)
            {
                Bsp_Serial_Printf("   (判定为重传，丢弃)\r\n");
            }
            return;
        }
    }

    /* 记录本次载荷，开启屏蔽窗口 */
    for (uint8_t i = 0U; i < 4U; i++)
    {
        s_last_payload[i] = payload[i];
    }
    s_dup_block_ms = COMM_DUP_WINDOW_MS;

    /* ---- 查表 ---- */
    const Struct_Comm_Cmd *c = App_Comm_Lookup(cmd_id);
    if (c == NULL)
    {
        respond(COMM_ST_ERR_CMD, cmd_id);
        return;
    }

    /* ---- 执行（子命令在帧第 4 字节 = payload[2]）---- */
    if (dispatch(c, payload[2], payload[3]) == 0U)
    {
        respond(COMM_ST_OK, cmd_id);
    }
}

/* ==================================================================
 * 周期处理
 * ================================================================== */
void App_Comm_TaskLoop(void)
{
    /* 重传屏蔽窗口倒计时 */
    if (s_dup_block_ms > 0U)
    {
        if (s_dup_block_ms > COMM_TICK_MS)
        {
            s_dup_block_ms = (uint16_t)(s_dup_block_ms - COMM_TICK_MS);
        }
        else
        {
            s_dup_block_ms = 0U;
        }
    }

    /* 拉字节 + 驱动帧解析 */
    (void)Bsp_Comm_Poll();

    /* 取帧（一轮最多处理 4 帧，防止突发把任务卡住） */
    for (uint8_t n = 0U; n < 4U; n++)
    {
        uint8_t payload[4];
        if (Bsp_Comm_RxPop(payload, NULL) == 0)
        {
            break;
        }
        handle_frame(payload);
    }

    /* ---- app_do 动作完成回报 ----
     * 先等它真正跑起来过（s_do_was_running），再等它停下。
     * 空动作/标零这类瞬间完成的，dispatch 里已经直接回报过了。 */
    if (s_do_pending != 0U)
    {
        if (App_Do_Busy() != 0U)
        {
            s_do_was_running = 1U;
        }
        else if (s_do_was_running != 0U)
        {
            do_report(s_do_pending_cmd, s_do_pending_act);   /* ★ 用存下的，不查当前 */
            s_do_pending     = 0U;
            s_do_was_running = 0U;
        }
    }

    /* ---- 抓取点位完成回报 ----
     * 先等它真正跑起来过（s_grab_was_running），再等它停下。 */
    if (s_grab_pending != 0U)
    {
        if (App_Prog_IsRunning() != 0U)
        {
            s_grab_was_running = 1U;
        }
        else if (s_grab_was_running != 0U)
        {
            /* ★ 发完成回执前再核实一次到位：App_Prog_LastOk()
             *   （1 = 正常到位跑完；0 = 路径展开失败 / 停稳超时 / 被中止）。
             *   未到位 -> 只回 ERR_EXEC，**不发 DONE**（OK 已在受理时回过）。 */
            if (App_Prog_LastOk() == 0U)
            {
                Bsp_Serial_Printf(">> [到位核实] 点位任务未到位/超时 -> 回 ERR_EXEC，不发 DONE\r\n");
                respond(COMM_ST_ERR_EXEC, s_grab_pending_cmd);
            }
            else
            {
                respond(COMM_ST_DONE, s_grab_pending_cmd);
            }
            s_grab_pending     = 0U;
            s_grab_was_running = 0U;
        }
    }

    /* ---- ★★ 下落抓取（0x0E）完成回报 ----
     * 下落由 app_track 自己的状态机推进（不在 app_do / app_prog 里），
     * 所以这里直接问 `App_Track_DescendBusy()`：
     *   还在跑 -> 见过忙；停了 -> 用 `App_Track_DescendLastOk()` 定 DONE / ERR_EXEC。 */
    if (s_desc_pending != 0U)
    {
        if (App_Track_DescendBusy() != 0U)
        {
            s_desc_was_running = 1U;
        }
        else if (s_desc_was_running != 0U)
        {
            App_Track_DescendReport();          /* ★ 低频上下文，允许打印 */
            if (App_Track_DescendLastOk() == 0U)
            {
                respond(COMM_ST_ERR_EXEC, s_desc_pending_cmd);   /* 未到位 -> 不发 DONE */
            }
            else
            {
                respond(COMM_ST_DONE, s_desc_pending_cmd);
            }
            App_Track_DescendClear();           /* 取走结果，允许下一次 0x0E */
            s_desc_pending     = 0U;
            s_desc_was_running = 0U;
        }
    }
}

/* ==================================================================
 * 自测注入 / 主动发送
 * ================================================================== */
uint8_t App_Comm_TestFrame(const uint8_t *raw6)
{
    if (raw6 == NULL)
    {
        return 1U;
    }

    Bsp_Serial_Printf(">> 注入一帧:");
    for (uint8_t i = 0U; i < COMM_FRAME_LEN; i++)
    {
        Bsp_Serial_Printf(" %02X", (unsigned)raw6[i]);
    }
    Bsp_Serial_Printf("\r\n");

    /* 逐字节喂给 BSP 层解析状态机 —— 和真实串口走同一条链路 */
    for (uint8_t i = 0U; i < COMM_FRAME_LEN; i++)
    {
        Bsp_Comm_InjectByte(raw6[i]);
    }

    /* 取解析结果。队列空 = 这一帧没通过校验。 */
    uint8_t payload[4];
    if (Bsp_Comm_RxPop(payload, NULL) == 0)
    {
        Bsp_Serial_Printf(">> 未被识别为合法帧（帧头/帧尾不符），已计入校验失败\r\n");
        return 1U;
    }

    handle_frame(payload);
    return 0U;
}

void App_Comm_SendFrame(uint8_t cmd_id, const uint8_t *arg3)
{
    uint8_t payload[4];

    payload[0] = cmd_id;
    payload[1] = (arg3 != NULL) ? arg3[0] : 0U;
    payload[2] = (arg3 != NULL) ? arg3[1] : 0U;
    payload[3] = (arg3 != NULL) ? arg3[2] : 0U;

    Bsp_Comm_SendFrame(payload);
    s_resp_cnt++;

    Bsp_Serial_Printf(">> 已发送 CMD=0x%02X ARG=%02X %02X %02X\r\n",
                      (unsigned)cmd_id,
                      (unsigned)payload[1], (unsigned)payload[2],
                      (unsigned)payload[3]);
}

void App_Comm_GetStats(uint32_t *rx_ok, uint32_t *rx_bad,
                       uint32_t *resp, uint32_t *exec)
{
    if (rx_ok != NULL) { *rx_ok = s_rx_frames; }
    if (rx_bad != NULL) { *rx_bad = Bsp_Comm_FrameBad(); }
    if (resp != NULL) { *resp = s_resp_cnt; }
    if (exec != NULL) { *exec = s_exec_cnt; }
}

uint8_t App_Comm_IsArmed(void)
{
    return s_ready_armed;
}

/* ==================================================================
 * 打印
 * ================================================================== */
void App_Comm_Dump(void)
{
    Bsp_Comm_Dump();

    Bsp_Serial_Printf("  应用层: 收到帧=%lu  重传丢弃=%lu  已回应=%lu  已执行动作=%lu\r\n",
                      (unsigned long)s_rx_frames,
                      (unsigned long)s_dup_drop,
                      (unsigned long)s_resp_cnt,
                      (unsigned long)s_exec_cnt);
    Bsp_Serial_Printf("  调试台回显(echo)=%s   作业就绪(做过0x02)=%s\r\n",
                      s_echo_on ? "on" : "off",
                      s_ready_armed ? "是" : "否");
    Bsp_Serial_Printf("  重传窗口=%ums\r\n", (unsigned)COMM_DUP_WINDOW_MS);
    Bsp_Serial_Printf("  回应状态码: OK=0x%02X BUSY=0x%02X ERR_CMD=0x%02X ERR_EXEC=0x%02X DONE=0x%02X\r\n",
                      (unsigned)COMM_ST_OK, (unsigned)COMM_ST_BUSY,
                      (unsigned)COMM_ST_ERR_CMD, (unsigned)COMM_ST_ERR_EXEC,
                      (unsigned)COMM_ST_DONE);
    Bsp_Serial_Printf("\r\n");

    App_Comm_DumpTable();
}
