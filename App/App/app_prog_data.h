/**
 * @file    app_prog_data.h
 * @brief   夹取任务层的**数据结构**声明。
 *
 * ⚠️ 真正的点位/路径数据在 `app_prog_data.c` 里，改坐标请改那个文件。
 *    这里只放类型定义和访问接口。
 *
 * 坐标系（和 `kin` 命令一致）：
 *     原点 = 肩关节轴心
 *     +x   = 水平向右（mm）
 *     +y   = 竖直向上（mm）
 *
 * 执行前提（`prog run` 会自己检查，不满足就拒绝）：
 *     - 上电时臂在**折叠位**，否则坐标零点错位
 *     - 电机已使能（`motor on`）
 */

#ifndef APP_PROG_DATA_H
#define APP_PROG_DATA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 点位数量（6 个抓取位置）。 */
#define PROG_POINT_COUNT   6U

/** 每条路径最多几个动作点（含去程 + 回程）。 */
/* 每条路径最多几个动作点（含去程 + 回程）。
 *
 * ★ 从 6 提到 8：现场发现 6 个够不了（避让点多的路径
 *   容易超）。代价很小：
 *     每多 1 个位 = 跑道多 16B x 6 条腿 + 子段表多 6B x 2 = 约 108B。
 *     6 -> 8 共多约 216B（当前 bss 36KB，余量充足）。
 *
 * ⚠️ 改大后记得同时看一眼：
 *   - PROG_MOTION_CAP 是否够（最坏情况 = MAX_WP x steps_per_seg）
 *   - PROG_MAX_SUB 自动跟着变（它 = PROG_MAX_WP） */
#define PROG_MAX_WP        8U

/** 一个二维点（mm）。 */
typedef struct
{
    float x;
    float y;
} Struct_Prog_Pnt;

/**
 * 走法（每一段用哪种方式走）。
 *
 * 借鉴现成的两条命令：
 *   - `kin goto x y`  —— 关节直接走到目标（不插补、**快**，末端走曲线）
 *   - `kin vmove x y` —— 笛卡尔**直线插补**（慢，但末端走直线、不抄近道）
 *
 * 现场可以混用：远的、空旷的路段用 GOTO 快点走；
 * 靠近干涉区、需要精确沿直线绕过去的路段用 LINE 保证轨迹。
 */
typedef enum
{
    PROG_MOVE_LINE = 0,   /* 直线插补（对应 vmove）：末端走直线 */
    PROG_MOVE_GOTO = 1    /* 关节直达（对应 goto）：快，末端走曲线 */
} Enum_Prog_Move;

/** 动作点到达后要执行的舵机动作。 */
typedef enum
{
    PROG_ACT_NONE = 0,      /* 不动夹爪（纯路径点）*/
    PROG_ACT_GRIP = 1,      /* 夹取（闭合）*/
    PROG_ACT_OPEN = 2,      /* 松手（张开，用 open_deg）*/
    PROG_ACT_TAP  = 3,      /* **拍打**：张开 -> 拍下去 -> 回位（非阻塞）*/
    PROG_ACT_OPEN_LOOSE = 4 /* ★ **松开**：第二种张开角度（用 loose_deg，比 OPEN 更开）*/
} Enum_Prog_Action;

/**
 * 一个动作点：怎么走到它 + 到了之后干什么。
 *
 * ⚠️ 走法与"停不停"的关系：
 *     LINE + wait_stop=0  ->  **经过**该点（连续插补走，不停顿）
 *     LINE + wait_stop=1  ->  走到并停下，等停稳再继续
 *     GOTO               ->  恒为"走到并停下"（关节直达本来就到点即停）
 *
 * ⚠️ 挂了舵机动作的点（action != NONE）**必须** wait_stop=1，
 *    否则会在移动中夹取。校验阶段会强制修正并警告。
 */
typedef struct
{
    Struct_Prog_Pnt pos;        /* 目标坐标 (mm) */
    uint8_t  move;              /* 到这一点的走法（Enum_Prog_Move）*/
    uint8_t  action;            /* 到达并停稳后执行的舵机动作 */
    uint16_t dwell_ms;          /* 动作后停留（给舵机时间到位）*/
    uint8_t  wait_stop;         /* 1 = 停下等停稳再继续 */
} Struct_Prog_WP;

/**
 * 一条"腿" = 一次完整的抓取闭环。
 *
 * 运动顺序（动作点按 wp[0] .. wp[wp_n-1] 依次执行）：
 *
 *     当前位置 --(走法)--> wp[0] --(走法)--> wp[1] ... --> wp[wp_n-1]
 *             每到达一个点：若需停稳就等停稳 -> 做该点的舵机动作 -> 停留
 *
 * 典型闭环 = "去程路径 -> 夹取 -> 回程路径 -> 松手"：
 *
 *     wp[0]  避让点1   LINE  无动作
 *     wp[1]  避让点2   LINE  无动作
 *     wp[2]  夹取区     LINE  **夹取**
 *     wp[3]  退回避让2  LINE  无动作
 *     wp[4]  安全位     GOTO  **松手**
 */
typedef struct
{
    Struct_Prog_WP wp[PROG_MAX_WP];   /* 动作点序列 */
    uint8_t  wp_n;                    /* 动作点个数（1 ~ PROG_MAX_WP）*/
    uint8_t  steps_per_seg;           /* LINE 走法每段插补步数（默认 20）*/
    uint8_t  enabled;                 /* 0 = 跳过这一点位 */
} Struct_Prog_Leg;

/** 取第 index 个点位的路径（越界返回 NULL）。 */
const Struct_Prog_Leg *App_Prog_GetLeg(uint8_t index);

/** 点位名称（"A".."F"）。越界返回 "?"。 */
const char *App_Prog_PointName(uint8_t index);

#ifdef __cplusplus
}
#endif

#endif /* APP_PROG_DATA_H */
