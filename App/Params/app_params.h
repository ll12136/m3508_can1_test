/**
 * @file    app_params.h
 * @brief   上机调试参数总表：结构体类型 + 全局唯一实例声明。
 *
 * ★ 代码里的唯一初值表在 `app_params.c` 的 `g_params` ——
 *   改参数先改那里（改完回来更新 App/Docs/整机参数总表.md）。
 *
 * 定位：`App/Params/` 是**叶子层**，只 include <stdint.h>，
 * 不引用任何其它工程头 —— 因此 `Bsp/`、`Devices/`、`Control/`、
 * `App/` 都可包含它，不违反 ARCHITECTURE.md 的「依赖只能向下」。
 */

#ifndef APP_PARAMS_H
#define APP_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct {
    /* ===== 1. 关节电机（M3508 + C620，CAN1）===== */
    uint8_t can_id[2];            /* 电机 ID：{1, 2} */
    float   ext_ratio[2];         /* 外部减速比：{14.0f, 5.2f} */
    int8_t  dir_sign[2];          /* 方向符号：{-1, +1} */
    float   ang_min_rad[2];       /* 软限位下限：{-0.100f, -3.100f} */
    float   ang_max_rad[2];       /* 软限位上限：{+1.903f, +0.100f} */
    float   pos_deadband_rad[2];  /* 死区：{0.017f, 0.052f} */
    float   pos_bias_rad[2];      /* 死区误差偏置：{0.0f, 0.045f} */
    float   hold_current[2];      /* 冻结保持电流：{0.0f, -400.0f} */
    float   breakaway_up[2];      /* 起动电流（+1 方向 = ang 增大 = 抬升）{720,720} */
    float   breakaway_down[2];    /* 起动电流（-1 方向 = ang 减小 = 下落）{720,300 ←小臂已改} */
    float   ff_offset[2];         /* ⚠️ 仅登记、未接线（实际生效的是 breakaway_up/down）*/
    float   brake_zone_rad[2];    /* 制动区 */
    float   brake_omega[2];       /* 制动角速度门限 */
    float   brake_current[2];     /* 制动电流 */
    float   brake_gain[2];        /* 制动增益 */
    uint8_t adapt_on[2];          /* 自适应使能 */
    float   adapt_start[2];       /* 自适应起点 */
    float   adapt_max[2];         /* 自适应上限 */
    float   adapt_step[2];        /* 自适应步长 */
    float   adapt_stall_ms[2];    /* 停爬超时 */
    float   slack_omega[2];       /* 降值判据角速度 */
    float   slack_decay[2];       /* 降值衰减 */

    /* ===== 2. 位置环 PID（每关节一套）===== */
    float   pid_kp[2], pid_ki[2], pid_kd[2], pid_kf[2];
    float   pid_out_max[2], pid_i_out_max[2];
    uint8_t pid_d_first[2];       /* 微分先行开关，按现有初值 */

    /* ===== 2b. 速度环 PID（每关节一套）===== */
    float   pid_omega_kp[2], pid_omega_ki[2], pid_omega_kd[2], pid_omega_kf[2];
    float   pid_omega_i_out_max[2], pid_omega_out_max[2];
    uint8_t pid_omega_d_first[2]; /* 微分先行开关 */

    /* ===== 3. 舵机（TIM1，50Hz，1 计数 = 1us）===== */
    uint16_t servo_min_us;        /* 硬下限 */
    uint16_t servo_max_us;        /* 硬上限 */
    float    servo_range_deg;     /* 量程（270°）*/
    uint16_t servo_center_us[3];  /* 中位脉宽 */
    float    servo_boot_deg[3];   /* ★ 上电归位角（腕/前爪/后爪，单位度；
                                   *   前爪写 0 表示取 app_grip 的松手位 168.5）*/

    /* ===== 4. 腕关节联动 ===== */
    float wrist_k1, wrist_k2, wrist_bias_deg, wrist_gain;
    uint8_t wrist_auto_enable;

    /* ===== 5. 夹爪 ===== */
    float grip_front_rest_deg, grip_front_close_deg; /* 角度制 */
    float grip_rear_rest_deg,  grip_rear_close_deg;  /* 角度制 */
    float grip_front_loose_deg;   /* 前爪松开位（度，比"松手位"更开）*/
    float grip_rear_loose_deg;    /* 后爪松开位（度）*/
    float grip_strike_us[2];
    uint16_t grip_tap_out_ms, grip_tap_hit_ms, grip_tap_back_ms;

    /* ===== 6. 运动学（平面 2 连杆）===== */
    float kin_l1, kin_l2, kin_l3;
    float kin_t1_offset, kin_phi_offset;
    float kin_t1_sign, kin_t2_sign;

    /* ===== 7. 调试开关与节拍 ===== */
    uint8_t motor_enable_on_boot;   /* 上电是否自动使能电机（调试建议 0）*/
    uint8_t console_log_on;         /* 控制台上电是否开日志 */
    uint8_t report_enable;          /* 周期上报开关 */

    /* ---- 到位重试（★ 未到位时"**重新跑到目标位置**"的次数上限）----
     * 走位/归零结束后若 App_Motor_IsPosArrived() 仍为 0（编码器角 ≠ 目标角），
     * 执行器会**重新下发该段目标**再跑一遍；次数用完才算失败
     * （失败 -> 回执前核实不过 -> 只回 ERR_EXEC）。
     * 0 = 不重试（一次不到位就直接判失败）。 */
    uint8_t pos_retry_max;
    uint16_t report_period_ms;      /* 现有 APP_REPORT_PERIOD_MS */
    uint16_t comm_tick_ms, comm_interbyte_timeout_ms, comm_dup_window_ms;
    uint16_t do_tick_ms, do_en_settle_ms, do_arm_timeout_ms;
    uint16_t kin_ticks_per_step, prog_ticks_per_step, prog_settle_timeout_ms;
    uint32_t jog_default_ms;

    /* ===== 7. 视觉跟随（俯视相机 → 香橙派发增量；红蓝共用）===== */
    float    track_vmax_mm_s;     /* 跟随限速（mm/s）：越小越稳，抖动就调小 */
    uint16_t track_stale_ms;      /* 目标过期（ms）：这么久没新帧就停住 */
    float    track_end_dir_rad;   /* ★ 跟随期间"末端指向"（rad，从 +x 逆时针量）：
                                   *   抓球时末端垂直向下 = -1.5708（-90°）。
                                   *   ⚠️ 只在跟随模式内生效（进入时设置、退出时还原），
                                   *   以免改动其它已调好的点位所依赖的默认值(0)。 */
    /* ---- ★ 新方案"小步平移 → 发停 → 垂直下落抓取"：默认下落深度 ----
     * 指令 `0x0E`（垂直下落抓取）帧内 A1/A2 给的小端 int16 深度若为 0，
     * 就用本字段兜底；**两者都为 0 时 0x0E 直接回 ERR_EXEC** ——
     * 绝不猜一个深度让机械臂往下扎。
     * ⚠️ 默认 0 = **未指定**（待补充：现场实测的下落深度 mm）。 */
    float    track_descend_mm;

    /* ---- ★ 新方案"小步平移"：**每步走多远由臂侧这个变量决定** ----
     * 指令 `0x24`（单步平移）用它：香橙派只发"方向 + 步数"，
     * **不必自己换算 mm**（也就不用做像素→mm 标定）。
     *    实际位移 = 步数 × track_step_mm，沿 `0x24` 的 A2 指定轴/符号。
     * ⚠️ 默认 0 = **未指定**（待补充：现场按"一次走一点点"定，建议先 3~5mm 试）。
     *    0 时 `0x24` 直接回绝（只提示一次，不会刷屏）——绝不猜一个步长让臂乱走。 */
    float    track_step_mm;
} App_Params_t;

/* ==================================================================
 * ★ 红/蓝区两套参数（2026-10-16）
 * ------------------------------------------------------------------
 * 协议帧第 3 字节（A1）选择区域：**0x00 = 红区、0x10 = 蓝区**；
 * 子命令随之挪到帧第 4 字节（A2）。上位机每条指令都带区域位。
 *
 * 为了不逐个改动约 70 处 `g_params.xxx` 访问点，这里用宏把 `g_params`
 * 映射到"当前区域"那一套：
 *        g_params  ≡  g_params_all[g_app_zone]
 * 所有既有代码于是自动跟随区域；区域变化后由调用方调用
 * `App_Params_Apply()` 重新灌入（运行时能改的字段立刻生效，
 * 上电类字段仍只在启动时使用）。
 *
 * 两套初值都在 `app_params.c`：红区 = 原有那张表（逐字段注释不变）；
 * 蓝区 = 开机复制红区，再在 `params_blue_overrides()` 里逐条覆盖
 * 需要不同的字段（★ 蓝区要改就改那个函数）。
 * ================================================================== */
extern App_Params_t     g_params_all[2];   /* [0] 红区、[1] 蓝区 */
extern volatile uint8_t g_app_zone;        /* 当前区域：0 = 红、1 = 蓝 */
#define g_params (g_params_all[g_app_zone])

/** 开机调用一次：把蓝区初始化为"红区 + 覆盖项"。 */
void App_Params_InitZones(void);

/** 设置当前区域（0=红、1=蓝）。返回 1 表示区域发生变化（调用方应重新 Apply）。 */
uint8_t App_Params_SetZone(uint8_t zone);

/** 当前区域：0 = 红、1 = 蓝。 */
uint8_t App_Params_GetZone(void);

/** 区域名："RED" / "BLUE"。 */
const char *App_Params_ZoneName(void);

void App_Params_ResetToDefault(App_Params_t *p);    /* 复位为下面这份初值 */

#ifdef __cplusplus
}
#endif

#endif /* APP_PARAMS_H */
