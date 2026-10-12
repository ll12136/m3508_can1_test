/**
 * @file    app_buzzer.c
 * @brief   应用层：蜂鸣器音效（开机提示音等）。
 */

#include "app_buzzer.h"
#include "bsp_buzzer.h"

#include <string.h>

/* ==================================================================
 * 开机提示音
 * ------------------------------------------------------------------
 * 三个上行音：C5 -> E5 -> G5（大三和弦琶音），最后一个拉长。
 * 这是"设备已上电"的通用表达方式，和无人机的开机音一个思路：
 *   上行 = 正常启动，下行 = 关机/异常。
 *
 * 想换成别的，只改这张表即可：
 *   freq_hz = 0 表示休止符（静音）
 * ================================================================== */
typedef struct
{
    uint16_t freq_hz;   /* 0 = 休止符 */
    uint16_t dur_ms;    /* 持续时长 */
} BuzzerNote_t;

static const BuzzerNote_t STARTUP_TUNE[] =
{
    { BSP_BUZZER_C5, 110U },   /* do */
    { 0U,             25U },   /* 换音之间插一点静音，音符才分得开 */
    { BSP_BUZZER_E5, 110U },   /* mi */
    { 0U,             25U },
    { BSP_BUZZER_G5, 110U },   /* sol */
    { 0U,             25U },
    { BSP_BUZZER_C6, 260U },   /* 高八度 do，拉长收尾 */
};

#define STARTUP_TUNE_LEN (sizeof(STARTUP_TUNE) / sizeof(STARTUP_TUNE[0]))

/* 静音尾巴：旋律放完后留一段，避免最后一个音被突然切断 */
#define TUNE_TAIL_MS 60U

/* ---- 播放状态 ---- */
static const BuzzerNote_t *s_tune    = NULL;   /* 当前旋律，NULL = 空闲 */
static uint16_t            s_tune_len = 0U;
static uint16_t            s_index    = 0U;    /* 正在播第几个音 */
static uint16_t            s_elapsed  = 0U;    /* 当前音已播了多久 */
static uint8_t             s_tail     = 0U;    /* 是否在放收尾静音 */

/* ---- 内部：停止播放并复位 ---- */
static void buzzer_stop(void)
{
    Bsp_Buzzer_Stop();
    s_tune = NULL;
    s_tune_len = 0U;
    s_index = 0U;
    s_elapsed = 0U;
    s_tail = 0U;
}

/* ---- 内部：开始播放一段旋律 ---- */
static void buzzer_play(const BuzzerNote_t *tune, uint16_t len)
{
    if ((tune == NULL) || (len == 0U))
    {
        return;
    }

    s_tune = tune;
    s_tune_len = len;
    s_index = 0U;
    s_elapsed = 0U;
    s_tail = 0U;

    /* 立刻把第一个音推出去，避免等到下一次 tick 才响 */
    Bsp_Buzzer_Tone(tune[0].freq_hz);
}

/* ==================================================================
 * 对外接口
 * ================================================================== */

void App_Buzzer_Init(void)
{
    buzzer_stop();
    buzzer_play(STARTUP_TUNE, (uint16_t)STARTUP_TUNE_LEN);
}

void App_Buzzer_PlayStartup(void)
{
    buzzer_play(STARTUP_TUNE, (uint16_t)STARTUP_TUNE_LEN);
}

uint8_t App_Buzzer_IsPlaying(void)
{
    return (s_tune != NULL) ? 1U : 0U;
}

void App_Buzzer_TaskLoop(uint32_t tick_ms)
{
    if (s_tune == NULL)
    {
        return;   /* 空闲 */
    }

    s_elapsed = (uint16_t)(s_elapsed + tick_ms);

    /* 收尾静音阶段 */
    if (s_tail)
    {
        if (s_elapsed >= TUNE_TAIL_MS)
        {
            buzzer_stop();
        }
        return;
    }

    /* 当前音还没播完 */
    if (s_elapsed < s_tune[s_index].dur_ms)
    {
        return;
    }

    /* 切到下一个音。用减法而不是清零，避免 tick 大于音符时长时丢掉时间。 */
    s_elapsed = (uint16_t)(s_elapsed - s_tune[s_index].dur_ms);
    s_index++;

    if (s_index >= s_tune_len)
    {
        /* 旋律放完，进入收尾静音 */
        Bsp_Buzzer_Stop();
        s_tail = 1U;
        return;
    }

    Bsp_Buzzer_Tone(s_tune[s_index].freq_hz);
}
