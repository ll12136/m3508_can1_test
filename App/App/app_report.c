/**
 * @file    app_report.c
 * @brief   应用层：周期状态上报（走调试串口 -> 电脑）。
 *
 * 启动横幅与命令行在 app_system.c / app_console.c 里，本模块只管周期心跳。
 */

#include "app_report.h"
#include "bsp_serial.h"
#include "app_console.h"

#include "cmsis_os.h"

/* 心跳计数 */
static uint32_t s_tick = 0U;

/* 距上次上报累积的毫秒数 */
static uint32_t s_acc_ms = 0U;

void App_Report_TaskLoop(uint32_t tick_ms)
{
    s_acc_ms += tick_ms;

    if (s_acc_ms < APP_REPORT_PERIOD_MS)
    {
        return;
    }
    s_acc_ms = 0U;
    s_tick++;

    /* `log off` 之后停止周期输出，方便看命令的响应。
     * uptime 仍然照常累加，所以 log on 之后时间是对的。 */
    if (!App_Console_IsLogOn())
    {
        return;
    }

    Bsp_Serial_Printf("[dbg] tick=%lu  uptime=%lus\r\n",
                      (unsigned long)s_tick,
                      (unsigned long)(s_tick * (APP_REPORT_PERIOD_MS / 1000U)));
}
