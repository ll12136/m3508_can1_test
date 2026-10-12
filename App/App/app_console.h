/**
 * @file    app_console.h
 * @brief   应用层：最小串口命令行。
 *
 * 设计目标：**打通接收链路并证明它工作**，不是做功能丰富的 shell。
 * 所以只做 5 条命令，代码量控制在 200 行内。
 *
 * 数据流：
 *   USART1 RX 中断 [bsp_serial] -> 环形缓冲
 *     -> App_Console_Poll()  在任务上下文取字节、组行、分发命令
 *
 * ⚠️ App_Console_Poll() 必须在**任务**里周期调用，不能在中断里。
 */

#ifndef APP_CONSOLE_H
#define APP_CONSOLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 初始化：复位行缓冲、打印命令菜单。在任务启动后调用一次。 */
void App_Console_Init(void);

/**
 * @brief 轮询并处理收到的字节。在任务里周期调用（例如每 5ms）。
 *
 * 每次调用会把环形缓冲里的字节全部取完，不会阻塞。
 * ⚠️ 不要在 1kHz 控制任务里调用 —— 里面可能触发阻塞的串口发送。
 */
void App_Console_Poll(void);

/** 周期日志是否开启（`log on` / `log off` 控制）。默认关。 */
uint8_t App_Console_IsLogOn(void);

/**
 * @brief 定点格式化浮点数为字符串（**不依赖 %f**）。
 *
 * 为什么需要：
 *   本工程用 `--specs=nano.specs`，newlib-nano 为了省空间
 *   **默认砍掉了浮点格式化** —— 直接 printf("%f") 会输出空白。
 *   启用它要给链接器加 `-u _printf_float`（多约 10KB Flash）。
 *
 *   调参场景其实不需要那么多精度，用整数定点就够了，
 *   所以本函数用纯整数运算，既省空间又结果确定。
 *
 * @param buf      输出缓冲（建议 ≥16 字节）
 * @param n        缓冲大小
 * @param v        数值
 * @param decimals 小数位数（0~3）
 * @return 写入的字符数（同 snprintf 语义）
 *
 * 例：App_Console_FmtF(buf, n, 1.2345f, 3) -> "1.234"
 *     App_Console_FmtF(buf, n, -0.5f,  2) -> "-0.50"
 */
int App_Console_FmtF(char *buf, int n, float v, uint8_t decimals);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONSOLE_H */
