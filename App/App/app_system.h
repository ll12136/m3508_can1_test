/**
 * @file    app_system.h
 * @brief   应用层：系统级入口（初始化 / 异常处理）。
 *
 * 本模块的职责是**把散落在生成文件里的手写代码收拢到一处**。
 *
 * 为什么需要它：
 *   Core/Src/main.c 和 freertos.c 是 CubeMX 生成的。虽然改动写在
 *   USER CODE 段里不会被覆盖，但生成文件里堆太多手写逻辑有个实际坏处 ——
 *   换芯片、重建工程、或者别人接手时，得先去生成文件里翻"哪些是人工加的"。
 *
 *   所以约定：**生成文件里只留一行函数调用**，实现放这里。
 *     main.c       -> App_System_Init()
 *     freertos.c   -> App_System_OnStackOverflow()
 */

#ifndef APP_SYSTEM_H
#define APP_SYSTEM_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 应用层系统初始化。
 *
 * 在 main() 里所有 MX_xxx_Init() 之后、osKernelStart() 之前调用一次。
 * 内部按依赖顺序初始化各板级驱动。
 */
void App_System_Init(void);

/**
 * @brief 栈溢出处理（FreeRTOS 钩子转调这里）。
 *
 * 栈溢出**不会报错**，只会静默踩坏相邻任务的内存，
 * 典型表现就是「某个任务莫名其妙再也不运行了」，极难定位。
 * 这里点亮红灯并停住，便于立刻发现。
 *
 * ⚠️ 本函数**不会返回**。签名必须与 FreeRTOS 的钩子一致。
 *
 * @param task_name  出错的任务名（可能为 NULL）
 */
void App_System_OnStackOverflow(const char *task_name);

/**
 * @brief 系统故障停机。
 *
 * 点亮红灯 + 停住。被 Error_Handler() 之类的路径调用。
 * ⚠️ 本函数**不会返回**。
 */
void App_System_Panic(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SYSTEM_H */
