/*===========================================================================
 * FreeRTOS 应用钩子 — 栈溢出检测 (configCHECK_FOR_STACK_OVERFLOW = 2)
 *
 * 当某任务栈溢出被检测到时 (vTaskSwitchContext 检查栈顶哨兵),
 * FreeRTOS 调用本钩子。此时系统状态已不可信:
 *   - 记录溢出任务名到 g_stack_overflow_task, 供调试器查看;
 *   - 触发 BKPT 后进入死循环, 保持现场 (不复位, 便于分析)。
 *
 * 用 J-Link 连接时: 断点会停在 __BKPT 处, 在表达式窗口查看
 * g_stack_overflow_task 即可知道是哪个任务溢出。
 *===========================================================================*/

#include "bsp_api.h"
#include "FreeRTOS.h"
#include "task.h"

volatile const char *g_stack_overflow_task;

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    FSP_PARAMETER_NOT_USED(xTask);

    g_stack_overflow_task = pcTaskName;

    __disable_irq();
    __BKPT(0);

    /* BKPT 未接入调试器时落到 HardFault; 若从 HardFault 返回则停在这里。 */
    for ( ; ; )
    {
    }
}

/*===========================================================================
 * IWDT 独立看门狗 — OFS0 自动启动 (当前超时约 16s: 2048周期/LOCO÷128;
 * 如需更短, 在 e2studio BSP 选项卡把 IWDT Timeout 改 1024、Divisor 改 64,
 * 即约 4s)
 *
 * 刷新序列: 先写 0x00 再写 0xFF 到 IWDTRR。主控制循环每 1ms 调用
 * watchdog_feed(); 任务死锁/中断挂死后 IWDT 硬件复位。
 *===========================================================================*/

void watchdog_init(void)
{
    /* 调试器挂起内核时暂停 IWDT 计数, 避免调试/断点时被复位 */
    R_DEBUG->DBGSTOPCR |= R_DEBUG_DBGSTOPCR_DBGSTOP_IWDT_Msk;
}

void watchdog_feed(void)
{
    R_IWDT->IWDTRR = 0x00U;
    R_IWDT->IWDTRR = 0xFFU;
}
