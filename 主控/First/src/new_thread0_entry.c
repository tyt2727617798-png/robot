#include "new_thread0.h"
#include "motor_driver.h"
#include "motor_command.h"
#include "k230_parser.h"
#include "robot_control.h"

extern void watchdog_feed(void);

void new_thread0_entry(void *pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    robot_init();
    motor_command_init();
    k230_init();

    while (1)
    {
        motor_command_t cmd;

        /* 非阻塞接收: 主循环固定 1ms 周期 (编码器采样率 1kHz, 喂狗) */
        if (motor_command_receive(&cmd, 0))
        {
            /* 手动指令禁用自动抓取/固定演示 (AUTO_ENABLE/DEMO/SCRIPT 本身除外) */
            if ((cmd.type != MOTOR_CMD_AUTO_ENABLE) &&
                (cmd.type != MOTOR_CMD_DEMO) &&
                (cmd.type != MOTOR_CMD_SCRIPT))
            {
                grasp_auto_disable();
            }
            motor_command_execute(&cmd);
        }

        chassis_poll_encoders();
        stepper_update();
        grasp_auto_update();
        demo_script_update();           /* 固定动作演示状态机 */
        watchdog_feed();                /* IWDT 喂狗 (OFS0 自动启动, 当前超时约 16s) */
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
