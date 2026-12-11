#include "motor_command.h"
#include "motor_driver.h"
#include "robot_control.h"
#include "bt_control.h"
#include "app_config.h"

static QueueHandle_t g_motor_queue;
static StaticQueue_t g_motor_queue_memory;
static uint8_t g_motor_queue_storage[MOTOR_COMMAND_QUEUE_LENGTH * sizeof(motor_command_t)]
        __attribute__((aligned(8)));

bool motor_command_init(void)
{
    if (g_motor_queue != NULL)
    {
        return true;
    }

    g_motor_queue = xQueueCreateStatic(MOTOR_COMMAND_QUEUE_LENGTH,
                                       sizeof(motor_command_t),
                                       g_motor_queue_storage,
                                       &g_motor_queue_memory);
    return (g_motor_queue != NULL);
}

bool motor_command_send(const motor_command_t *cmd)
{
    if ((g_motor_queue == NULL) || (cmd == NULL))
    {
        return false;
    }

    return (pdPASS == xQueueSend(g_motor_queue, cmd, 0U));
}

bool motor_command_receive(motor_command_t *cmd, TickType_t wait)
{
    if ((g_motor_queue == NULL) || (cmd == NULL))
    {
        return false;
    }

    return (pdPASS == xQueueReceive(g_motor_queue, cmd, wait));
}

void motor_command_execute(const motor_command_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    switch (cmd->type)
    {
        case MOTOR_CMD_CHASSIS:
            chassis_set_speed(cmd->left_pct, cmd->right_pct);
            break;

        case MOTOR_CMD_STEPPER:
            if (cmd->joint < JOINT_COUNT)
            {
                stepper_set_target((joint_id_t) cmd->joint,
                                   cmd->steps,
                                   cmd->speed_hz,
                                   cmd->accel);

                /* 把 J 微调的步数增量记入 IK 位置账本 */
                arm_report_joint_steps((joint_id_t) cmd->joint, cmd->steps);
            }
            break;

        case MOTOR_CMD_SERVO:
            if (cmd->servo_action == SERVO_ACTION_ANGLE)
            {
                servo_set_angle(cmd->servo_angle);
            }
            else if (cmd->servo_action == SERVO_ACTION_OPEN)
            {
                servo_grip(false);
            }
            else if (cmd->servo_action == SERVO_ACTION_CLOSE)
            {
                servo_grip(true);
            }
            break;

        case MOTOR_CMD_STOP_ALL:
            chassis_stop();
            arm_emergency_stop();   /* 含急停位置估算 */
            break;

        case MOTOR_CMD_AUTO_ENABLE:
            grasp_auto_enable();
            break;

        case MOTOR_CMD_DEMO:
            grasp_auto_enable();
            bt_notify("AUTO,DEMO");     /* 向遥控端推送演示开始 */
            break;

        case MOTOR_CMD_HOME:
            arm_home();
            break;

        case MOTOR_CMD_SCRIPT:
            demo_script_start();
            break;
    }
}
