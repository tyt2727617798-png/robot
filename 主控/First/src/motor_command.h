#ifndef MOTOR_COMMAND_H_
#define MOTOR_COMMAND_H_

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"

#define MOTOR_COMMAND_QUEUE_LENGTH (8U)

typedef enum {
    MOTOR_CMD_CHASSIS = 0,
    MOTOR_CMD_STEPPER,
    MOTOR_CMD_SERVO,
    MOTOR_CMD_STOP_ALL,
    MOTOR_CMD_AUTO_ENABLE,      /* 开启自动抓取 (蓝牙 A 指令, 走队列消除跨线程竞争) */
    MOTOR_CMD_HOME,             /* 手动回零 (蓝牙 Z 指令) */
    MOTOR_CMD_DEMO,             /* 一键演示: 开启自动抓取并推送流程状态 (蓝牙 D 指令) */
    MOTOR_CMD_SCRIPT            /* 固定动作演示: 前进-抓取-带回-放置 (蓝牙 R 指令) */
} motor_command_type_t;

typedef enum {
    SERVO_ACTION_ANGLE = 0,
    SERVO_ACTION_OPEN,
    SERVO_ACTION_CLOSE
} servo_action_t;

typedef struct {
    motor_command_type_t type;
    int8_t left_pct;
    int8_t right_pct;
    uint8_t joint;
    uint8_t servo_action;
    uint8_t servo_angle;
    int32_t steps;
    uint32_t speed_hz;
    uint32_t accel;
} motor_command_t;

bool motor_command_init(void);
bool motor_command_send(const motor_command_t *cmd);
bool motor_command_receive(motor_command_t *cmd, TickType_t wait);
void motor_command_execute(const motor_command_t *cmd);

#endif /* MOTOR_COMMAND_H_ */
