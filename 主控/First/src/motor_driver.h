#ifndef MOTOR_DRIVER_H_
#define MOTOR_DRIVER_H_

#include "app_config.h"
#include <stdbool.h>
#include <stdint.h>

/*===========================================================================
 * 步进电机控制 (TMC2209 STEP/DIR 模式, GPT PWM 产生 STEP 脉冲)
 *===========================================================================*/

/* 关节索引 */
typedef enum {
    JOINT_J0 = 0,   /* 底座旋转 (42步进) */
    JOINT_J1 = 1,   /* 肩关节   (35步进) */
    JOINT_J2 = 2,   /* 肘关节   (35步进) */
    JOINT_J3 = 3,   /* 腕关节   (35步进) */
    JOINT_COUNT
} joint_id_t;

/* 步进电机运行状态 */
typedef struct {
    volatile int32_t step_count;     /* 已发出的步数 (ISR 累加) */
    int32_t target_steps;            /* 目标步数 */
    int32_t accel_steps;             /* 加减速阶段步数 */
    uint32_t max_speed_hz;           /* 最大步频 Hz */
    uint32_t accel_rate;             /* 加速度 步/秒² */
    uint32_t period_ticks;           /* 当前 GPT 周期计数值 */
    volatile bool running;           /* 是否正在运动 */
    bool direction;                  /* 当前方向 */
    timer_ctrl_t *p_ctrl;            /* GPT 控制块指针 */
    const timer_cfg_t *p_cfg;        /* GPT 配置指针 */
} stepper_state_t;

/* 初始化所有步进电机 */
void stepper_init(void);

/* 设定关节目标位置 (绝对步数, 相对当前位置) */
void stepper_set_target(joint_id_t joint, int32_t target_relative_steps,
                        uint32_t speed_hz, uint32_t accel);

/* 控制循环调用: 更新加减速曲线 */
void stepper_update(void);

/* 查询关节是否运动完成 */
bool stepper_is_done(joint_id_t joint);

/* 紧急停止所有步进 */
void stepper_emergency_stop(void);

/* 步进当前位置 (步数) */
int32_t stepper_get_position(joint_id_t joint);

/* 重置原点 */
void stepper_set_zero(joint_id_t joint);

/*===========================================================================
 * 夹爪舵机控制 (GPT PWM 50Hz 伺服信号)
 *===========================================================================*/

/* 初始化舵机 */
void servo_init(void);

/* 设定舵机角度 0°~180° */
void servo_set_angle(uint8_t angle);

/* 快速夹紧/松开 (close=true → 0°全闭; close=false → 180°全开) */
void servo_grip(bool close);

/*===========================================================================
 * 底盘电机控制 (TB6612 + 编码器)
 *===========================================================================*/

/* 初始化底盘 */
void chassis_init(void);

/* 设置左右轮速度 (-100 ~ +100, 负=后退) */
void chassis_set_speed(int8_t left_pct, int8_t right_pct);

/* 获取编码器累计脉冲数 */
void chassis_get_encoders(int32_t *left, int32_t *right);

/* 轮询编码器输入，用于状态显示 */
void chassis_poll_encoders(void);

/* 重置编码器 */
void chassis_reset_encoders(void);

/* 底盘紧急停止 */
void chassis_stop(void);

#endif /* MOTOR_DRIVER_H_ */
