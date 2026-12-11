#ifndef ROBOT_CONTROL_H_
#define ROBOT_CONTROL_H_

#include "app_config.h"
#include "motor_driver.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * 机械臂状态
 *===========================================================================*/

/* 机械臂末端位姿 (世界坐标系, 单位: mm, rad) */
typedef struct {
    float x, y, z;      /* 末端位置 */
    float roll;         /* 末端旋转角 (rad) */
} arm_pose_t;

/* 关节角度 (rad 或 步数) */
typedef struct {
    float j0, j1, j2, j3;   /* 关节角度 rad */
    int32_t s0, s1, s2, s3; /* 关节步数 */
} arm_joints_t;

/* 机械臂运动状态 */
typedef enum {
    ARM_IDLE = 0,
    ARM_MOVING,
    ARM_GRASPING,
    ARM_RELEASING,
    ARM_ERROR
} arm_state_t;

/*===========================================================================
 * 机械臂控制接口
 *===========================================================================*/

/* 系统初始化 */
void robot_init(void);

/* 逆运动学: 末端位姿 → 关节角度 */
bool arm_ik_solve(const arm_pose_t *target, arm_joints_t *joints);

/* 正运动学: 关节角度 → 末端位姿 (用于验证) */
void arm_fk_solve(const arm_joints_t *joints, arm_pose_t *pose);

/* 移动机械臂到目标位姿 (非阻塞, 启动运动后立即返回) */
void arm_move_to(const arm_pose_t *target);

/* 查询机械臂是否到达目标 */
bool arm_is_arrived(void);

/* 紧急停止 */
void arm_emergency_stop(void);

/* 获取当前关节位置 */
void arm_get_joints(arm_joints_t *joints);

/* 机械臂状态 */
arm_state_t arm_get_state(void);

/* J 指令微调: 把步数增量记入位置账本 */
void arm_report_joint_steps(joint_id_t joint, int32_t steps);

/* 手动回零: 机械臂摆到零位姿态后调用 (无传感器回零方案) */
void arm_home(void);

/*===========================================================================
 * 抓取控制接口
 *===========================================================================*/

/* 执行抓取: K230 直接给出的物体坐标 (mm, 原点为机械臂底座) */
void grasp_from_coords(float x, float y, float z);

/* 使用最近一次 K230 坐标执行抓取; 无数据时返回 false */
bool grasp_latest_k230_target(void);

/* 抓取策略状态机 (CtrlTask 中调用) */
void grasp_state_machine(void);

/* 释放物体 */
void grasp_release(void);

/* 自动抓取主任务：K230坐标 -> 底盘靠近 -> 机械臂抓取 */
void grasp_auto_update(void);

/* 中止当前抓取任务并停止电机 */
void grasp_abort(void);

/* 开启自动抓取（蓝牙 A 命令） */
void grasp_auto_enable(void);

/* 关闭自动抓取并中止当前动作（蓝牙手动命令时自动调用） */
void grasp_auto_disable(void);

/*===========================================================================
 * 固定动作演示 (蓝牙 R 指令) — 全确定性流程, 不依赖 K230/力传感器
 *===========================================================================*/

/* 启动演示: 前进 → 固定点抓取 → 后退带回 → 放置 */
void demo_script_start(void);

/* 演示状态机 (CtrlTask 中每 1ms 调用) */
void demo_script_update(void);

/* 中止演示 (手动指令/停止时自动调用) */
void demo_script_abort(void);

/*===========================================================================
 * 底盘导航接口
 *===========================================================================*/

/* 底盘移动到目标位置 (相对移动: dx mm 向前, dy mm 向右) */
void chassis_move_by(int32_t dx_mm, int32_t dy_mm);

/* 底盘是否到达 */
bool chassis_is_arrived(void);

#endif /* ROBOT_CONTROL_H_ */
