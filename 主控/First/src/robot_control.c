#include "robot_control.h"
#include "motor_driver.h"
#include "sensor_driver.h"
#include "k230_parser.h"
#include "bt_control.h"
#include "hal_data.h"
#include <math.h>
#include <string.h>

#define DEG2RAD(d)         ((d) * 3.14159265359f / 180.0f)
#define RAD2DEG(r)         ((r) * 180.0f / 3.14159265359f)

/*===========================================================================
 * 全局状态
 *===========================================================================*/

static arm_state_t g_arm_state = ARM_IDLE;
static arm_pose_t  g_target_pose;
static arm_joints_t g_current_joints;

/* 位置账本: 运动起点/增量 — 急停时按已走步数比例估算实际位置 */
static arm_joints_t g_move_start;
static arm_joints_t g_move_delta;
static bool         g_move_tracked;

/* 各关节减速比 (与 app_config 一致, 用于 步数<->角度 换算) */
static const float g_joint_reduction[JOINT_COUNT] = {
    J0_REDUCTION, J1_REDUCTION, J2_REDUCTION, J3_REDUCTION
};

/* 由步数账本同步弧度值 */
static void joints_sync_rad_from_steps(arm_joints_t *j)
{
    j->j0 = DEG2RAD((float) j->s0 * 360.0f / (STEPS_PER_REV * g_joint_reduction[JOINT_J0]));
    j->j1 = DEG2RAD((float) j->s1 * 360.0f / (STEPS_PER_REV * g_joint_reduction[JOINT_J1]));
    j->j2 = DEG2RAD((float) j->s2 * 360.0f / (STEPS_PER_REV * g_joint_reduction[JOINT_J2]));
    j->j3 = DEG2RAD((float) j->s3 * 360.0f / (STEPS_PER_REV * g_joint_reduction[JOINT_J3]));
}

/* 急停位置估算: start + delta * done/total (整数比例, 无浮点) */
static int32_t estimate_partial(int32_t start_s, int32_t delta_s,
                                int32_t done, int32_t total)
{
    if ((total <= 0) || (done <= 0))
    {
        return start_s;
    }
    if (done >= total)
    {
        return start_s + delta_s;
    }

    return start_s + (int32_t) (((int64_t) delta_s * (int64_t) done) / (int64_t) total);
}

/* GS_GRASP 渐进收紧的持久状态 — 放文件作用域, 以便中止路径复位。
 * (函数内 static 在外部中止后不会复位, 会导致下次抓取从旧角度开始) */
static uint8_t g_grip_angle;
static int     g_grip_iter;
static bool    g_grip_entered;

static void grip_progress_reset(void)
{
    g_grip_entered = false;
    g_grip_iter = 0;
}

/* 角度 → 步数 转换 (考虑减速比和微步) */
#define J0_DEG2STEPS(deg)  ((int32_t)((deg) * STEPS_PER_REV * J0_REDUCTION / 360.0f))
#define J1_DEG2STEPS(deg)  ((int32_t)((deg) * STEPS_PER_REV * J1_REDUCTION / 360.0f))
#define J2_DEG2STEPS(deg)  ((int32_t)((deg) * STEPS_PER_REV * J2_REDUCTION / 360.0f))
#define J3_DEG2STEPS(deg)  ((int32_t)((deg) * STEPS_PER_REV * J3_REDUCTION / 360.0f))

/* 抓取状态机 — 前置声明供 arm_move_to 和 grasp_from_coords 使用 */
typedef enum {
    GS_APPROACH = 0,
    GS_DESCEND,
    GS_GRASP,
    GS_LIFT,
    GS_PLACE,
    GS_RELEASE,
    GS_DONE
} grasp_step_t;

static grasp_step_t g_grasp_step = GS_DONE;

/* K230 auto grasp: move the chassis until the object is inside arm reach,
 * then hand the latest coordinates to the arm grasp state machine. */
typedef enum {
    AUTO_IDLE = 0,
    AUTO_ALIGN,
    AUTO_ALIGN_WAIT,
    AUTO_APPROACH,
    AUTO_APPROACH_WAIT,
    AUTO_GRASP,
    AUTO_PICKING
} grasp_auto_state_t;

static grasp_auto_state_t g_auto_state = AUTO_IDLE;
static float g_auto_target_x;
static float g_auto_target_y;
static float g_auto_target_z;
static uint32_t g_auto_target_serial;
static bool g_grasp_auto_enabled = true;

#define GRASP_AUTO_REACH_MM      (ARM_WORK_RADIUS_MAX - 30.0f)
#define GRASP_AUTO_ALIGN_DEG     6.0f
#define GRASP_AUTO_PWM_PCT       10
#define GRASP_AUTO_TOL_PULSES    5

/*===========================================================================
 * 逆运动学 (4-DOF 几何法)
 *
 * 关节模型:
 *   J0: 底座Yaw旋转 — 绕 Z 轴
 *   J1: 肩Pitch — 在臂平面内
 *   J2: 肘Pitch — 在臂平面内
 *   J3: 腕Roll — 末端旋转
 *
 * 给定末端位置 (x, y, z) 和 roll 角, 解算各关节角度。
 *===========================================================================*/

bool arm_ik_solve(const arm_pose_t *target, arm_joints_t *out)
{
    float x = target->x;
    float y = target->y;
    float z = target->z;
    float roll = target->roll;

    /* 1. J0: 底座旋转角度 */
    out->j0 = atan2f(y, x);

    /* 2. 投影到臂平面 (r = 水平距离) */
    float r = sqrtf(x * x + y * y);

    /* 3. 腕部偏移 (工具长度 L3) */
    float wrist_r = r - ARM_L3_MM * cosf(roll);
    float wrist_z = z - ARM_BASE_HEIGHT_MM - ARM_L3_MM * sinf(roll);

    /* 4. 肩→腕 距离 */
    float d_wrist = sqrtf(wrist_r * wrist_r + wrist_z * wrist_z);

    /* 5. 可达性检查 */
    float l_sum = ARM_L1_MM + ARM_L2_MM;
    float l_diff = fabsf(ARM_L1_MM - ARM_L2_MM);
    if (d_wrist > l_sum || d_wrist < l_diff) {
        return false;  /* 不可达 */
    }

    /* 6. 余弦定理 — J2 (肘关节角度) */
    float cos_j2 = (d_wrist * d_wrist - ARM_L1_MM * ARM_L1_MM
                    - ARM_L2_MM * ARM_L2_MM)
                   / (2.0f * ARM_L1_MM * ARM_L2_MM);
    if (cos_j2 > 1.0f) cos_j2 = 1.0f;
    if (cos_j2 < -1.0f) cos_j2 = -1.0f;
    out->j2 = acosf(cos_j2);  /* 肘下解 (竞赛常用) */

    /* 7. J1 (肩关节角度) */
    float alpha = atan2f(wrist_z, wrist_r);
    float beta  = atan2f(ARM_L2_MM * sinf(out->j2),
                         ARM_L1_MM + ARM_L2_MM * cosf(out->j2));
    out->j1 = alpha - beta;

    /* 8. J3 (腕关节 — 保持末端姿态) */
    out->j3 = roll - (out->j1 + out->j2);

    /* 角度范围检查 (软件限位) */
    if (out->j0 < DEG2RAD(-J0_LIMIT_DEG) || out->j0 > DEG2RAD(J0_LIMIT_DEG))   return false;
    if (out->j1 < DEG2RAD(J1_LIMIT_MIN_DEG) || out->j1 > DEG2RAD(J1_LIMIT_MAX_DEG)) return false;
    if (out->j2 < DEG2RAD(J2_LIMIT_MIN_DEG) || out->j2 > DEG2RAD(J2_LIMIT_MAX_DEG)) return false;
    if (out->j3 < DEG2RAD(-J3_LIMIT_DEG) || out->j3 > DEG2RAD(J3_LIMIT_DEG))   return false;

    /* 9. 角度转步数 */
    float j0_deg = RAD2DEG(out->j0);
    float j1_deg = RAD2DEG(out->j1);
    float j2_deg = RAD2DEG(out->j2);
    float j3_deg = RAD2DEG(out->j3);

    out->s0 = J0_DEG2STEPS(j0_deg);
    out->s1 = J1_DEG2STEPS(j1_deg);
    out->s2 = J2_DEG2STEPS(j2_deg);
    out->s3 = J3_DEG2STEPS(j3_deg);

    return true;
}

/*===========================================================================
 * 正运动学 (验证用)
 *===========================================================================*/

void arm_fk_solve(const arm_joints_t *joints, arm_pose_t *pose)
{
    float r_shoulder = ARM_L1_MM * cosf(joints->j1)
                     + ARM_L2_MM * cosf(joints->j1 + joints->j2)
                     + ARM_L3_MM * cosf(joints->j1 + joints->j2 + joints->j3);

    float z_shoulder = ARM_L1_MM * sinf(joints->j1)
                     + ARM_L2_MM * sinf(joints->j1 + joints->j2)
                     + ARM_L3_MM * sinf(joints->j1 + joints->j2 + joints->j3);

    pose->x = r_shoulder * cosf(joints->j0);
    pose->y = r_shoulder * sinf(joints->j0);
    pose->z = z_shoulder + ARM_BASE_HEIGHT_MM;
    pose->roll = joints->j1 + joints->j2 + joints->j3;
}

/*===========================================================================
 * 机械臂运动控制
 *===========================================================================*/

void robot_init(void)
{
    extern void watchdog_init(void);

    memset(&g_current_joints, 0, sizeof(g_current_joints));
    memset(&g_target_pose, 0, sizeof(g_target_pose));
    g_arm_state = ARM_IDLE;

    /* IWDT 调试挂起暂停 + 由控制循环喂狗 */
    watchdog_init();

    /* Initialize hardware before the control loop can touch it. */
    stepper_init();
    servo_init();
    chassis_init();
    force_sensor_init();
    vl53l1x_init();
}

void arm_move_to(const arm_pose_t *target)
{
    arm_joints_t target_joints;
    if (!arm_ik_solve(target, &target_joints)) {
        g_arm_state = ARM_ERROR;
        g_grasp_step = GS_DONE;
        return;
    }

    memcpy(&g_target_pose, target, sizeof(arm_pose_t));

    /* 计算各关节需要移动的步数 */
    int32_t ds0 = target_joints.s0 - g_current_joints.s0;
    int32_t ds1 = target_joints.s1 - g_current_joints.s1;
    int32_t ds2 = target_joints.s2 - g_current_joints.s2;
    int32_t ds3 = target_joints.s3 - g_current_joints.s3;

    /* 发起异步运动 (四个轴同时动) */
    stepper_set_target(JOINT_J0, ds0, J0_MAX_SPEED_STEPS, J0_ACCEL_STEPS);
    stepper_set_target(JOINT_J1, ds1, J1_MAX_SPEED_STEPS, J1_ACCEL_STEPS);
    stepper_set_target(JOINT_J2, ds2, J2_MAX_SPEED_STEPS, J2_ACCEL_STEPS);
    stepper_set_target(JOINT_J3, ds3, J3_MAX_SPEED_STEPS, J3_ACCEL_STEPS);

    /* 记录运动起点与增量, 供急停时按已走比例估算实际位置 */
    g_move_start = g_current_joints;
    g_move_delta.s0 = ds0;
    g_move_delta.s1 = ds1;
    g_move_delta.s2 = ds2;
    g_move_delta.s3 = ds3;
    g_move_tracked = true;

    g_current_joints = target_joints;  /* 乐观更新 */
    g_arm_state = ARM_MOVING;
}

bool arm_is_arrived(void)
{
    if (g_arm_state != ARM_MOVING) return true;

    bool all_done = stepper_is_done(JOINT_J0)
                 && stepper_is_done(JOINT_J1)
                 && stepper_is_done(JOINT_J2)
                 && stepper_is_done(JOINT_J3);

    if (all_done)
    {
        g_arm_state = ARM_IDLE;
        g_move_tracked = false;
    }
    return all_done;
}

void arm_emergency_stop(void)
{
    /* 运动由 arm_move_to 发起且未完成时, 按各轴已走步数比例估算
     * 实际位置, 修正乐观更新的账本 (无编码器条件下的最佳近似) */
    if (g_move_tracked)
    {
        int32_t total0 = (g_move_delta.s0 < 0) ? -g_move_delta.s0 : g_move_delta.s0;
        int32_t total1 = (g_move_delta.s1 < 0) ? -g_move_delta.s1 : g_move_delta.s1;
        int32_t total2 = (g_move_delta.s2 < 0) ? -g_move_delta.s2 : g_move_delta.s2;
        int32_t total3 = (g_move_delta.s3 < 0) ? -g_move_delta.s3 : g_move_delta.s3;

        g_current_joints.s0 = estimate_partial(g_move_start.s0, g_move_delta.s0,
                                               stepper_get_position(JOINT_J0), total0);
        g_current_joints.s1 = estimate_partial(g_move_start.s1, g_move_delta.s1,
                                               stepper_get_position(JOINT_J1), total1);
        g_current_joints.s2 = estimate_partial(g_move_start.s2, g_move_delta.s2,
                                               stepper_get_position(JOINT_J2), total2);
        g_current_joints.s3 = estimate_partial(g_move_start.s3, g_move_delta.s3,
                                               stepper_get_position(JOINT_J3), total3);

        joints_sync_rad_from_steps(&g_current_joints);
        g_move_tracked = false;
    }

    stepper_emergency_stop();
    g_arm_state = ARM_IDLE;
}

void arm_get_joints(arm_joints_t *joints)
{
    memcpy(joints, &g_current_joints, sizeof(arm_joints_t));
}

arm_state_t arm_get_state(void)
{
    return g_arm_state;
}

/* J 指令微调: 把步数增量记入位置账本 (乐观更新, 与 arm_move_to 一致) */
void arm_report_joint_steps(joint_id_t joint, int32_t steps)
{
    if (joint >= JOINT_COUNT)
    {
        return;
    }

    /* J 微调不走 IK 增量账本, 禁用急停位置估算 */
    g_move_tracked = false;

    switch (joint)
    {
        case JOINT_J0:
            g_current_joints.s0 += steps;
            break;
        case JOINT_J1:
            g_current_joints.s1 += steps;
            break;
        case JOINT_J2:
            g_current_joints.s2 += steps;
            break;
        case JOINT_J3:
            g_current_joints.s3 += steps;
            break;
        default:
            return;
    }

    joints_sync_rad_from_steps(&g_current_joints);
}

/* 手动回零: 先把机械臂摆到零位姿态, 再发 Z 指令。
 * 无回零传感器/限位开关时的简化方案。 */
void arm_home(void)
{
    arm_emergency_stop();

    for (int i = 0; i < JOINT_COUNT; i++)
    {
        stepper_set_zero((joint_id_t) i);
    }

    memset(&g_current_joints, 0, sizeof(g_current_joints));
    g_target_pose.x = 0.0f;
    g_target_pose.y = 0.0f;
    g_target_pose.z = 0.0f;
    g_target_pose.roll = 0.0f;
    g_arm_state = ARM_IDLE;
    g_grasp_step = GS_DONE;
    grip_progress_reset();
}

/*===========================================================================
 * 抓取控制 — 力反馈闭环状态机
 *
 * 状态流转:
 *   IDLE → APPROACH (机械臂移向目标上方)
 *        → DESCEND  (末端下降, VL53L1X 精测距)
 *        → GRASP    (舵机闭合, ADC_B 力反馈)
 *        → LIFT     (提升物体)
 *        → PLACE    (移动到放置位置)
 *        → RELEASE  (舵机松开)
 *        → IDLE
 *===========================================================================*/

static arm_pose_t   g_grasp_target;
static float        g_grasp_object_z;

/* 抓取结果追踪 — 失败自动重试 */
static bool     g_grasp_succeeded;
static uint32_t g_grasp_fail_count;

void grasp_from_coords(float x, float y, float z)
{
    /* K230 已给出物体相对机械臂底座原点的坐标 (mm) */
    g_grasp_object_z = z;
    g_grasp_target.x = x;
    g_grasp_target.y = y;
    g_grasp_target.z = z + GRASP_APPROACH_HEIGHT_MM;  /* 先到物体上方 */
    g_grasp_target.roll = 0.0f;

    g_grasp_succeeded = false;
    g_grasp_step = GS_APPROACH;
    g_arm_state = ARM_GRASPING;
    bt_notify("APPROACH");

    arm_move_to(&g_grasp_target);
}

bool grasp_latest_k230_target(void)
{
    k230_target_t target;
    if (!k230_get_target(&target)) return false;

    grasp_from_coords(target.x, target.y, target.z);
    return true;
}

void grasp_state_machine(void)
{
    switch (g_grasp_step) {
    case GS_APPROACH:
        /* 等待机械臂到达物体上方 */
        if (arm_is_arrived()) {
            g_grasp_step = GS_DESCEND;
            bt_notify("DESCEND");
        }
        break;

    case GS_DESCEND: {
        /* VL53L1X fine distance measurement, slow descent */
        uint16_t dist = vl53l1x_read_mm(VL53_GRIPPER);
        if (dist > 0 && dist < 30) {
            arm_emergency_stop();
            g_grasp_step = GS_GRASP;
            bt_notify("GRASP");
            break;
        }
        if (g_arm_state == ARM_MOVING) break;

        bool sensor_unavailable = (dist == 0);
        float lower_limit = g_grasp_object_z
                          + (sensor_unavailable ? GRASP_LOWER_OFFSET_NO_SENSOR_MM
                                                : GRASP_LOWER_OFFSET_MM);
        if (g_grasp_target.z > lower_limit) {
            g_grasp_target.z -= 10.0f;
            if (g_grasp_target.z < lower_limit) g_grasp_target.z = lower_limit;
            arm_move_to(&g_grasp_target);
        } else {
            g_grasp_step = GS_GRASP;
            bt_notify("GRASP");
        }
        break;
    }
    case GS_GRASP:
        if (arm_is_arrived()) {
            /* 从全开开始, 每 50ms 收紧 5°, 直到力传感器触发。
             * 注意: 不能每周期先 servo_grip(true) 全闭 — 那会导致
             * 舵机在全闭与渐进角度间抖动, 且夹坏物体。
             * 兜底: 力未触发时收到 GRASP_FALLBACK_ANGLE_DEG 也算夹住
             * (阈值未标定也能完成演示); 过载立即停夹视为夹稳。 */
            if (!g_grip_entered) {
                g_grip_entered = true;
                g_grip_iter = 0;
                g_grip_angle = 180;
                servo_set_angle(g_grip_angle);
            }

            if (g_grip_iter % 50 == 0) {  /* 1ms 循环 × 50 = 每 50ms 收紧一次 */
                if (force_sensor_is_overload() || force_sensor_is_grasped()) {
                    g_grip_entered = false;
                    g_grasp_step = GS_LIFT;
                    bt_notify("LIFT");
                } else if (g_grip_angle <= GRASP_FALLBACK_ANGLE_DEG) {
                    g_grip_entered = false;
                    g_grasp_step = GS_LIFT;
                    bt_notify("LIFT,FALLBACK");
                } else if (g_grip_angle > GRASP_MIN_ANGLE_DEG) {
                    g_grip_angle -= GRASP_STEP_DEG;
                    servo_set_angle(g_grip_angle);
                } else {
                    g_grip_entered = false;
                    servo_grip(false);      /* 失败: 重新张开, 供重试 */
                    g_arm_state = ARM_ERROR;
                    g_grasp_step = GS_DONE;
                    bt_notify("GRASP,FAIL");
                }
            }
            g_grip_iter++;
        }
        break;

    case GS_LIFT:
        /* 提起物体 */
        if (arm_is_arrived()) {
            arm_pose_t lift = g_grasp_target;
            lift.z = g_grasp_object_z + GRASP_LIFT_HEIGHT_MM;
            arm_move_to(&lift);
            g_grasp_step = GS_PLACE;
            bt_notify("PLACE");
        }
        break;

    case GS_PLACE:
        /* 移动到放置位置 (PLACE_X/Y/Z 相对机械臂底座, app_config 可调) */
        if (arm_is_arrived()) {
            arm_pose_t place;
            place.x = PLACE_X_MM;
            place.y = PLACE_Y_MM;
            place.z = PLACE_Z_MM;
            place.roll = 0.0f;

            arm_joints_t check_joints;
            if (!arm_ik_solve(&place, &check_joints)) {
                /* 放置点不可达: 原地释放, 保证演示不中断 */
                servo_grip(false);
                g_grasp_step = GS_DONE;
                g_arm_state = ARM_IDLE;
                g_grasp_succeeded = true;
                bt_notify("RELEASE,FALLBACK");
                break;
            }

            arm_move_to(&place);
            g_grasp_step = GS_RELEASE;
            bt_notify("RELEASE");
        }
        break;

    case GS_RELEASE:
        if (arm_is_arrived()) {
            servo_grip(false);  /* 夹爪松开 */
            g_grasp_step = GS_DONE;
            g_arm_state = ARM_IDLE;
            g_grasp_succeeded = true;
            bt_notify("DONE");
        }
        break;

    case GS_DONE:
    default:
        break;
    }
}

void grasp_release(void)
{
    servo_grip(false);
    g_grasp_step = GS_DONE;
    g_arm_state = ARM_IDLE;
    grip_progress_reset();
}

/*===========================================================================
 * 自动抓取主任务: K230 坐标 -> 底盘靠近 -> 机械臂抓取
 *===========================================================================*/

static bool grasp_auto_latest_target(k230_target_t *target)
{
    return k230_get_target(target);
}

static float grasp_auto_distance(const k230_target_t *target)
{
    return sqrtf(target->x * target->x + target->y * target->y);
}

static void grasp_auto_capture(const k230_target_t *target)
{
    g_auto_target_x = target->x;
    g_auto_target_y = target->y;
    g_auto_target_z = target->z;
    g_auto_target_serial = target->update_count;
}

void grasp_auto_update(void)
{
    k230_target_t target;

    if (!g_grasp_auto_enabled)
    {
        return;
    }

    switch (g_auto_state)
    {
    case AUTO_IDLE:
        if (!grasp_auto_latest_target(&target))
        {
            break;
        }
        if (grasp_auto_distance(&target) > GRASP_AUTO_REACH_MM)
        {
            grasp_auto_capture(&target);
            g_auto_state = AUTO_ALIGN;
        }
        break;

    case AUTO_ALIGN:
        if (!grasp_auto_latest_target(&target))
        {
            g_auto_state = AUTO_IDLE;
            break;
        }
        {
            float angle_rad = atan2f(target.x, target.y);
            float angle_deg = RAD2DEG(angle_rad);

            if (fabsf(angle_deg) <= GRASP_AUTO_ALIGN_DEG)
            {
                g_auto_state = AUTO_APPROACH;
                break;
            }

            /* Positive dy_mm turns left; a target on the right needs -dy. */
            float dy_mm = -angle_rad * CHASSIS_TRACK_MM * 0.5f;
            if ((dy_mm > -1.0f) && (dy_mm < 0.0f)) dy_mm = -1.0f;
            if ((dy_mm < 1.0f) && (dy_mm > 0.0f))  dy_mm = 1.0f;

            chassis_move_by(0, (int32_t) dy_mm);
            g_auto_state = AUTO_ALIGN_WAIT;
        }
        break;

    case AUTO_ALIGN_WAIT:
        if (chassis_is_arrived())
        {
            g_auto_state = AUTO_ALIGN;
        }
        break;

    case AUTO_APPROACH:
        if (!grasp_auto_latest_target(&target))
        {
            g_auto_state = AUTO_IDLE;
            break;
        }
        {
            float dist = grasp_auto_distance(&target);
            if (dist <= GRASP_AUTO_REACH_MM + 5.0f)
            {
                g_auto_state = AUTO_GRASP;
                break;
            }

            /* |x| 超出手臂半径时无法通过直行到达, 先旋转对准 */
            if ((target.x * target.x)
                >= (GRASP_AUTO_REACH_MM * GRASP_AUTO_REACH_MM))
            {
                g_auto_state = AUTO_ALIGN;
                break;
            }

            float reach_y = sqrtf(GRASP_AUTO_REACH_MM * GRASP_AUTO_REACH_MM
                                  - target.x * target.x);
            float dx_mm = target.y - reach_y;
            if (dx_mm < -5.0f)
            {
                g_auto_state = AUTO_ALIGN;
                break;
            }
            if (dx_mm < 5.0f)
            {
                g_auto_state = AUTO_GRASP;
                break;
            }

            chassis_move_by((int32_t) dx_mm, 0);
            g_auto_state = AUTO_APPROACH_WAIT;
        }
        break;

    case AUTO_APPROACH_WAIT:
        if (chassis_is_arrived())
        {
            g_auto_state = AUTO_ALIGN;
        }
        break;

    case AUTO_GRASP:
        if (grasp_latest_k230_target())
        {
            g_auto_state = AUTO_PICKING;
        }
        else
        {
            g_auto_state = AUTO_IDLE;
        }
        break;

    case AUTO_PICKING:
        if ((g_grasp_step == GS_DONE) && (g_arm_state != ARM_GRASPING))
        {
            if (g_grasp_succeeded)
            {
                g_grasp_fail_count = 0;
                g_auto_state = AUTO_IDLE;   /* 成功后回待命, 等待下一个目标 */
            }
            else if (g_grasp_fail_count < GRASP_MAX_RETRIES)
            {
                g_grasp_fail_count++;
                bt_notify("RETRY");
                g_auto_state = AUTO_ALIGN;  /* 失败: 重新对准重试 */
            }
            else
            {
                g_grasp_fail_count = 0;
                bt_notify("GIVEUP");
                g_auto_state = AUTO_IDLE;   /* 重试耗尽: 放弃本次目标 */
            }
        }
        break;

    default:
        g_auto_state = AUTO_IDLE;
        break;
    }

    /* Manual grasp_from_coords() must also keep advancing. */
    if ((g_grasp_step != GS_DONE) || (g_arm_state == ARM_GRASPING))
    {
        grasp_state_machine();
    }
}

void grasp_abort(void)
{
    chassis_stop();
    arm_emergency_stop();
    grasp_release();            /* 完全中止才松开夹爪 */
    g_auto_state = AUTO_IDLE;
}

void grasp_auto_enable(void)
{
    g_grasp_auto_enabled = true;
    g_auto_state = AUTO_IDLE;
}

void grasp_auto_disable(void)
{
    g_grasp_auto_enabled = false;
    g_auto_state = AUTO_IDLE;
    g_grasp_step = GS_DONE;
    g_arm_state = ARM_IDLE;
    g_grasp_fail_count = 0;
    chassis_stop();
    arm_emergency_stop();
    grip_progress_reset();      /* 中止后下次抓取重新从全开开始 */

    /* 注意: 不调用 grasp_release() — 手动遥控 (C/S/J/G) 不应松开
     * 已抓取的物体; 只有显式 GO/GC 指令或 grasp_abort() 才动夹爪 */
    demo_script_abort();        /* 手动指令同时中止固定动作演示 */
}

/*===========================================================================
 * 固定动作演示 (R 指令) — 全确定性流程, 不依赖 K230/力传感器:
 *   前进 → 固定点抓取 → 后退带回 → 固定点放置
 *===========================================================================*/

typedef enum {
    SCRIPT_IDLE = 0,
    SCRIPT_FWD_WAIT,
    SCRIPT_APPROACH_WAIT,
    SCRIPT_PICK_WAIT,
    SCRIPT_CLOSE_WAIT,
    SCRIPT_LIFT_WAIT,
    SCRIPT_BACK_WAIT,
    SCRIPT_PLACE_WAIT,
    SCRIPT_OPEN_WAIT
} script_step_t;

static script_step_t g_script_step = SCRIPT_IDLE;
static uint32_t      g_script_delay;

/* 预先 IK 校验的机械臂移动; 失败返回 false (不改变状态) */
static bool script_move_arm(float x, float y, float z)
{
    arm_joints_t joints;
    arm_pose_t   pose = { x, y, z, 0.0f };

    if (!arm_ik_solve(&pose, &joints))
    {
        return false;
    }

    arm_move_to(&pose);
    return true;
}

void demo_script_start(void)
{
    if (SCRIPT_IDLE != g_script_step)
    {
        return;                     /* 已在演示中 */
    }

    /* 关闭自动抓取并中止可能进行中的机械臂运动 */
    g_grasp_auto_enabled = false;
    g_auto_state = AUTO_IDLE;
    g_grasp_step = GS_DONE;
    g_grasp_fail_count = 0;
    grip_progress_reset();
    chassis_stop();
    arm_emergency_stop();

    chassis_reset_encoders();
    chassis_move_by((int32_t) DEMO_FWD_MM, 0);
    g_script_step = SCRIPT_FWD_WAIT;
    bt_notify("SCRIPT,FWD");
}

void demo_script_abort(void)
{
    if (SCRIPT_IDLE == g_script_step)
    {
        return;
    }

    g_script_step = SCRIPT_IDLE;
    chassis_stop();
    bt_notify("SCRIPT,ABORT");
}

void demo_script_update(void)
{
    switch (g_script_step)
    {
    case SCRIPT_IDLE:
        break;

    case SCRIPT_FWD_WAIT:
        if (chassis_is_arrived())
        {
            if (!script_move_arm(DEMO_PICK_X_MM, DEMO_PICK_Y_MM,
                                 DEMO_PICK_Z_MM + DEMO_PICK_APPROACH_Z_OFFSET))
            {
                demo_script_abort();
                bt_notify("SCRIPT,IKFAIL");
                break;
            }
            g_script_step = SCRIPT_APPROACH_WAIT;
            bt_notify("SCRIPT,APPROACH");
        }
        break;

    case SCRIPT_APPROACH_WAIT:
        if (arm_is_arrived())
        {
            if (!script_move_arm(DEMO_PICK_X_MM, DEMO_PICK_Y_MM, DEMO_PICK_Z_MM))
            {
                demo_script_abort();
                bt_notify("SCRIPT,IKFAIL");
                break;
            }
            g_script_step = SCRIPT_PICK_WAIT;
            bt_notify("SCRIPT,PICK");
        }
        break;

    case SCRIPT_PICK_WAIT:
        if (arm_is_arrived())
        {
            servo_set_angle(DEMO_CLOSE_ANGLE_DEG);  /* 固定角度闭合, 不依赖力传感器 */
            g_script_delay = DEMO_CLOSE_HOLD_MS;
            g_script_step = SCRIPT_CLOSE_WAIT;
            bt_notify("SCRIPT,CLOSE");
        }
        break;

    case SCRIPT_CLOSE_WAIT:
        if (g_script_delay > 0)
        {
            g_script_delay--;
            break;
        }
        if (!script_move_arm(DEMO_PICK_X_MM, DEMO_PICK_Y_MM,
                             DEMO_PICK_Z_MM + DEMO_LIFT_Z_OFFSET))
        {
            demo_script_abort();
            bt_notify("SCRIPT,IKFAIL");
            break;
        }
        g_script_step = SCRIPT_LIFT_WAIT;
        bt_notify("SCRIPT,LIFT");
        break;

    case SCRIPT_LIFT_WAIT:
        if (arm_is_arrived())
        {
            chassis_move_by((int32_t) DEMO_RETURN_MM, 0);
            g_script_step = SCRIPT_BACK_WAIT;
            bt_notify("SCRIPT,BACK");
        }
        break;

    case SCRIPT_BACK_WAIT:
        if (chassis_is_arrived())
        {
            if (!script_move_arm(DEMO_PLACE_X_MM, DEMO_PLACE_Y_MM, DEMO_PLACE_Z_MM))
            {
                demo_script_abort();
                bt_notify("SCRIPT,IKFAIL");
                break;
            }
            g_script_step = SCRIPT_PLACE_WAIT;
            bt_notify("SCRIPT,PLACE");
        }
        break;

    case SCRIPT_PLACE_WAIT:
        if (arm_is_arrived())
        {
            servo_grip(false);                  /* 松开 */
            g_script_delay = DEMO_CLOSE_HOLD_MS;
            g_script_step = SCRIPT_OPEN_WAIT;
            bt_notify("SCRIPT,OPEN");
        }
        break;

    case SCRIPT_OPEN_WAIT:
        if (g_script_delay > 0)
        {
            g_script_delay--;
            break;
        }
        g_script_step = SCRIPT_IDLE;
        bt_notify("SCRIPT,DONE");
        break;

    default:
        g_script_step = SCRIPT_IDLE;
        break;
    }
}

/*===========================================================================
 * 底盘导航
 *===========================================================================*/

static int32_t g_chassis_target_left;
static int32_t g_chassis_target_right;

/* dx_mm: 前进距离(mm); dy_mm: 原地旋转弧长(mm), 正值=左转 */
void chassis_move_by(int32_t dx_mm, int32_t dy_mm)
{
    float wheel_circ = 3.14159265359f * CHASSIS_WHEEL_DIAM_MM;
    float rotations = (float)dx_mm / wheel_circ;
    float pulses = rotations * ENCODER_PPR * CHASSIS_GEAR_RATIO;

    float rot_pulses = ((float)dy_mm / wheel_circ) * ENCODER_PPR * CHASSIS_GEAR_RATIO;

    float left_delta  = (float)pulses - rot_pulses;
    float right_delta = (float)pulses + rot_pulses;

    /* Each move starts from the current encoder position. */
    chassis_reset_encoders();
    g_chassis_target_left  = (int32_t) left_delta;
    g_chassis_target_right = (int32_t) right_delta;

    /* Open-loop low PWM; the loop stops when encoders reach the target. */
    int8_t left_pct = (left_delta > 0.0f) ? GRASP_AUTO_PWM_PCT
                     : (left_delta < 0.0f) ? -GRASP_AUTO_PWM_PCT : 0;
    int8_t right_pct = (right_delta > 0.0f) ? GRASP_AUTO_PWM_PCT
                      : (right_delta < 0.0f) ? -GRASP_AUTO_PWM_PCT : 0;
    chassis_set_speed(left_pct, right_pct);
}

bool chassis_is_arrived(void)
{
    int32_t cur_l, cur_r;
    chassis_get_encoders(&cur_l, &cur_r);

    bool l_done = (g_chassis_target_left >= 0)
                ? (cur_l >= g_chassis_target_left - GRASP_AUTO_TOL_PULSES)
                : (cur_l <= g_chassis_target_left + GRASP_AUTO_TOL_PULSES);
    bool r_done = (g_chassis_target_right >= 0)
                ? (cur_r >= g_chassis_target_right - GRASP_AUTO_TOL_PULSES)
                : (cur_r <= g_chassis_target_right + GRASP_AUTO_TOL_PULSES);

    if (l_done && r_done)
    {
        chassis_stop();
        return true;
    }
    return false;
}
