#include "motor_driver.h"
#include "hal_data.h"
#include "r_gpt.h"
#include <math.h>
#include <string.h>

/*===========================================================================
 * 步进电机驱动 — GPT PWM 产生 STEP 脉冲 (TMC2209 STEP/DIR 模式)
 *===========================================================================*/

#define GPT_COUNT_HZ         250000000U  /* GPT counter clock = PCLKD = 1GHz / 4 */

/* TB6612 works best in the 10-25 kHz PWM range. */
#define CHASSIS_PWM_FREQ_HZ       20000U
#define CHASSIS_PWM_PERIOD_COUNTS (GPT_COUNT_HZ / CHASSIS_PWM_FREQ_HZ)

static stepper_state_t g_stepper[JOINT_COUNT];

/* FSP 生成的外部 GPT 实例 (hal_data.h 声明) */
extern gpt_instance_ctrl_t g_timer0_ctrl;
extern const timer_cfg_t   g_timer0_cfg;
extern gpt_instance_ctrl_t g_timer1_ctrl;
extern const timer_cfg_t   g_timer1_cfg;
extern gpt_instance_ctrl_t g_timer2_ctrl;
extern const timer_cfg_t   g_timer2_cfg;
extern gpt_instance_ctrl_t g_timer3_ctrl;
extern const timer_cfg_t   g_timer3_cfg;

/* 各关节参数 */
static const struct {
    float reduction;
    uint32_t max_speed;
    uint32_t accel;
    timer_ctrl_t *p_ctrl;
    const timer_cfg_t *p_cfg;
    gpt_io_pin_t output_pin;
    void (*callback)(timer_callback_args_t *);
} g_joint_cfg[JOINT_COUNT] = {
    [JOINT_J0] = { J0_REDUCTION, J0_MAX_SPEED_STEPS, J0_ACCEL_STEPS,
                   (timer_ctrl_t *)&g_timer0_ctrl, &g_timer0_cfg,
                   GPT_IO_PIN_GTIOCA, NULL },
    [JOINT_J1] = { J1_REDUCTION, J1_MAX_SPEED_STEPS, J1_ACCEL_STEPS,
                   (timer_ctrl_t *)&g_timer1_ctrl, &g_timer1_cfg,
                   GPT_IO_PIN_GTIOCA, NULL },
    [JOINT_J2] = { J2_REDUCTION, J2_MAX_SPEED_STEPS, J2_ACCEL_STEPS,
                   (timer_ctrl_t *)&g_timer2_ctrl, &g_timer2_cfg,
                   GPT_IO_PIN_GTIOCA, NULL },
    [JOINT_J3] = { J3_REDUCTION, J3_MAX_SPEED_STEPS, J3_ACCEL_STEPS,
                   (timer_ctrl_t *)&g_timer3_ctrl, &g_timer3_cfg,
                   GPT_IO_PIN_GTIOCB, NULL },
};

/* 通用步进回调 — 计数并检测到位 */
static void stepper_cb_j0(timer_callback_args_t *p_args) {
    FSP_PARAMETER_NOT_USED(p_args);
    stepper_state_t *s = &g_stepper[JOINT_J0];
    s->step_count++;
    if (s->step_count >= s->target_steps) {
        R_GPT_Stop((timer_ctrl_t *)&g_timer0_ctrl);
        s->running = false;
    }
}
static void stepper_cb_j1(timer_callback_args_t *p_args) {
    FSP_PARAMETER_NOT_USED(p_args);
    stepper_state_t *s = &g_stepper[JOINT_J1];
    s->step_count++;
    if (s->step_count >= s->target_steps) {
        R_GPT_Stop((timer_ctrl_t *)&g_timer1_ctrl);
        s->running = false;
    }
}
static void stepper_cb_j2(timer_callback_args_t *p_args) {
    FSP_PARAMETER_NOT_USED(p_args);
    stepper_state_t *s = &g_stepper[JOINT_J2];
    s->step_count++;
    if (s->step_count >= s->target_steps) {
        R_GPT_Stop((timer_ctrl_t *)&g_timer2_ctrl);
        s->running = false;
    }
}
static void stepper_cb_j3(timer_callback_args_t *p_args) {
    FSP_PARAMETER_NOT_USED(p_args);
    stepper_state_t *s = &g_stepper[JOINT_J3];
    s->step_count++;
    if (s->step_count >= s->target_steps) {
        R_GPT_Stop((timer_ctrl_t *)&g_timer3_ctrl);
        s->running = false;
    }
}

void stepper_init(void)
{
    void (*cbs[])(timer_callback_args_t *) = {
        stepper_cb_j0, stepper_cb_j1, stepper_cb_j2, stepper_cb_j3
    };

    for (int i = 0; i < JOINT_COUNT; i++) {
        memset(&g_stepper[i], 0, sizeof(stepper_state_t));
        g_stepper[i].p_ctrl = g_joint_cfg[i].p_ctrl;
        g_stepper[i].p_cfg  = g_joint_cfg[i].p_cfg;

        fsp_err_t err = R_GPT_Open(g_joint_cfg[i].p_ctrl,
                                   (timer_cfg_t const *)g_joint_cfg[i].p_cfg);
        if (FSP_SUCCESS != err) continue;

        R_GPT_CallbackSet(g_joint_cfg[i].p_ctrl, cbs[i], NULL, NULL);

        /* 不需要显式设置占空比: R_GPT_PeriodSet() 在 PERIODIC 模式下
         * 每次调用都会自动把 GTCCR 设为周期的 50% (STEP 方波)。 */
    }

    /* DIR 引脚配置 */
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_J0_DIR, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_J1_DIR, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_J2_DIR, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_J3_DIR, IOPORT_CFG_PORT_DIRECTION_OUTPUT);

    /* MS1/MS2 双高 = 16 微步, 与 MICROSTEPS 保持一致 */
    const bsp_io_port_pin_t ms1[JOINT_COUNT] =
        { PIN_J0_MS1, PIN_J1_MS1, PIN_J2_MS1, PIN_J3_MS1 };
    const bsp_io_port_pin_t ms2[JOINT_COUNT] =
        { PIN_J0_MS2, PIN_J1_MS2, PIN_J2_MS2, PIN_J3_MS2 };
    for (int i = 0; i < JOINT_COUNT; i++) {
        R_IOPORT_PinCfg(&g_ioport_ctrl, ms1[i], IOPORT_CFG_PORT_DIRECTION_OUTPUT);
        R_IOPORT_PinCfg(&g_ioport_ctrl, ms2[i], IOPORT_CFG_PORT_DIRECTION_OUTPUT);
        R_IOPORT_PinWrite(&g_ioport_ctrl, ms1[i], BSP_IO_LEVEL_HIGH);
        R_IOPORT_PinWrite(&g_ioport_ctrl, ms2[i], BSP_IO_LEVEL_HIGH);
    }
}

void stepper_set_target(joint_id_t joint, int32_t target_relative_steps,
                        uint32_t speed_hz, uint32_t accel)
{
    if (joint >= JOINT_COUNT) return;
    stepper_state_t *s = &g_stepper[joint];
    timer_ctrl_t *p_ctrl = g_joint_cfg[joint].p_ctrl;

    if (target_relative_steps == 0) {
        R_GPT_Stop(p_ctrl);
        s->running = false;
        s->target_steps = 0;
        s->step_count = 0;
        return;
    }

    bool dir = (target_relative_steps > 0);
    bsp_io_port_pin_t dir_pin;
    switch (joint) {
        case JOINT_J0: dir_pin = PIN_J0_DIR; break;
        case JOINT_J1: dir_pin = PIN_J1_DIR; break;
        case JOINT_J2: dir_pin = PIN_J2_DIR; break;
        case JOINT_J3: dir_pin = PIN_J3_DIR; break;
        default: return;
    }
    R_IOPORT_PinWrite(&g_ioport_ctrl, dir_pin,
                      dir ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);

    int32_t abs_steps = (target_relative_steps > 0)
                        ? target_relative_steps : -target_relative_steps;
    s->target_steps = abs_steps;
    s->max_speed_hz = speed_hz;
    s->accel_rate   = accel;
    s->step_count   = 0;
    s->direction    = dir;

    uint32_t start_hz = 200;
    if (start_hz > speed_hz) start_hz = speed_hz;
    s->period_ticks = GPT_COUNT_HZ / start_hz;

    /* Distance needed to ramp from start_hz to speed_hz at constant accel. */
    uint64_t accel64 = (accel > 0U) ? accel : 1U;
    uint64_t ramp_num = (uint64_t) speed_hz * speed_hz
                        - (uint64_t) start_hz * start_hz;
    uint64_t ramp_den = 2ULL * accel64;
    uint32_t ramp_steps = (uint32_t) (ramp_num / ramp_den);
    if (ramp_steps > (uint32_t) INT32_MAX)
    {
        ramp_steps = (uint32_t) INT32_MAX;
    }
    s->accel_steps = (int32_t) ramp_steps;

    R_GPT_Stop(p_ctrl);
    R_GPT_Reset(p_ctrl);
    R_GPT_PeriodSet(p_ctrl, s->period_ticks);
    s->running = true;
    R_GPT_Start(p_ctrl);
}

void stepper_update(void)
{
    for (int i = 0; i < JOINT_COUNT; i++) {
        stepper_state_t *s = &g_stepper[i];
        if (!s->running) continue;

        timer_ctrl_t *p_ctrl = g_joint_cfg[i].p_ctrl;
        int32_t remaining = s->target_steps - s->step_count;
        if (remaining <= 0) {
            R_GPT_Stop(p_ctrl);
            s->running = false;
            continue;
        }

        uint32_t cs = (uint32_t)s->step_count;
        uint32_t v0 = (s->max_speed_hz < 200U) ? s->max_speed_hz : 200U;
        uint32_t accel = (s->accel_rate > 0U) ? s->accel_rate : 1U;
        int32_t ramp_steps = s->accel_steps;
        if (ramp_steps > (s->target_steps / 2))
        {
            ramp_steps = s->target_steps / 2;
        }

        uint32_t dist_to_edge = (cs < (uint32_t) remaining)
                              ? cs : (uint32_t) remaining;
        if ((uint32_t) ramp_steps < dist_to_edge)
        {
            dist_to_edge = (uint32_t) ramp_steps;
        }

        uint64_t hz2 = (uint64_t) v0 * v0
                     + 2ULL * accel * dist_to_edge;
        uint32_t target_hz = (uint32_t) sqrt((double) hz2);
        if (target_hz < v0) target_hz = v0;
        if (target_hz > s->max_speed_hz) target_hz = s->max_speed_hz;

        uint32_t new_period = GPT_COUNT_HZ / target_hz;
        if (new_period < 2) new_period = 2;
        R_GPT_PeriodSet(p_ctrl, new_period);
        s->period_ticks = new_period;
    }
}

bool stepper_is_done(joint_id_t joint)
{
    if (joint >= JOINT_COUNT) return true;
    return !g_stepper[joint].running;
}

void stepper_emergency_stop(void)
{
    for (int i = 0; i < JOINT_COUNT; i++) {
        R_GPT_Stop(g_joint_cfg[i].p_ctrl);
        g_stepper[i].running = false;
    }
}

int32_t stepper_get_position(joint_id_t joint)
{
    if (joint >= JOINT_COUNT) return 0;
    return g_stepper[joint].step_count;
}

void stepper_set_zero(joint_id_t joint)
{
    if (joint >= JOINT_COUNT) return;
    g_stepper[joint].step_count = 0;
}

/*===========================================================================
 * 夹爪舵机 — PB06 / GPT9 GTIOCA (g_timer6)
 *
 * 启用 PWM 舵机:
 *   1. FSP 已添加 "Timer on GPT", 实例名 g_timer6, channel 9
 *   2. GTIOCA 输出使能, 周期模式, 50 Hz
 *   3. SERVO_PWM_ENABLED 保持 1，直接编译
 *===========================================================================*/

#define SERVO_PWM_ENABLED 1

#if SERVO_PWM_ENABLED

extern gpt_instance_ctrl_t g_timer6_ctrl;
extern const timer_cfg_t   g_timer6_cfg;

#define SERVO_PERIOD_TICKS     (GPT_COUNT_HZ / 50U)   /* 20ms / 50Hz */
#define SERVO_DUTY_MIN_PERCENT 2.5f                   /* 0.5ms 脉宽 */
#define SERVO_DUTY_MAX_PERCENT 12.5f                  /* 2.5ms 脉宽 */

void servo_init(void)
{
    fsp_err_t err = R_GPT_Open((timer_ctrl_t *)&g_timer6_ctrl,
                               (timer_cfg_t const *)&g_timer6_cfg);
    if (FSP_SUCCESS != err)
    {
        return;
    }

    R_GPT_PeriodSet((timer_ctrl_t *)&g_timer6_ctrl, SERVO_PERIOD_TICKS);
    servo_set_angle(90);
    R_GPT_Start((timer_ctrl_t *)&g_timer6_ctrl);
}

void servo_set_angle(uint8_t angle)
{
    if (angle > 180U)
    {
        angle = 180U;
    }

    float percent = SERVO_DUTY_MIN_PERCENT
                    + (SERVO_DUTY_MAX_PERCENT - SERVO_DUTY_MIN_PERCENT)
                      * (float) angle / 180.0f;
    uint32_t duty = (uint32_t) ((float) SERVO_PERIOD_TICKS * percent / 100.0f);

    R_GPT_DutyCycleSet((timer_ctrl_t *)&g_timer6_ctrl,
                       duty,
                       (gpt_io_pin_t) GPT_IO_PIN_GTIOCA);
}

void servo_grip(bool close)
{
    servo_set_angle(close ? 0U : 180U);
}

#else

void servo_init(void)
{
}

void servo_set_angle(uint8_t angle)
{
    (void)angle;
}

void servo_grip(bool close)
{
    (void)close;
}

#endif /* SERVO_PWM_ENABLED */

/*===========================================================================
 * 底盘驱动 (TB6612 + 编码器轮询)
 *===========================================================================*/

extern gpt_instance_ctrl_t g_timer4_ctrl;
extern const timer_cfg_t   g_timer4_cfg;
extern gpt_instance_ctrl_t g_timer5_ctrl;
extern const timer_cfg_t   g_timer5_cfg;

static volatile int32_t g_enc_left_count;
static volatile int32_t g_enc_right_count;
static bool g_chassis_pwm_l_ready;
static bool g_chassis_pwm_r_ready;

/* 编码器轮询 — 由 1ms 控制循环调用, 可靠计数上限约 400~500 边沿/秒
 * (对应约 1.2 圈/秒轮速, 远高于本车实际车速; 如需更高速度改用 GPT 捕获) */
static void encoder_poll(void)
{
    static bsp_io_level_t prev_a_l = BSP_IO_LEVEL_LOW;
    static bsp_io_level_t prev_a_r = BSP_IO_LEVEL_LOW;

    bsp_io_level_t a_l, b_l, a_r, b_r;
    R_IOPORT_PinRead(&g_ioport_ctrl, PIN_ENC_L_A, &a_l);
    R_IOPORT_PinRead(&g_ioport_ctrl, PIN_ENC_L_B, &b_l);
    R_IOPORT_PinRead(&g_ioport_ctrl, PIN_ENC_R_A, &a_r);
    R_IOPORT_PinRead(&g_ioport_ctrl, PIN_ENC_R_B, &b_r);

    if (a_l != prev_a_l && a_l == BSP_IO_LEVEL_HIGH) {
        g_enc_left_count += (b_l == BSP_IO_LEVEL_HIGH) ? 1 : -1;
    }
    if (a_r != prev_a_r && a_r == BSP_IO_LEVEL_HIGH) {
        g_enc_right_count += (b_r == BSP_IO_LEVEL_HIGH) ? 1 : -1;
    }
    prev_a_l = a_l;
    prev_a_r = a_r;
}

static bool chassis_timer_init(timer_ctrl_t *p_ctrl, const timer_cfg_t *p_cfg)
{
    fsp_err_t err = R_GPT_Open(p_ctrl, p_cfg);
    if ((FSP_SUCCESS != err) && (FSP_ERR_ALREADY_OPEN != err))
    {
        return false;
    }

    err = R_GPT_PeriodSet(p_ctrl, CHASSIS_PWM_PERIOD_COUNTS);
    if (FSP_SUCCESS != err)
    {
        return false;
    }

    err = R_GPT_DutyCycleSet(p_ctrl, 0, GPT_IO_PIN_GTIOCA);
    if (FSP_SUCCESS != err)
    {
        return false;
    }

    return (FSP_SUCCESS == R_GPT_Start(p_ctrl));
}

void chassis_init(void)
{
    /* pin_data.c maps P403/P415 to IOPORT_PERIPHERAL_GPT1. That is the
     * official RA8P1 PSEL group for GPT0 GTIOC0A/GPT3 GTIOC3A on these pins,
     * so do not override it with the GPT0/GPT3 channel names at runtime. */
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_TB6612_AIN1, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_TB6612_AIN2, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_TB6612_BIN1, IOPORT_CFG_PORT_DIRECTION_OUTPUT);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_TB6612_BIN2, IOPORT_CFG_PORT_DIRECTION_OUTPUT);

    g_chassis_pwm_l_ready = chassis_timer_init((timer_ctrl_t *)&g_timer4_ctrl,
                                               (timer_cfg_t const *)&g_timer4_cfg);
    g_chassis_pwm_r_ready = chassis_timer_init((timer_ctrl_t *)&g_timer5_ctrl,
                                               (timer_cfg_t const *)&g_timer5_cfg);

    g_enc_left_count  = 0;
    g_enc_right_count = 0;
}

void chassis_poll_encoders(void)
{
    encoder_poll();
}

static uint32_t chassis_pwm_duty(int32_t pct)
{
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    return (uint32_t)((CHASSIS_PWM_PERIOD_COUNTS * (uint32_t)pct) / 100U);
}

void chassis_set_speed(int8_t left_pct, int8_t right_pct)
{
    if (g_chassis_pwm_l_ready) {
        if (left_pct >= 0) {
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN1, BSP_IO_LEVEL_HIGH);
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN2, BSP_IO_LEVEL_LOW);
            R_GPT_DutyCycleSet((timer_ctrl_t *)&g_timer4_ctrl,
                               chassis_pwm_duty(left_pct),
                               (gpt_io_pin_t)(GPT_IO_PIN_GTIOCA));
        } else {
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN1, BSP_IO_LEVEL_LOW);
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN2, BSP_IO_LEVEL_HIGH);
            R_GPT_DutyCycleSet((timer_ctrl_t *)&g_timer4_ctrl,
                               chassis_pwm_duty(-left_pct),
                               (gpt_io_pin_t)(GPT_IO_PIN_GTIOCA));
        }
    } else {
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN1, BSP_IO_LEVEL_LOW);
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_AIN2, BSP_IO_LEVEL_LOW);
    }

    if (g_chassis_pwm_r_ready) {
        if (right_pct >= 0) {
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN1, BSP_IO_LEVEL_HIGH);
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN2, BSP_IO_LEVEL_LOW);
            R_GPT_DutyCycleSet((timer_ctrl_t *)&g_timer5_ctrl,
                               chassis_pwm_duty(right_pct),
                               (gpt_io_pin_t)(GPT_IO_PIN_GTIOCA));
        } else {
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN1, BSP_IO_LEVEL_LOW);
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN2, BSP_IO_LEVEL_HIGH);
            R_GPT_DutyCycleSet((timer_ctrl_t *)&g_timer5_ctrl,
                               chassis_pwm_duty(-right_pct),
                               (gpt_io_pin_t)(GPT_IO_PIN_GTIOCA));
        }
    } else {
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN1, BSP_IO_LEVEL_LOW);
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_TB6612_BIN2, BSP_IO_LEVEL_LOW);
    }
}

void chassis_get_encoders(int32_t *left, int32_t *right)
{
    if (left)  *left  = g_enc_left_count;
    if (right) *right = g_enc_right_count;
}

void chassis_reset_encoders(void)
{
    g_enc_left_count  = 0;
    g_enc_right_count = 0;
}

void chassis_stop(void)
{
    chassis_set_speed(0, 0);
}
