#include "bt_control.h"
#include "hal_data.h"
#include "motor_command.h"
#include "motor_driver.h"
#include "robot_control.h"
#include "sensor_driver.h"
#include "app_config.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#define BT_RX_RING_SIZE (128U)
#define BT_TX_RING_SIZE (256U)
#define BT_LINE_MAX     (80U)

static uint8_t g_bt_rx[BT_RX_RING_SIZE];
static volatile uint16_t g_bt_rx_head;
static volatile uint16_t g_bt_rx_tail;

static uint8_t g_bt_tx[BT_TX_RING_SIZE];
static volatile uint16_t g_bt_tx_head;
static volatile uint16_t g_bt_tx_tail;
static volatile bool g_bt_tx_busy;
static uint8_t g_bt_tx_byte;

static char g_bt_line[BT_LINE_MAX];
static uint16_t g_bt_line_len;

static void bt_tx_pump(void);
static void bt_reply(const char *text);

void bt_uart_callback(uart_callback_args_t *p_args)
{
    if (UART_EVENT_RX_CHAR == p_args->event)
    {
        uint16_t next = (uint16_t) ((g_bt_rx_head + 1U) % BT_RX_RING_SIZE);

        if (next != g_bt_rx_tail)
        {
            g_bt_rx[g_bt_rx_head] = (uint8_t) p_args->data;
            g_bt_rx_head = next;
        }
    }
    else if (UART_EVENT_TX_COMPLETE == p_args->event)
    {
        g_bt_tx_busy = false;
    }
}

void bt_control_init(void)
{
    g_bt_rx_head = 0U;
    g_bt_rx_tail = 0U;
    g_bt_tx_head = 0U;
    g_bt_tx_tail = 0U;
    g_bt_tx_busy = false;
    g_bt_line_len = 0U;
    g_bt_line[0] = '\0';

    if (FSP_SUCCESS != R_SCI_B_UART_Open(&g_uart_bt_ctrl, &g_uart_bt_cfg))
    {
        return;
    }
}

static bool bt_tx_push(uint8_t byte)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint16_t next = (uint16_t) ((g_bt_tx_head + 1U) % BT_TX_RING_SIZE);
    if (next == g_bt_tx_tail)
    {
        __set_PRIMASK(primask);
        return false;
    }

    g_bt_tx[g_bt_tx_head] = byte;
    g_bt_tx_head = next;
    __set_PRIMASK(primask);
    return true;
}

static void bt_reply(const char *text)
{
    if (text == NULL)
    {
        return;
    }

    while (*text != '\0')
    {
        if (!bt_tx_push((uint8_t) *text))
        {
            return;
        }
        text++;
    }

    bt_tx_push((uint8_t) '\r');
    bt_tx_push((uint8_t) '\n');
}

void bt_notify(const char *text)
{
    /* 与 bt_reply 相同实现, 但允许控制任务跨任务调用。
     * bt_tx_push 以关中断作临界区, 单核下天然互斥, 两个任务安全共用 TX 环。 */
    if (text == NULL)
    {
        return;
    }

    while (*text != '\0')
    {
        if (!bt_tx_push((uint8_t) *text))
        {
            return;
        }
        text++;
    }

    bt_tx_push((uint8_t) '\r');
    bt_tx_push((uint8_t) '\n');
}

static void bt_tx_pump(void)
{
    if (g_bt_tx_busy || (g_bt_tx_head == g_bt_tx_tail))
    {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_bt_tx_byte = g_bt_tx[g_bt_tx_tail];
    g_bt_tx_tail = (uint16_t) ((g_bt_tx_tail + 1U) % BT_TX_RING_SIZE);
    __set_PRIMASK(primask);

    g_bt_tx_busy = true;
    if (FSP_SUCCESS != R_SCI_B_UART_Write(&g_uart_bt_ctrl, &g_bt_tx_byte, 1U))
    {
        g_bt_tx_busy = false;
    }
}

static bool bt_rx_pop(uint8_t *byte)
{
    if (g_bt_rx_head == g_bt_rx_tail)
    {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *byte = g_bt_rx[g_bt_rx_tail];
    g_bt_rx_tail = (uint16_t) ((g_bt_rx_tail + 1U) % BT_RX_RING_SIZE);
    __set_PRIMASK(primask);
    return true;
}

static void bt_upper_line(char *line)
{
    for (size_t i = 0; line[i] != '\0'; i++)
    {
        if ((line[i] >= 'a') && (line[i] <= 'z'))
        {
            line[i] = (char) (line[i] - 'a' + 'A');
        }
    }
}

/*===========================================================================
 * 轻量整数解析/格式化 — 替代 sscanf/snprintf
 *
 * newlib 的 stdio (sscanf/snprintf) 在栈上开销大, 已全部移除。
 * 这些函数只用局部小数组, 开启栈溢出检查后任务栈占用保持在最低。
 *===========================================================================*/

static bool bt_parse_s32(const char **pp, int32_t *out)
{
    const char *p = *pp;

    while ((' ' == *p) || ('\t' == *p))
    {
        p++;
    }

    bool neg = false;
    if ('-' == *p)
    {
        neg = true;
        p++;
    }
    else if ('+' == *p)
    {
        p++;
    }

    if ((*p < '0') || (*p > '9'))
    {
        return false;
    }

    int64_t v = 0;
    while ((*p >= '0') && (*p <= '9'))
    {
        v = (v * 10) + (int64_t) (*p - '0');
        p++;
        if (v > 2147483648LL)
        {
            break;
        }
    }
    while ((*p >= '0') && (*p <= '9'))
    {
        p++;                        /* 超出范围: 跳过剩余数字 */
    }

    if (neg)
    {
        *out = (v >= 2147483648LL) ? INT32_MIN : (int32_t) (-v);
    }
    else
    {
        *out = (v >= 2147483647LL) ? INT32_MAX : (int32_t) v;
    }

    *pp = p;
    return true;
}

static bool bt_parse_u32(const char **pp, uint32_t *out)
{
    const char *p = *pp;

    while ((' ' == *p) || ('\t' == *p))
    {
        p++;
    }
    if ('+' == *p)
    {
        p++;
    }

    if ((*p < '0') || (*p > '9'))
    {
        return false;
    }

    uint64_t v = 0;
    while ((*p >= '0') && (*p <= '9'))
    {
        v = (v * 10) + (uint64_t) (*p - '0');
        p++;
        if (v > 4294967295ULL)
        {
            break;
        }
    }
    while ((*p >= '0') && (*p <= '9'))
    {
        p++;
    }

    *out = (v > 4294967295ULL) ? UINT32_MAX : (uint32_t) v;
    *pp = p;
    return true;
}

/* 十进制格式化, 返回写入字符数 (正确处理 INT32_MIN) */
static int bt_fmt_s32(char *dst, int32_t v)
{
    char tmp[12];
    int  n = 0;

    bool     neg = (v < 0);
    uint32_t u   = neg ? ((uint32_t) (-(v + 1)) + 1U) : (uint32_t) v;

    do
    {
        tmp[n++] = (char) ('0' + (u % 10U));
        u /= 10U;
    } while (0U != u);

    int i = 0;
    if (neg)
    {
        dst[i++] = '-';
    }
    while (n > 0)
    {
        dst[i++] = tmp[--n];
    }

    return i;
}

static int bt_fmt_u32(char *dst, uint32_t u)
{
    char tmp[11];
    int  n = 0;

    do
    {
        tmp[n++] = (char) ('0' + (u % 10U));
        u /= 10U;
    } while (0U != u);

    int i = 0;
    while (n > 0)
    {
        dst[i++] = tmp[--n];
    }

    return i;
}

/* "C,%d,%d" */
static bool bt_parse_C(const char *line, int32_t *left, int32_t *right)
{
    const char *p = line;

    if ('C' != *p++)
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }
    if (!bt_parse_s32(&p, left))
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }

    return bt_parse_s32(&p, right);
}

/* "J,%u,%d,%u,%u" */
static bool bt_parse_J(const char *line, uint32_t *joint, int32_t *steps,
                       uint32_t *speed_hz, uint32_t *accel)
{
    const char *p = line;

    if ('J' != *p++)
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }
    if (!bt_parse_u32(&p, joint))
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }
    if (!bt_parse_s32(&p, steps))
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }
    if (!bt_parse_u32(&p, speed_hz))
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }

    return bt_parse_u32(&p, accel);
}

/* "G,%u" */
static bool bt_parse_G(const char *line, uint32_t *angle)
{
    const char *p = line;

    if ('G' != *p++)
    {
        return false;
    }
    if (',' != *p++)
    {
        return false;
    }

    return bt_parse_u32(&p, angle);
}

/* 状态上报: P,enc_l,enc_r,s0,s1,s2,s3,force */
static void bt_reply_position(void)
{
    int32_t enc_l = 0;
    int32_t enc_r = 0;
    char    buf[80];
    int     n = 0;

    chassis_get_encoders(&enc_l, &enc_r);

    buf[n++] = 'P';
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], enc_l);
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], enc_r);
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], stepper_get_position(JOINT_J0));
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], stepper_get_position(JOINT_J1));
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], stepper_get_position(JOINT_J2));
    buf[n++] = ',';
    n += bt_fmt_s32(&buf[n], stepper_get_position(JOINT_J3));
    buf[n++] = ',';
    n += bt_fmt_u32(&buf[n], force_sensor_read_avg());  /* 力传感器读数, 标定用 */
    buf[n] = '\0';

    bt_reply(buf);
}

/* 栈高水位上报: H,thread0_min_free_bytes,thread1_min_free_bytes */
static void bt_reply_stack_watermarks(void)
{
    extern TaskHandle_t new_thread0;
    extern TaskHandle_t new_thread1;

    char buf[80];
    int  n = 0;

    buf[n++] = 'H';
    buf[n++] = ',';
    n += bt_fmt_u32(&buf[n],
                    (uint32_t) uxTaskGetStackHighWaterMark(new_thread0) * 4U);
    buf[n++] = ',';
    n += bt_fmt_u32(&buf[n],
                    (uint32_t) uxTaskGetStackHighWaterMark(new_thread1) * 4U);
    buf[n] = '\0';

    bt_reply(buf);
}

static void bt_handle_line(char *line)
{
    if ((line == NULL) || (line[0] == '\0'))
    {
        return;
    }

    /* 串口助手里复制粘贴的指令常带前导空格/制表符 (实测 "    S" 被判为
     * 未知指令)。分派前跳过前导空白, 使 "    S" 与 "S" 等价。 */
    while ((' ' == line[0]) || ('\t' == line[0]))
    {
        line++;
    }

    if ('\0' == line[0])
    {
        return;                     /* 整行都是空白, 直接忽略 */
    }

    bt_upper_line(line);

    if (line[0] == 'S')
    {
        motor_command_t cmd = {0};
        cmd.type = MOTOR_CMD_STOP_ALL;
        if (motor_command_send(&cmd))
        {
            bt_reply("OK,STOP");
        }
        else
        {
            bt_reply("ERR,BUSY");
        }
        return;
    }

    if (line[0] == 'A')
    {
        /* 走电机队列执行, 避免蓝牙任务与控制任务竞争状态机变量 */
        motor_command_t cmd = {0};
        cmd.type = MOTOR_CMD_AUTO_ENABLE;
        if (motor_command_send(&cmd))
        {
            bt_reply("OK,AUTO");
        }
        else
        {
            bt_reply("ERR,BUSY");
        }
        return;
    }

    if (line[0] == 'Z')
    {
        /* 手动回零: 先把机械臂摆到零位姿态再发 Z */
        motor_command_t cmd = {0};
        cmd.type = MOTOR_CMD_HOME;
        if (motor_command_send(&cmd))
        {
            bt_reply("OK,Z");
        }
        else
        {
            bt_reply("ERR,BUSY");
        }
        return;
    }

    if (line[0] == 'D')
    {
        /* 一键演示: 开启自动抓取(含放置闭环)并推送流程状态 */
        motor_command_t cmd = {0};
        cmd.type = MOTOR_CMD_DEMO;
        if (motor_command_send(&cmd))
        {
            bt_reply("OK,D");
        }
        else
        {
            bt_reply("ERR,BUSY");
        }
        return;
    }

    if (line[0] == 'R')
    {
        /* 固定动作演示: 前进→固定点抓取→带回→放置 (不依赖 K230/力传感器) */
        motor_command_t cmd = {0};
        cmd.type = MOTOR_CMD_SCRIPT;
        if (motor_command_send(&cmd))
        {
            bt_reply("OK,R");
        }
        else
        {
            bt_reply("ERR,BUSY");
        }
        return;
    }

    if (line[0] == 'T')
    {
        /* 现场标定: T,阈值 — 实时改力传感器抓稳阈值, 免重烧 */
        const char *p = line;
        if (('T' == *p++) && (',' == *p++))
        {
            uint32_t th = 0;
            if (bt_parse_u32(&p, &th) && (th <= 4095U))
            {
                force_sensor_set_threshold((uint16_t) th);

                char buf[32];
                int  n = 0;
                buf[n++] = 'O';
                buf[n++] = 'K';
                buf[n++] = ',';
                buf[n++] = 'T';
                buf[n++] = ',';
                n += bt_fmt_u32(&buf[n], force_sensor_get_threshold());
                buf[n] = '\0';
                bt_reply(buf);
                return;
            }
        }
        bt_reply("ERR,T");
        return;
    }

    if (line[0] == 'P')
    {
        bt_reply_position();
        return;
    }

    if (line[0] == 'H')
    {
        bt_reply_stack_watermarks();
        return;
    }

    if (line[0] == 'C')
    {
        int32_t left = 0;
        int32_t right = 0;

        if (bt_parse_C(line, &left, &right))
        {
            if (left < -100) left = -100;
            if (left > 100)  left = 100;
            if (right < -100) right = -100;
            if (right > 100)  right = 100;

            motor_command_t cmd = {0};
            cmd.type = MOTOR_CMD_CHASSIS;
            cmd.left_pct = (int8_t) left;
            cmd.right_pct = (int8_t) right;

            if (motor_command_send(&cmd))
            {
                bt_reply("OK,C");
            }
            else
            {
                bt_reply("ERR,BUSY");
            }
        }
        else
        {
            bt_reply("ERR,C");
        }
        return;
    }

    if (line[0] == 'J')
    {
        uint32_t joint = 0;
        int32_t  steps = 0;
        uint32_t speed_hz = 0;
        uint32_t accel = 0;

        if (bt_parse_J(line, &joint, &steps, &speed_hz, &accel)
            && (joint < JOINT_COUNT))
        {
            static const uint32_t max_speed[JOINT_COUNT] = {
                J0_MAX_SPEED_STEPS, J1_MAX_SPEED_STEPS,
                J2_MAX_SPEED_STEPS, J3_MAX_SPEED_STEPS
            };
            static const uint32_t max_accel[JOINT_COUNT] = {
                J0_ACCEL_STEPS, J1_ACCEL_STEPS,
                J2_ACCEL_STEPS, J3_ACCEL_STEPS
            };

            if (steps > 200000)  steps = 200000;
            if (steps < -200000) steps = -200000;
            if (speed_hz < 1U) speed_hz = 1U;
            if (accel < 1U) accel = 1U;
            if (speed_hz > max_speed[joint]) speed_hz = max_speed[joint];
            if (accel > max_accel[joint]) accel = max_accel[joint];

            motor_command_t cmd = {0};
            cmd.type = MOTOR_CMD_STEPPER;
            cmd.joint = (uint8_t) joint;
            cmd.steps = steps;
            cmd.speed_hz = (uint32_t) speed_hz;
            cmd.accel = (uint32_t) accel;

            if (motor_command_send(&cmd))
            {
                bt_reply("OK,J");
            }
            else
            {
                bt_reply("ERR,BUSY");
            }
        }
        else
        {
            bt_reply("ERR,J");
        }
        return;
    }

    if (line[0] == 'G')
    {
        motor_command_t cmd = {0};
        bool valid = false;
        cmd.type = MOTOR_CMD_SERVO;

        if (strcmp(line, "GO") == 0)
        {
            cmd.servo_action = SERVO_ACTION_OPEN;
            valid = true;
        }
        else if (strcmp(line, "GC") == 0)
        {
            cmd.servo_action = SERVO_ACTION_CLOSE;
            valid = true;
        }
        else
        {
            uint32_t angle = 0;
            if (bt_parse_G(line, &angle))
            {
                if (angle > 180U)
                {
                    angle = 180U;
                }
                cmd.servo_action = SERVO_ACTION_ANGLE;
                cmd.servo_angle = (uint8_t) angle;
                valid = true;
            }
        }

        if (valid && motor_command_send(&cmd))
        {
            bt_reply("OK,G");
        }
        else
        {
            bt_reply("ERR,G");
        }
        return;
    }

    bt_reply("ERR,UNKNOWN");
}

static void bt_append_char(uint8_t ch)
{
    if ((ch == '\r') || (ch == '\n'))
    {
        if (g_bt_line_len > 0U)
        {
            g_bt_line[g_bt_line_len] = '\0';
            bt_handle_line(g_bt_line);
            g_bt_line_len = 0U;
            g_bt_line[0] = '\0';
        }
        return;
    }

    if (ch < 0x20U)
    {
        return;
    }

    if (g_bt_line_len < (BT_LINE_MAX - 1U))
    {
        g_bt_line[g_bt_line_len] = (char) ch;
        g_bt_line_len++;
    }
}

static void bt_rx_pump(void)
{
    uint8_t ch;
    while (bt_rx_pop(&ch))
    {
        bt_append_char(ch);
    }
}

void bt_control_task(void)
{
    bt_rx_pump();
    bt_tx_pump();
}
