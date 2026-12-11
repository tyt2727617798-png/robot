#include "k230_parser.h"
#include "hal_data.h"
#include <string.h>

static uint8_t g_rx_buf[K230_RX_BUF_SIZE];
static volatile uint16_t g_rx_idx;

static k230_target_t g_target;
static volatile bool g_target_valid;

/*===========================================================================
 * 轻量浮点解析 — 在 UART RX ISR 内执行, 替代 strtof
 *
 * strtof 属于 newlib stdio, 在 ISR (主栈 MSP 上) 消耗大且耗时长,
 * 与步进 GPT 计数 ISR 同级时会拖延迟到停步。此实现只用整数运算,
 * 支持 "[空格][+/-]整数[.小数]", 与 K230 输出格式一致。
 *===========================================================================*/

static bool k230_parse_float(const char **pp, float *out)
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

    int32_t ip     = 0;
    int     digits = 0;
    while ((*p >= '0') && (*p <= '9') && (digits < 9))
    {
        ip = (ip * 10) + (int32_t) (*p - '0');
        p++;
        digits++;
    }
    while ((*p >= '0') && (*p <= '9'))
    {
        p++;                        /* 超长整数直接跳过 */
    }

    float v = (float) ip;

    if ('.' == *p)
    {
        p++;
        float scale = 0.1f;
        while ((*p >= '0') && (*p <= '9'))
        {
            v += (float) (*p - '0') * scale;
            scale *= 0.1f;
            p++;
        }
    }

    *out = neg ? -v : v;
    *pp  = p;
    return true;
}

static bool k230_parse_line(const char *line, float *x, float *y, float *z)
{
    const char *p = line;

    if (!k230_parse_float(&p, x))
    {
        return false;
    }
    if (',' != *p)
    {
        return false;
    }
    p++;

    if (!k230_parse_float(&p, y))
    {
        return false;
    }
    if (',' != *p)
    {
        return false;
    }
    p++;

    if (!k230_parse_float(&p, z))
    {
        return false;
    }

    return true;
}

void k230_uart_callback(uart_callback_args_t *p_args)
{
    if (p_args->event != UART_EVENT_RX_CHAR) return;

    uint8_t ch = (uint8_t) p_args->data;

    if (ch == '\n' || ch == '\r')
    {
        if (g_rx_idx > 0)
        {
            g_rx_buf[g_rx_idx] = '\0';
            g_rx_idx = 0;

            float x, y, z;
            if (k230_parse_line((const char *) g_rx_buf, &x, &y, &z))
            {
                g_target.x = x;
                g_target.y = y;
                g_target.z = z;
                g_target.update_count++;
                g_target_valid = true;
            }
        }
        return;
    }

    if (g_rx_idx < K230_RX_BUF_SIZE - 1)
    {
        g_rx_buf[g_rx_idx++] = ch;
    }
}

void k230_init(void)
{
    memset(&g_target, 0, sizeof(k230_target_t));
    g_rx_idx = 0;
    g_target_valid = false;

    if (FSP_SUCCESS != R_SCI_B_UART_Open(&g_uart2_ctrl, &g_uart2_cfg)) return;
}

bool k230_has_target(void)
{
    return g_target_valid;
}

bool k230_get_target(k230_target_t *target)
{
    if (target == NULL) return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool ok = g_target_valid;
    if (ok)
    {
        *target = g_target;
    }
    __set_PRIMASK(primask);

    return ok;
}
