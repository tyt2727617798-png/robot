#include "sensor_driver.h"
#include "hal_data.h"
#include "r_adc_b.h"

/*===========================================================================
 * VL53L1X 驱动 — 桩实现
 * TODO: 在 e2studio FSP 配置器中添加 I2C0 (r_iic_master) 后,
 *       在 hal_data.h 中会生成 g_i2c0_ctrl/g_i2c0_cfg,
 *       届时替换以下桩函数为真实 I2C 读写实现。
 *===========================================================================*/

/* TODO: 替换为真实 I2C 实现 — 见下方注释中的参考代码 */
void vl53l1x_init(void)
{
    /* 桩: I2C0 在 e2studio FSP 配置好后替换为真实实现 */
}

uint16_t vl53l1x_read_mm(vl53_instance_t inst)
{
    (void)inst;
    return 0;  /* 桩: 返回 0 表示传感器未就绪 */
}

bool vl53l1x_is_ready(vl53_instance_t inst)
{
    (void)inst;
    return false;  /* 桩 */
}

/*
 * 真实 I2C 实现参考代码 (I2C0 配好后替换上述桩函数):
 *
 * #include "r_iic_master.h"
 * static bool g_vl53_ready[VL53_COUNT];
 *
 * extern iic_master_instance_ctrl_t g_i2c0_ctrl;
 * extern const i2c_master_cfg_t     g_i2c0_cfg;
 *
 * static fsp_err_t vl53_write8(uint16_t reg, uint8_t val) {
 *     uint8_t buf[3] = {(reg>>8)&0xFF, reg&0xFF, val};
 *     return R_IIC_MASTER_Write(&g_i2c0_ctrl, buf, 3, false);
 * }
 * static fsp_err_t vl53_read8(uint16_t reg, uint8_t *val) { ... }
 * static fsp_err_t vl53_read16(uint16_t reg, uint16_t *val) { ... }
 * ... 完整实现见上一版 sensor_driver.c ...
 */

/*===========================================================================
 * 力传感器驱动 (ADC_B 单通道扫描)
 *===========================================================================*/

extern adc_b_instance_ctrl_t g_adc0_ctrl;
extern const adc_cfg_t       g_adc0_cfg;

/* ADC input pin: P000 / AN000 (core board J2 pin 73), range 0..3.3V */

static volatile uint16_t g_force_adc_value;
static volatile bool     g_force_calib_done;
static volatile bool     g_force_scan_done;
static volatile bool     g_force_scan_busy;
static volatile bool     g_force_ready;

/* 现场可调抓稳阈值 (蓝牙 T 指令实时修改, 免重烧) */
static volatile uint16_t g_force_threshold = FORCE_THRESHOLD_GRASP;

/* 滑动平均滤波窗口 */
static uint16_t g_force_hist[FORCE_FILTER_SAMPLES];
static uint8_t  g_force_hist_idx;

/* FSP generated ADC_B scan config: virtual channel 0 / AN000 / scan group 0 */

static void force_adc_callback(adc_callback_args_t *p_args)
{
    if (p_args->event == ADC_EVENT_CALIBRATION_COMPLETE) {
        g_force_calib_done = true;
        return;
    }

    if (p_args->event == ADC_EVENT_SCAN_COMPLETE) {
        uint16_t val;
        if (FSP_SUCCESS == R_ADC_B_Read(&g_adc0_ctrl, ADC_INPUT_CHANNEL, &val))
            g_force_adc_value = val;
        g_force_scan_done = true;
    }
}

void force_sensor_init(void)
{
    g_force_ready = false;
    if (FSP_SUCCESS != R_ADC_B_Open(&g_adc0_ctrl, &g_adc0_cfg)) return;
    if (FSP_SUCCESS != R_ADC_B_ScanCfg(&g_adc0_ctrl, &g_adc0_scan_cfg)) return;
    R_ADC_B_CallbackSet(&g_adc0_ctrl, force_adc_callback, NULL, NULL);
    g_force_adc_value = 0;
    g_force_calib_done = false;

    if (FSP_SUCCESS != R_ADC_B_Calibrate(&g_adc0_ctrl, NULL)) return;

    for (int i = 0; i < 50000 && !g_force_calib_done; i++) {
        R_BSP_SoftwareDelay(1, BSP_DELAY_UNITS_MICROSECONDS);
    }

    if (!g_force_calib_done) return;
    g_force_ready = true;
}

uint16_t force_sensor_read_raw(void)
{
    if (!g_force_ready) return 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool already_busy = g_force_scan_busy;
    if (!already_busy) g_force_scan_busy = true;
    __set_PRIMASK(primask);
    if (already_busy) return g_force_adc_value;

    g_force_adc_value = 0;
    g_force_scan_done = false;
    primask = __get_PRIMASK();
    __disable_irq();
    fsp_err_t err = R_ADC_B_ScanStart(&g_adc0_ctrl);
    __set_PRIMASK(primask);
    if (FSP_SUCCESS != err) {
        g_force_scan_busy = false;
        return g_force_adc_value;
    }

    for (int i = 0; i < 10000 && !g_force_scan_done; i++) {
        R_BSP_SoftwareDelay(1, BSP_DELAY_UNITS_MICROSECONDS);
    }

    g_force_scan_busy = false;
    return g_force_adc_value;
}

uint16_t force_sensor_read_avg(void)
{
    uint16_t v = force_sensor_read_raw();

    g_force_hist[g_force_hist_idx % FORCE_FILTER_SAMPLES] = v;
    g_force_hist_idx++;

    uint32_t sum = 0;
    for (int i = 0; i < FORCE_FILTER_SAMPLES; i++)
    {
        sum += g_force_hist[i];
    }

    return (uint16_t) (sum / FORCE_FILTER_SAMPLES);
}

void force_sensor_set_threshold(uint16_t threshold)
{
    g_force_threshold = threshold;
}

uint16_t force_sensor_get_threshold(void)
{
    return g_force_threshold;
}

bool force_sensor_is_grasped(void)
{
    return (force_sensor_read_avg() > g_force_threshold);
}

bool force_sensor_is_overload(void)
{
    return (force_sensor_read_avg() > FORCE_THRESHOLD_ALARM);
}
