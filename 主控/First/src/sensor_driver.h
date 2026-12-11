#ifndef SENSOR_DRIVER_H_
#define SENSOR_DRIVER_H_

#include "app_config.h"
#include <stdint.h>
#include <stdbool.h>

/*===========================================================================
 * VL53L1X 激光测距传感器 (I2C)
 *===========================================================================*/

/* 两个传感器实例 */
typedef enum {
    VL53_GRIPPER = 0,   /* 末端执行器 (朝下) */
    VL53_BASE    = 1,   /* 底座前方 (朝前) */
    VL53_COUNT
} vl53_instance_t;

/* 初始化 VL53L1X 传感器组 */
void vl53l1x_init(void);

/* 读取距离 (mm), 超时返回 0 */
uint16_t vl53l1x_read_mm(vl53_instance_t inst);

/* 传感器是否就绪 */
bool vl53l1x_is_ready(vl53_instance_t inst);

/*===========================================================================
 * 力传感器 (ADC_B 电压采集)
 *===========================================================================*/

/* 初始化力传感器 ADC */
void force_sensor_init(void);

/* 读取原始 ADC 值 (12-bit: 0~4095) */
uint16_t force_sensor_read_raw(void);

/* 读取滑动平均后的 ADC 值 (滤波窗口见 FORCE_FILTER_SAMPLES) */
uint16_t force_sensor_read_avg(void);

/* 现场标定: 运行时设置/读取抓稳阈值 (蓝牙 T 指令) */
void     force_sensor_set_threshold(uint16_t threshold);
uint16_t force_sensor_get_threshold(void);

/* 判断是否达到抓稳阈值 */
bool force_sensor_is_grasped(void);

/* 判断是否过载 */
bool force_sensor_is_overload(void);

#endif /* SENSOR_DRIVER_H_ */
