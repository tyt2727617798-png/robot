#ifndef APP_CONFIG_H_
#define APP_CONFIG_H_

#include "bsp_api.h"
#include "hal_data.h"

/*===========================================================================
 * FSP 外设映射 — 在 e2studio 中按此顺序添加外设以匹配以下命名
 *===========================================================================
 * GPT PWM 输出引脚 — 按 suisajuesai.eprj2 v1.1 最新原理图:
 *   g_timer0 → P915 GPT5 GTIOCA (BUJING1 STEP)
 *   g_timer1 → P400 GPT6 GTIOCA (BUJING2 STEP)
 *   g_timer2 → P304 GPT7 GTIOCA (BUJING3 STEP)
 *   g_timer3 → P106 GPT8 GTIOCB (BUJING4 STEP)
 *   g_timer4 → P415 GPT0 GTIOCA (TB6612 A PWM/PWMA)
 *   g_timer5 → P403 GPT3 GTIOCA (TB6612 B PWM/PWMB)
 *   g_timer6 → PB06 GPT9 GTIOCA，舵机信号脚 (50 Hz)
 *
 * I2C:
 *   g_i2c0  → VL53L1X 距离传感器
 *
 * ADC_B:
 *   g_adc0  → P000/AN000 (J2:73) 力传感器 / ADC 输入 (0~3.3V)
 *
 * UART:
 *   g_uart2 → K230 通信 (P406 TXD2 / P700 RXD2, 115200 8N1)
 *===========================================================================*/

/*---------------------------------------------------------------------------
 * 机械臂机械参数 (单位: mm, 根据实际结构修改)
 *---------------------------------------------------------------------------*/
#define ARM_L1_MM             180.0f   /* 肩→肘 连杆长度 */
#define ARM_L2_MM             150.0f   /* 肘→腕 连杆长度 */
#define ARM_L3_MM              60.0f   /* 腕→末端 工具偏移 */
#define ARM_BASE_HEIGHT_MM     80.0f   /* 底座旋转中心离地高度 */
#define ARM_WORK_RADIUS_MAX   300.0f   /* 最大工作半径 */

/* 关节软件限位 (deg) — IK 解算时强制检查, 防止撞机械限位 */
#define J0_LIMIT_DEG          100.0f   /* 底座 Yaw: ±100° */
#define J1_LIMIT_MIN_DEG      -90.0f   /* 肩 Pitch */
#define J1_LIMIT_MAX_DEG       90.0f
#define J2_LIMIT_MIN_DEG        0.0f   /* 肘 Pitch */
#define J2_LIMIT_MAX_DEG      150.0f
#define J3_LIMIT_DEG           90.0f   /* 腕 Roll: ±90° */

/* K230 坐标直接抓取时使用的高度 (mm) */
#define GRASP_APPROACH_HEIGHT_MM         50.0f
#define GRASP_LOWER_OFFSET_MM             5.0f
#define GRASP_LOWER_OFFSET_NO_SENSOR_MM  10.0f
#define GRASP_LIFT_HEIGHT_MM            100.0f

/*---------------------------------------------------------------------------
 * 步进电机参数 (TMC2209 STEP/DIR 模式, 16微步)
 *---------------------------------------------------------------------------*/
#define SPR                    200     /* 电机每圈整步数 (1.8°) */
#define MICROSTEPS              16     /* TMC2209 MS1/MS2 跳线决定的微步数 */
#define STEPS_PER_REV          (SPR * MICROSTEPS)  /* 3200 步/圈 */

/* 关节减速比 (电机转N圈 → 关节转1圈) */
#define J0_REDUCTION          5.0f    /* 42电机: 同步带减速 */
#define J1_REDUCTION         30.0f    /* 35电机: 蜗轮蜗杆/谐波 */
#define J2_REDUCTION         20.0f    /* 35电机 */
#define J3_REDUCTION         10.0f    /* 35电机: 腕部小减速比 */

/* 步进速度/加速度限制 */
#define J0_MAX_SPEED_STEPS    8000    /* 步/秒 (42电机可跑更快) */
#define J1_MAX_SPEED_STEPS    4000
#define J2_MAX_SPEED_STEPS    4000
#define J3_MAX_SPEED_STEPS    3000
#define J0_ACCEL_STEPS        800     /* 步/秒² */
#define J1_ACCEL_STEPS        400
#define J2_ACCEL_STEPS        400
#define J3_ACCEL_STEPS        400

/*---------------------------------------------------------------------------
 * 底盘参数 (TB6612 + 编码器电机)
 *---------------------------------------------------------------------------*/
#define CHASSIS_WHEEL_DIAM_MM   65.0f   /* 履带驱动轮直径 */
#define CHASSIS_TRACK_MM       180.0f   /* 左右履带中心距 */
#define ENCODER_PPR             11      /* 编码器线数 (每圈脉冲) */
#define CHASSIS_GEAR_RATIO      30.0f   /* 电机减速比 */
#define CHASSIS_MAX_PWM        100      /* TB6612 PWM 占空比上限 */

/*---------------------------------------------------------------------------
 * VL53L1X 参数
 *---------------------------------------------------------------------------*/
#define VL53L1X_I2C_ADDR       0x29    /* 默认地址 */
#define VL53L1X_TIMING_BUDGET  20000   /* 20ms 测距预算 */
#define VL53L1X_DISTANCE_MODE  2       /* 0=短距1.3m, 1=中距3m, 2=长距4m */

/*---------------------------------------------------------------------------
 * 力传感器参数
 *---------------------------------------------------------------------------*/
#define FORCE_THRESHOLD_GRASP  1500    /* 抓稳的 ADC 阈值 (可用 T 指令现场调) */
#define FORCE_THRESHOLD_ALARM  3000    /* 过载报警阈值 */
#define FORCE_FILTER_SAMPLES   4       /* 滑动平均窗口 */

/* 夹爪渐进收紧参数 */
#define GRASP_STEP_DEG          5      /* 每次收紧角度 */
#define GRASP_MIN_ANGLE_DEG    10      /* 收紧到底 (失败) */
#define GRASP_FALLBACK_ANGLE_DEG 30    /* 力传感器未触发时的兜底角度: 到此即视为夹住 */

/* 放置位置 (相对机械臂底座, mm; 现场按场地实测修改) */
#define PLACE_X_MM              0.0f
#define PLACE_Y_MM            150.0f
#define PLACE_Z_MM            100.0f

/* 抓取失败最大重试次数 */
#define GRASP_MAX_RETRIES       2

/*---------------------------------------------------------------------------
 * 固定动作演示 (蓝牙 R 指令) — 全确定性流程, 不依赖 K230/力传感器:
 *   前进 → 固定点抓取 → 后退带回 → 固定点放置
 * 坐标相对机械臂底座 (mm)。现场实测修改; 若某点 IK 不可达会报
 * SCRIPT,IKFAIL — 把坐标调低/调近即可。
 *---------------------------------------------------------------------------*/
#define DEMO_FWD_MM               300     /* 前进距离 */
#define DEMO_RETURN_MM           -300     /* 返回距离 (与 FWD 相反) */
#define DEMO_PICK_X_MM            0.0f    /* 抓取点 X (右+) */
#define DEMO_PICK_Y_MM          220.0f    /* 抓取点 Y (前) */
#define DEMO_PICK_Z_MM           30.0f    /* 抓取高度 (夹爪所在高度) */
#define DEMO_PICK_APPROACH_Z_OFFSET 50.0f /* 抓取点上方悬停增量 */
#define DEMO_LIFT_Z_OFFSET      100.0f    /* 抓取后提升增量 */
#define DEMO_CLOSE_ANGLE_DEG      35      /* 固定闭合角度 (夹紧物体) */
#define DEMO_CLOSE_HOLD_MS       400      /* 闭合/松开后保持时间 */
#define DEMO_PLACE_X_MM           0.0f    /* 放置点 X (带回后) */
#define DEMO_PLACE_Y_MM         200.0f    /* 放置点 Y */
#define DEMO_PLACE_Z_MM         100.0f    /* 放置高度 */

/* ADC input via Dupont wire: P000 / ADC0 AN000, core board J2 pin 73, 0..3.3V */
#define ADC_INPUT_CHANNEL      ADC_CHANNEL_0
#define PIN_ADC_INPUT          BSP_IO_PORT_00_PIN_00

/*---------------------------------------------------------------------------
 * K230 通信协议: 每行 <x>,<y>,<z>\n, 单位 mm, 原点为机械臂底座
 *---------------------------------------------------------------------------*/
#define K230_BAUDRATE          115200
#define K230_RX_BUF_SIZE       128

/*---------------------------------------------------------------------------
 * FreeRTOS 任务周期
 *---------------------------------------------------------------------------*/
#define CTRL_TASK_PERIOD_MS    1       /* 主控制循环 (1ms: 编码器采样/喂狗/状态机) */
#define BT_TASK_PERIOD_MS      1       /* 蓝牙任务 */

/*---------------------------------------------------------------------------
 * GPIO 引脚映射 — 已根据原理图 CPKHMI-RA8P1 V1.1 修正
 * 排除: P112-P115(SDRAM) P300-P302(SDRAM)
 * 排除: P100-P101/P103/P107(QSPI FLASH 共用, 改用 Port0)
 * 注: P104 已用作左轮编码器 B 相 (ENC_L_B); 若板上未引出请换引脚
 *---------------------------------------------------------------------------*/
/* 步进 DIR (方向) — v1.1 原理图 DIR1~DIR4 */
#define PIN_J0_DIR             BSP_IO_PORT_06_PIN_05  /* P605 */
#define PIN_J1_DIR             BSP_IO_PORT_11_PIN_00  /* PB00 */
#define PIN_J2_DIR             BSP_IO_PORT_07_PIN_06  /* P706 */
#define PIN_J3_DIR             BSP_IO_PORT_07_PIN_07  /* P707 */

/* 步进细分 MS1/MS2 — 双高电平对应 16 微步 (与 MICROSTEPS 一致) */
#define PIN_J0_MS1             BSP_IO_PORT_11_PIN_01  /* PB01 */
#define PIN_J0_MS2             BSP_IO_PORT_07_PIN_05  /* P705 */
#define PIN_J1_MS1             BSP_IO_PORT_08_PIN_02  /* P802 */
#define PIN_J1_MS2             BSP_IO_PORT_08_PIN_01  /* P801 */
#define PIN_J2_MS1             BSP_IO_PORT_08_PIN_04  /* P804 */
#define PIN_J2_MS2             BSP_IO_PORT_08_PIN_00  /* P800 */
#define PIN_J3_MS1             BSP_IO_PORT_03_PIN_11  /* P311 */
#define PIN_J3_MS2             BSP_IO_PORT_09_PIN_05  /* P905 */

/* TB6612 — 方向输入按 v1.1 原理图, STBY 直接接 +5V 无需软件控制 */
#define PIN_TB6612_AIN1        BSP_IO_PORT_06_PIN_01  /* P601 */
#define PIN_TB6612_AIN2        BSP_IO_PORT_06_PIN_02  /* P602 */
#define PIN_TB6612_BIN1        BSP_IO_PORT_06_PIN_03  /* P603 */
#define PIN_TB6612_BIN2        BSP_IO_PORT_06_PIN_04  /* P604 */
#define PIN_TB6612_APWM        BSP_IO_PORT_04_PIN_15  /* P415, GPT0 GTIOC0A */
#define PIN_TB6612_BPWM        BSP_IO_PORT_04_PIN_03  /* P403, GPT3 GTIOC3A */

/* 编码器 — v1.1 原理图: 左轮 105/104, 右轮 D06/102 */
#define PIN_ENC_L_A            BSP_IO_PORT_01_PIN_05  /* P105 */
#define PIN_ENC_L_B            BSP_IO_PORT_01_PIN_04  /* P104 */
#define PIN_ENC_R_A            BSP_IO_PORT_13_PIN_06  /* PD06 */
#define PIN_ENC_R_B            BSP_IO_PORT_01_PIN_02  /* P102 */

/* 预留 GPIO (未使用) */
#define PIN_GRIPPER_CTRL       BSP_IO_PORT_00_PIN_15

/* VL53L1X XSHUT — Port4 BTB */
#define PIN_VL53_XSHUT         BSP_IO_PORT_04_PIN_04

#endif /* APP_CONFIG_H_ */
