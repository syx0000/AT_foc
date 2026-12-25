/**
 * @file    motor_board_config.h
 * @brief   电机板级硬件映射配置 公共数据结构和接口声明
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#ifndef MOTOR_BOARD_CONFIG_H
#define MOTOR_BOARD_CONFIG_H

/* 板级电机硬件映射集中配置；修改前必须与原理图及WorkBench外设配置同步核对。 */

#include "at32f45x.h"
#include "at32f45x_wk_config.h"

/* TMR1时钟192 MHz，中心对齐，ARR=5999，对应PWM频率16 kHz。 */
#define MOTOR_PWM_TIMER                    TMR1
#define MOTOR_PWM_PERIOD_COUNTS            6000U
#define MOTOR_PWM_COMPARE_MAX              (MOTOR_PWM_PERIOD_COUNTS - 1U)
#define MOTOR_PWM_MINIMUM_PULSE_COUNTS      MOTOR_PWM_DEADTIME_COUNTS
#define MOTOR_PWM_FREQUENCY_HZ             16000U
#define MOTOR_PWM_DEADTIME_COUNTS           80U

/* RS485 请求相对 ADC 触发的提前量，与角度补偿独立。 */
#define MOTOR_ENCODER_SAMPLE_LEAD_US        45U
/* 编码器位置到电流采样时刻的总补偿，反 Park 另加 1.5 个 PWM 周期。 */
#define MOTOR_ENCODER_PARK_COMPENSATION_US  55U

/* Hall输入捕获（对齐demo）：TMR4 CH1/CH2/CH3 XOR捕获，经硬件数字滤波后
 * C1双边沿捕获中断，再读取GPIO状态。 */
#define MOTOR_HALL_CAPTURE_TIMER            TMR4
#define MOTOR_HALL_CAPTURE_CRM_CLK          CRM_TMR4_PERIPH_CLOCK
#define MOTOR_HALL_CAPTURE_IRQn             TMR4_GLOBAL_IRQn
/* 数字滤波：DTS=TMR时钟/4，滤波值0xF(fDTS/32采样、连续8次一致)，
 * TMR4时钟192 MHz时约5.3 us。demo为TMR_CLOCK_DIV2+0x6(约0.25 us)。 */
#define MOTOR_HALL_CAPTURE_FILTER_CLK_DIV   TMR_CLOCK_DIV4
#define MOTOR_HALL_CAPTURE_FILTER           0xFU
/* HA=PB8(TMR4_CH3)、HB=PB6(TMR4_CH1)、HC=PB7(TMR4_CH2)，复用MUX2。 */
#define MOTOR_HALL_A_PIN_SOURCE             GPIO_PINS_SOURCE8
#define MOTOR_HALL_B_PIN_SOURCE             GPIO_PINS_SOURCE6
#define MOTOR_HALL_C_PIN_SOURCE             GPIO_PINS_SOURCE7
#define MOTOR_HALL_GPIO_MUX                 GPIO_MUX_2

/* 三相互补输出映射，来源于当前WorkBench配置。 */
#define MOTOR_PWM_PHASE_A_HIGH_PORT         GPIOA
#define MOTOR_PWM_PHASE_A_HIGH_PIN          GPIO_PINS_8
#define MOTOR_PWM_PHASE_A_LOW_PORT          GPIOA
#define MOTOR_PWM_PHASE_A_LOW_PIN           GPIO_PINS_7
#define MOTOR_PWM_PHASE_B_HIGH_PORT         GPIOA
#define MOTOR_PWM_PHASE_B_HIGH_PIN          GPIO_PINS_9
#define MOTOR_PWM_PHASE_B_LOW_PORT          GPIOB
#define MOTOR_PWM_PHASE_B_LOW_PIN           GPIO_PINS_0
#define MOTOR_PWM_PHASE_C_HIGH_PORT         GPIOA
#define MOTOR_PWM_PHASE_C_HIGH_PIN          GPIO_PINS_10
#define MOTOR_PWM_PHASE_C_LOW_PORT          GPIOB
#define MOTOR_PWM_PHASE_C_LOW_PIN           GPIO_PINS_1

/* DRV8353使能：PC15，高电平有效。 */
#define MOTOR_GATE_ENABLE_PORT              EN_GATE_GPIO_PORT
#define MOTOR_GATE_ENABLE_PIN               EN_GATE_PIN
#define MOTOR_GATE_ENABLE_ACTIVE_HIGH       1U
#define MOTOR_GATE_DRIVER_WAKE_DELAY_MS      2U
/* TMR1硬件刹车输入：PB12，低电平有效；在PWM输出使能前由端口层开启。 */
#define MOTOR_PWM_BREAK_PORT                GPIOB
#define MOTOR_PWM_BREAK_PIN                 GPIO_PINS_12
#define MOTOR_PWM_BREAK_ACTIVE_LOW          1U

/* -----------------------------------------------------------------------
 * 位置传感器选择：只能启用其中一个
 *   MOTOR_POS_SENSOR_HALL    — 使用 Hall 传感器（TMR4 XOR 捕获）
 *   MOTOR_POS_SENSOR_ENCODER — 使用 RS485 绝对值编码器（USART3）
 * --------------------------------------------------------------------- */
#define MOTOR_POS_SENSOR_HALL       0
#define MOTOR_POS_SENSOR_ENCODER    1

/* 在此处切换：改为 MOTOR_POS_SENSOR_HALL 或 MOTOR_POS_SENSOR_ENCODER */
#define MOTOR_POS_SENSOR_TYPE       MOTOR_POS_SENSOR_ENCODER

#if (MOTOR_POS_SENSOR_TYPE != MOTOR_POS_SENSOR_HALL) && \
    (MOTOR_POS_SENSOR_TYPE != MOTOR_POS_SENSOR_ENCODER)
#error "MOTOR_POS_SENSOR_TYPE must be MOTOR_POS_SENSOR_HALL or MOTOR_POS_SENSOR_ENCODER"
#endif

/* 编码器计数方向相对物理电角度（PWM相序）是否相反。
 * 实测：物理电频率为负（开环逻辑+10 Hz、direction_inverted=1）时编码器读数递增，
 * 故取1。取反在驱动层完成，下游角度、速度、零位对齐均使用取反后的位置。
 * 与逻辑方向参数direction_inverted相互独立，修改相序或换编码器安装方向后需重新确认。 */
#define MOTOR_ENCODER_DIRECTION_INVERTED   1U

#endif /* MOTOR_BOARD_CONFIG_H */
