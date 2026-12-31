/**
 * @file    motor_speed_feedback.h
 * @brief   电机机械速度反馈 公共数据结构和接口声明
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#ifndef MOTOR_SPEED_FEEDBACK_H
#define MOTOR_SPEED_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int32_t raw_speed_millirpm;       /**< 未滤波有符号机械转速，单位0.001 rpm。 */
  int32_t filtered_speed_millirpm;  /**< 低通滤波后的有符号机械转速，单位0.001 rpm。 */
  int32_t display_speed_millirpm;   /**< 1 kHz 8点滑动平均转速，仅供观测(对应demo rotor_speed_val_filt)，不参与控制。 */
  uint32_t electrical_frequency_millihz; /**< Hall测得的电频率，单位mHz。 */
  uint32_t timestamp_cycles, window_cycles; /* Encoder window end and duration. */
  uint32_t sample_count;            /**< 已处理的新Hall测速结果累计次数。 */
  int8_t direction;                 /**< 逻辑方向：1为正向，-1为反向，0为未知。 */
  bool valid;                       /**< Hall状态、方向、频率和边沿时效均有效时为true。 */
} motor_speed_feedback_t;

/**
 * @brief 初始化Hall机械转速反馈模块。
 * @param 无。
 * @return 无。
 * @details 清零原始转速、滤波转速、方向、累计次数和有效标志，不操作Hall与PWM硬件。
 */
void motor_speed_feedback_init(void);

/**
 * @brief 更新供速度 PI 使用的机械转速。
 * @param 无。
 * @return 无。
 * @details 读取Hall物理电频率和方向，按活动极对数换算机械milli-rpm，再按逻辑方向配置变换符号；
 *          仅当Hall边沿产生新测速结果时更新IIR滤波，边沿之间保持最近结果；
 *          Hall无效、频率为0、方向未知或边沿超时时立即将反馈置为无效并归零。
 * @note 由速度环调度，启动同步也可在关闭中断后调用。
 */
void motor_speed_feedback_process(void);
void motor_speed_feedback_display_process_1khz(void);

/**
 * @brief 原子读取机械转速反馈快照。
 * @param feedback 输出原始/滤波转速、电频率、方向、累计次数和有效性，不允许为空。
 * @return 参数有效时返回true；传入NULL时返回false。
 */
bool motor_speed_feedback_read(motor_speed_feedback_t *feedback);
bool motor_speed_feedback_standstill_confirmed(void);

#endif /* MOTOR_SPEED_FEEDBACK_H */
