/**
 * @file    motor_parameter.h
 * @brief   运行时电机参数管理 公共数据结构和接口声明
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#ifndef MOTOR_PARAMETER_H
#define MOTOR_PARAMETER_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_PARAMETER_HALL_STATE_COUNT 8U
#define MOTOR_PARAMETER_SPEED_RAMP_MAX_RPM_PER_S 1000000U

#define MOTOR_PARAMETER_DEBUG_FIELDS(X) \
  X(STARTUP_ALIGN_MA, startup_align_ma, (MOTOR_CURRENT_STARTUP_ALIGNMENT_CURRENT_MA), 1U, 24999U) \
  X(STARTUP_ALIGN_MS, startup_align_ms, (MOTOR_CURRENT_STARTUP_ALIGNMENT_TIME_MS), 10U, 2000U) \
  X(STARTUP_IF_MAX_MA, startup_if_max_ma, (MOTOR_CURRENT_STARTUP_IF_MAXIMUM_CURRENT_MA), 1600U, 24999U) \
  X(STARTUP_RAMP_MHZ_S, startup_ramp_mhz_s, (MOTOR_CURRENT_STARTUP_FREQUENCY_RAMP_MILLIHZ_PER_MS * 1000U), 1000U, 100000U) \
  X(STARTUP_TIMEOUT_MS, startup_timeout_ms, (MOTOR_CURRENT_STARTUP_TIMEOUT_MS), 500U, 15000U) \
  X(OFFSET_IQ_MA, offset_iq_ma, (MOTOR_COMMISSIONING_IQ_REFERENCE_MA), 1U, 20000U) \
  X(OFFSET_VOLTAGE_PCT, offset_voltage_pct, (MOTOR_COMMISSIONING_IQ_BUS_VOLTAGE_LIMIT_PERCENT), 1U, 57U) \
  X(OFFSET_VOLTAGE_MV, offset_voltage_mv, (MOTOR_COMMISSIONING_IQ_ABSOLUTE_VOLTAGE_LIMIT_MV), 100U, 27700U) \
  X(OFFSET_SETTLE_MS, offset_settle_ms, (MOTOR_COMMISSIONING_IQ_SETTLE_MS), 100U, 10000U) \
  X(OFFSET_MEASURE_MS, offset_measure_ms, (MOTOR_COMMISSIONING_IQ_MEASURE_MS), 100U, 10000U) \
  X(FLUX_IQ_MA, flux_iq_ma, (MOTOR_COMMISSIONING_IQ_REFERENCE_MA), 1U, 20000U) \
  X(FLUX_VOLTAGE_PCT, flux_voltage_pct, (MOTOR_COMMISSIONING_IQ_BUS_VOLTAGE_LIMIT_PERCENT), 1U, 57U) \
  X(FLUX_VOLTAGE_MV, flux_voltage_mv, (MOTOR_COMMISSIONING_IQ_ABSOLUTE_VOLTAGE_LIMIT_MV), 100U, 27700U) \
  X(FLUX_SETTLE_MS, flux_settle_ms, (MOTOR_COMMISSIONING_IQ_SETTLE_MS), 100U, 10000U) \
  X(FLUX_MEASURE_MS, flux_measure_ms, (MOTOR_COMMISSIONING_IQ_MEASURE_MS), 100U, 10000U) \
  X(HALL_SCAN_MV, hall_scan_mv, (1200U), 100U, 4800U) \
  X(HALL_SCAN_MHZ, hall_scan_mhz, (5000U), 1000U, 20000U) \
  X(STALL_SPEED_RPM, stall_speed_rpm, (MOTOR_SPEED_STALL_SPEED_RPM), 1U, 500U) \
  X(STALL_TIME_MS, stall_time_ms, (MOTOR_SPEED_STALL_TIME_MS), 100U, 10000U) \
  X(CAN_NODE_ID, can_node_id, (MOTOR_CAN_NODE_ID), 1U, 127U) \
  X(SPEED_DECELERATION_RPM_PER_S, speed_deceleration_rpm_per_s, MOTOR_SPEED_CONTROL_DECELERATION_RPM_PER_S, 1U, MOTOR_PARAMETER_SPEED_RAMP_MAX_RPM_PER_S) \
  X(SPEED_STARTUP_IQ_SLEW_MA_S, speed_startup_iq_slew_ma_s, 1000000U, 1000U, 1000000U) \
  X(SPEED_INERTIA_NKG_M2, speed_inertia_nkg_m2, 600000U, 0U, INT32_MAX) \
  X(SPEED_PI_BANDWIDTH_HZ, speed_pi_bandwidth_hz, 8U, 1U, 30U) \
  X(SPEED_DOB_GAIN_PERMILLE, speed_dob_gain_permille, 500U, 0U, 500U) \
  X(SPEED_DOB_BANDWIDTH_HZ, speed_dob_bandwidth_hz, 20U, 1U, 50U) \
  X(SPEED_DOB_LIMIT_MA, speed_dob_limit_ma, 5000U, 0U, 10000U)

typedef enum
{
  MOTOR_PARAMETER_FIELD_POLE_PAIRS = 0,
  MOTOR_PARAMETER_FIELD_DIRECTION_INVERTED,
  MOTOR_PARAMETER_FIELD_PHASE_RESISTANCE_MOHM,
  MOTOR_PARAMETER_FIELD_DIRECT_INDUCTANCE_UH,
  MOTOR_PARAMETER_FIELD_QUADRATURE_INDUCTANCE_UH,
  MOTOR_PARAMETER_FIELD_CURRENT_LOOP_BANDWIDTH_HZ,
  MOTOR_PARAMETER_FIELD_CURRENT_D_KP_Q15,
  MOTOR_PARAMETER_FIELD_CURRENT_Q_KP_Q15,
  MOTOR_PARAMETER_FIELD_CURRENT_KI_Q15,
  MOTOR_PARAMETER_FIELD_SPEED_KP_Q20,
  MOTOR_PARAMETER_FIELD_SPEED_KI_Q20,
  MOTOR_PARAMETER_FIELD_HALL_ROTOR_OFFSET_U16,
  MOTOR_PARAMETER_FIELD_ENCODER_ELECTRICAL_ZERO_U16,
  MOTOR_PARAMETER_FIELD_HALL_DELAY_COMPENSATION_US,
  MOTOR_PARAMETER_FIELD_FLUX_LINKAGE_UWB,
  MOTOR_PARAMETER_FIELD_SPEED_MAXIMUM_RPM,
  MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S,
  MOTOR_PARAMETER_FIELD_SPEED_CURRENT_LIMIT_MA,
#define MOTOR_PARAMETER_DEBUG_ENUM(id, name, def, low, high) MOTOR_PARAMETER_FIELD_##id,
  MOTOR_PARAMETER_DEBUG_FIELDS(MOTOR_PARAMETER_DEBUG_ENUM)
#undef MOTOR_PARAMETER_DEBUG_ENUM
  MOTOR_PARAMETER_FIELD_COUNT
} motor_parameter_field_t;

typedef struct
{
  uint8_t pole_pairs;
  uint8_t direction_inverted;
  uint16_t hall_delay_compensation_us;
  uint32_t phase_resistance_mohm;
  uint32_t direct_inductance_uh;
  uint32_t quadrature_inductance_uh;
  uint32_t current_loop_bandwidth_hz;
  int32_t current_d_kp_q15;
  int32_t current_q_kp_q15;
  int32_t current_ki_q15;
  int32_t speed_kp_q20;
  int32_t speed_ki_q20;
  uint16_t hall_rotor_offset_u16;
  uint16_t encoder_electrical_zero_u16; /**< 编码器电角度零位，U16 一电周期。 */
  uint8_t hall_positive_next[MOTOR_PARAMETER_HALL_STATE_COUNT];
  uint16_t hall_entry_angle_u16[MOTOR_PARAMETER_HALL_STATE_COUNT];
  uint32_t flux_linkage_uwb;
  uint32_t speed_maximum_rpm;            /**< 速度指令绝对值上限，单位rpm。 */
  uint32_t speed_acceleration_rpm_per_s; /**< 速度斜坡加速度，单位rpm/s。 */
  uint32_t speed_current_limit_ma;       /**< 速度环Iq输出限幅，单位mA。 */
#define MOTOR_PARAMETER_DEBUG_MEMBER(id, name, def, low, high) uint32_t name;
  MOTOR_PARAMETER_DEBUG_FIELDS(MOTOR_PARAMETER_DEBUG_MEMBER)
#undef MOTOR_PARAMETER_DEBUG_MEMBER
} motor_parameter_t;

typedef struct
{
  uint64_t scalar_fields;
  bool hall_sequence_changed;
  bool hall_angle_changed;
  bool any_changed;
} motor_parameter_diff_t;

/**
 * @brief 使用motor_control_config.h默认值初始化活动参数和候选参数。
 * @param 无。
 * @return 无。
 * @details 初始化后活动参数与候选参数完全一致，不操作PWM、Flash或任何外设。
 */
void motor_parameter_init(void);
void motor_parameter_defaults_build(motor_parameter_t *parameter);
/* Stage only the 24 V motor's electrical initial values. Keeps active
 * Hall/flux/speed PI as unverified placeholders; never activates or saves. */
bool motor_parameter_candidate_24v_profile(void);
/* Atomic scalar read; parameters change only while stopped. */
uint32_t motor_parameter_debug_get(motor_parameter_field_t field);

/**
 * @brief 在启动阶段用已校验的持久化参数替换活动值和候选值。
 * @param parameter 从Flash记录读取且待再次校验的完整参数，不允许为空。
 * @return 参数合法且当前没有试运行时返回true，否则返回false。
 * @details 仅修改RAM，不检查电机状态，不写Flash；应在控制模块初始化前调用。
 */
bool motor_parameter_boot_load(const motor_parameter_t *parameter);

/**
 * @brief 将活动参数和候选参数恢复为编译期默认值。
 * @param 无。
 * @return 当前没有候选试运行时返回true，否则返回false。
 * @details 仅修改RAM，不写Flash；调用方负责确认电机已停止且PWM关闭。
 */
bool motor_parameter_defaults_restore(void);

/**
 * @brief 原子读取当前活动电机参数。
 * @param parameter 输出完整活动参数，不允许为空。
 * @return 参数有效时返回true；传入NULL时返回false。
 */
bool motor_parameter_active_read(motor_parameter_t *parameter);

/**
 * @brief 原子读取当前活动逻辑方向配置。
 * @param 无。
 * @return false表示逻辑方向与物理正向一致，true表示逻辑方向反转。
 */
bool motor_parameter_direction_inverted_get(void);

/**
 * @brief 原子读取当前活动电机极对数。
 * @param 无。
 * @return 已校验的电机极对数，范围1..64。
 */
uint8_t motor_parameter_pole_pairs_get(void);
uint8_t motor_parameter_encoder_geometry_read(uint16_t *electrical_zero_u16);

/**
 * @brief 读取尚未生效的候选电机参数。
 * @param parameter 输出完整候选参数，不允许为空。
 * @return 参数有效时返回true；传入NULL时返回false。
 */
bool motor_parameter_candidate_read(motor_parameter_t *parameter);

/**
 * @brief 用完整参数结构替换候选参数。
 * @param parameter 待校验并写入的完整候选参数，不允许为空。
 * @return 所有字段及Hall关系合法时返回true，否则保持原候选参数并返回false。
 */
bool motor_parameter_candidate_set(const motor_parameter_t *parameter);

/**
 * @brief 修改候选参数中的一个标量字段。
 * @param field 待修改字段枚举。
 * @param value 新值；无符号字段要求非负且不得超出字段范围。
 * @return 修改后的完整候选参数合法时返回true，否则回退并返回false。
 */
bool motor_parameter_candidate_field_set(motor_parameter_field_t field,
                                         int32_t value);

/**
 * @brief 从指定参数结构读取一个标量字段。
 * @param parameter 待读取参数，不允许为空。
 * @param field 待读取字段枚举。
 * @param value 输出统一的32位有符号显示值，不允许为空。
 * @return 字段和参数有效时返回true，否则返回false。
 */
bool motor_parameter_field_value_read(const motor_parameter_t *parameter,
                                      motor_parameter_field_t field,
                                      int32_t *value);

/**
 * @brief 将完整候选参数应用为活动参数。
 * @param 无。
 * @return 候选参数合法且统一电机状态为READY、PWM关闭时返回true，否则返回false。
 * @details 更新RAM活动参数；调用方重载控制器，Flash持久化须单独执行save。
 */
bool motor_parameter_candidate_accept(void);
bool motor_parameter_encoder_zero_apply(uint16_t zero, uint8_t pole_pairs);

/**
 * @brief 在安全停止状态临时应用候选参数并备份原活动参数。
 * @param active_backup 输出试运行前的完整活动参数，不允许为空。
 * @return 候选合法、控制状态READY且PWM关闭时返回true。
 * @details 不修改候选参数、不写Flash；仅供辨识后的低功率验证使用。
 */
bool motor_parameter_trial_begin(motor_parameter_t *active_backup);

/**
 * @brief 结束试运行并恢复原活动参数。
 * @param active_backup trial_begin返回的原活动参数，不允许为空。
 * @return PWM关闭且备份合法时返回true；允许在统一控制状态FAULT下恢复。
 * @details 候选参数保持不变，便于用户继续diff、accept或discard。
 */
bool motor_parameter_trial_end(const motor_parameter_t *active_backup);

/**
 * @brief 丢弃所有候选修改并恢复为当前活动参数。
 * @param 无。
 * @return 无。
 */
void motor_parameter_candidate_discard(void);

/**
 * @brief 比较活动参数与候选参数。
 * @param diff 输出标量字段位图、Hall表变化及总变化标志，不允许为空。
 * @return 参数有效时返回true；传入NULL时返回false。
 */
bool motor_parameter_diff_read(motor_parameter_diff_t *diff);

/**
 * @brief 校验完整电机参数的范围和Hall六步闭环关系。
 * @param parameter 待校验参数，不允许为空。
 * @return 参数完整合法时返回true，否则返回false。
 */
bool motor_parameter_validate(const motor_parameter_t *parameter);

#endif /* MOTOR_PARAMETER_H */
