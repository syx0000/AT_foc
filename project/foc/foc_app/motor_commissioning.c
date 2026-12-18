/**
 * @file    motor_commissioning.c
 * @brief   电机自动辨识与标定管理器 功能实现
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include <stddef.h>
#include <string.h>
#include "at32f45x.h"
#include "inertia_identification.h"
#include "motor_board_config.h"
#include "motor_commissioning.h"
#include "motor_control.h"
#include "motor_control_config.h"
#include "motor_current_calibration.h"
#include "motor_current_control.h"
#include "motor_current_pi_design.h"
#include "motor_current_sample.h"
#include "motor_hall_calibration.h"
#include "motor_hall_decoder.h"
#include "motor_hall_offset_identification.h"
#include "motor_hall_port.h"
#include "motor_inductance_identification.h"
#include "motor_log.h"
#include "motor_open_loop.h"
#include "motor_parameter.h"
#include "motor_pwm_port.h"
#include "motor_resistance_identification.h"
#include "motor_rotor_feedback.h"
#include "motor_timebase.h"
#include "wk_system.h"

#define MOTOR_COMMISSIONING_HALL_TIMEOUT_MS 12000U
#define MOTOR_COMMISSIONING_HALL_SAMPLES 3U
#define MOTOR_COMMISSIONING_HALL_TARGET_TIMEOUT_MS 5000U
#define MOTOR_COMMISSIONING_HALL_SETTLE_MS 1000U
#define MOTOR_COMMISSIONING_FLUX_MINIMUM_FREQUENCY_MILLIHZ 10000UL
#define MOTOR_COMMISSIONING_FLUX_MINIMUM_UWB 1000L
#define MOTOR_COMMISSIONING_FLUX_MAXIMUM_UWB 200000L
#define MOTOR_COMMISSIONING_TWO_PI_X1000000 6283185LL

static volatile motor_commissioning_status_t commissioning_status;
static volatile bool commissioning_abort_requested;
static volatile bool commissioning_hall_collecting;
static volatile uint8_t commissioning_hall_previous_state;
static motor_hall_calibration_t commissioning_hall;

/* 低功率Iq测量状态码，数值与error_detail名称表一一对应。 */
typedef enum
{
  COMMISSIONING_IQ_STATUS_OK = 0,
  COMMISSIONING_IQ_STATUS_INVALID_ARGUMENT,
  COMMISSIONING_IQ_STATUS_PWM_BUSY,
  COMMISSIONING_IQ_STATUS_CONFIG_FAILED,
  COMMISSIONING_IQ_STATUS_START_FAILED,
  COMMISSIONING_IQ_STATUS_STARTUP_TIMEOUT,
  COMMISSIONING_IQ_STATUS_CONTROL_LOST,
  COMMISSIONING_IQ_STATUS_HALL_LOST,
  COMMISSIONING_IQ_STATUS_OVERCURRENT,
  COMMISSIONING_IQ_STATUS_PWM_FAULT,
  COMMISSIONING_IQ_STATUS_ABORTED
} commissioning_iq_status_t;

/* 经正式启动路径进入Hall电流闭环后的稳态统计结果。 */
typedef struct
{
  commissioning_iq_status_t status;
  int32_t direct_average_ma;
  int32_t quadrature_average_ma;
  int32_t direct_peak_ma;
  int32_t quadrature_peak_ma;
  int32_t final_direct_voltage_mv;
  int32_t final_quadrature_voltage_mv;
  int32_t direct_voltage_average_mv;
  int32_t quadrature_voltage_average_mv;
  uint32_t final_frequency_millihz;
  int8_t final_direction;
  bool final_speed_valid;
  int32_t final_phase_a_ma;
  int32_t final_phase_b_ma;
  int32_t final_phase_c_ma;
  int32_t final_direct_current_ma;
  int32_t final_quadrature_current_ma;
  uint16_t final_electrical_angle_u16;
  uint8_t final_hall_state;
  bool final_pwm_software_enabled;
  bool final_gate_driver_enabled;
  bool final_pwm_moe_enabled;
  bool final_pwm_break_active;
  bool final_nfault_high;
  uint32_t sample_count;
} commissioning_iq_result_t;

static void commissioning_error_set(motor_commissioning_error_t error,
                                    uint32_t detail);
static bool commissioning_flux_result_print(
  const commissioning_iq_result_t *measurement)
{
  motor_parameter_t candidate;
  int64_t resistive_drop_uv;
  int64_t inductive_drop_uv;
  int64_t back_emf_uv;
  int64_t flux_uwb;
  int64_t torque_constant_mnm_per_a;

  if (measurement == NULL)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 1U);
    return false;
  }
  if (!motor_parameter_candidate_read(&candidate))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 2U);
    return false;
  }
  if ((measurement->final_frequency_millihz <
       MOTOR_COMMISSIONING_FLUX_MINIMUM_FREQUENCY_MILLIHZ) ||
      (!measurement->final_speed_valid) ||
      ((measurement->final_direction != 1) && (measurement->final_direction != -1)))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 3U);
    return false;
  }

  resistive_drop_uv = (int64_t)candidate.phase_resistance_mohm *
                       measurement->quadrature_average_ma;
  inductive_drop_uv = MOTOR_COMMISSIONING_TWO_PI_X1000000 *
    (int64_t)measurement->final_frequency_millihz *
    measurement->final_direction *
    (int64_t)candidate.direct_inductance_uh *
    measurement->direct_average_ma / 1000000000000LL;
  back_emf_uv = (int64_t)measurement->quadrature_voltage_average_mv *
                1000LL - resistive_drop_uv - inductive_drop_uv;
  LOGI("Flux measurement: dir=%d frequency=%lu mHz vd/vq=%ld/%ld mV id/iq=%ld/%ld mA bemf_uv=%ld\r\n",
    (int)measurement->final_direction,
    (unsigned long)measurement->final_frequency_millihz,
    (long)measurement->direct_voltage_average_mv,
    (long)measurement->quadrature_voltage_average_mv,
    (long)measurement->direct_average_ma,
    (long)measurement->quadrature_average_ma, (long)back_emf_uv);
  /* E_q = omega_e * psi: both E_q and omega_e reverse with physical motion. */
  back_emf_uv *= measurement->final_direction;
  if (back_emf_uv <= 0LL)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 4U);
    return false;
  }

  flux_uwb = back_emf_uv * 1000000000LL /
    (MOTOR_COMMISSIONING_TWO_PI_X1000000 *
     (int64_t)measurement->final_frequency_millihz);
  if ((flux_uwb < MOTOR_COMMISSIONING_FLUX_MINIMUM_UWB) ||
      (flux_uwb > MOTOR_COMMISSIONING_FLUX_MAXIMUM_UWB))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 5U);
    return false;
  }

  torque_constant_mnm_per_a =
    (3LL * (int64_t)candidate.pole_pairs * flux_uwb + 1000LL) / 2000LL;
  candidate.flux_linkage_uwb = (uint32_t)flux_uwb;
  if (!motor_parameter_candidate_set(&candidate))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 6U);
    return false;
  }
  LOGI("Commissioning flux: PASS flux=%ld.%03ld mWb kt=%ld mNm/A bemf=%ld mV frequency=%lu mHz id/iq=%ld/%ld mA vd/vq=%ld/%ld mV\r\n",
    (long)(flux_uwb / 1000LL), (long)(flux_uwb % 1000LL),
    (long)torque_constant_mnm_per_a, (long)(back_emf_uv / 1000LL),
    (unsigned long)measurement->final_frequency_millihz,
    measurement->direct_average_ma, measurement->quadrature_average_ma,
    measurement->direct_voltage_average_mv,
    measurement->quadrature_voltage_average_mv);
  return true;
}

/** @brief 锁存当前辨识失败阶段及底层状态码。 @param error 失败阶段。 @param detail 模块原始状态码。 @return 无。 */
static void commissioning_error_set(motor_commissioning_error_t error,
                                    uint32_t detail)
{
  commissioning_status.error = error;
  commissioning_status.error_detail = detail;
}

const char *motor_commissioning_error_name_get(
  motor_commissioning_error_t error)
{
  switch (error)
  {
    case MOTOR_COMMISSIONING_ERROR_NONE: return "none";
    case MOTOR_COMMISSIONING_ERROR_ABORTED: return "aborted";
    case MOTOR_COMMISSIONING_ERROR_CURRENT_OFFSET: return "current_offset";
    case MOTOR_COMMISSIONING_ERROR_RESISTANCE: return "resistance";
    case MOTOR_COMMISSIONING_ERROR_INDUCTANCE: return "inductance";
    case MOTOR_COMMISSIONING_ERROR_HALL_SCAN: return "hall_scan";
    case MOTOR_COMMISSIONING_ERROR_HALL_OFFSET: return "hall_offset";
    case MOTOR_COMMISSIONING_ERROR_CURRENT_PI: return "current_pi";
    case MOTOR_COMMISSIONING_ERROR_CURRENT_Q: return "current_q";
    case MOTOR_COMMISSIONING_ERROR_PARAMETER: return "parameter";
    case MOTOR_COMMISSIONING_ERROR_FLUX: return "flux";
    case MOTOR_COMMISSIONING_ERROR_INERTIA: return "inertia";
    case MOTOR_COMMISSIONING_ERROR_SPEED_PI: return "speed_pi";
    default: return "unknown";
  }
}

const char *motor_commissioning_error_detail_name_get(
  motor_commissioning_error_t error, uint32_t detail)
{
  if (error == MOTOR_COMMISSIONING_ERROR_NONE) return "none";
  if (error == MOTOR_COMMISSIONING_ERROR_ABORTED) return "requested";
  if (error == MOTOR_COMMISSIONING_ERROR_SPEED_PI)
    return detail == 1U ? "model_missing" : "gain_out_of_range";
  if (error == MOTOR_COMMISSIONING_ERROR_INERTIA)
  {
    switch ((inertia_identification_status_t)detail)
    {
      case INERTIA_IDENT_CANCELLED: return "cancelled";
      case INERTIA_IDENT_TIMEOUT: return "timeout";
      case INERTIA_IDENT_FEEDBACK: return "feedback_or_not_still";
      case INERTIA_IDENT_OVERCURRENT: return "overcurrent";
      case INERTIA_IDENT_OUTPUT_ERROR: return "control_output_failed";
      case INERTIA_IDENT_INVALID_RESULT: return "measurement_rejected";
      case INERTIA_IDENT_OVERSPEED: return "overspeed";
      default: return "unknown";
    }
  }
  if (error == MOTOR_COMMISSIONING_ERROR_CURRENT_OFFSET)
    return (detail == 1U) ? "calibration_failed" :
           ((detail == 2U) ? "offset_apply_failed" : "unknown");
  if (error == MOTOR_COMMISSIONING_ERROR_RESISTANCE)
  {
    static const char *const names[] = {"ok", "invalid_state",
      "bus_voltage_invalid", "pwm_enable_failed", "overcurrent",
      "driver_fault", "current_too_low"};
    return (detail < (sizeof(names) / sizeof(names[0]))) ? names[detail] : "unknown";
  }
  if (error == MOTOR_COMMISSIONING_ERROR_INDUCTANCE)
  {
    static const char *const names[] = {"ok", "invalid_argument",
      "invalid_state", "bus_voltage_invalid", "pwm_enable_failed",
      "overcurrent", "driver_fault", "current_too_low", "impedance_invalid"};
    return (detail < (sizeof(names) / sizeof(names[0]))) ? names[detail] : "unknown";
  }
  if (error == MOTOR_COMMISSIONING_ERROR_HALL_SCAN)
  {
    static const char *const names[] = {"ok", "invalid_argument",
      "invalid_state", "duplicate_state", "non_adjacent_state",
      "multiple_successor", "timestamp_invalid", "incomplete_sequence",
      "sector_angle_invalid", "edge_deviation_exceeded",
      "reverse_mismatch", "sequence_error"};
    if (detail < (sizeof(names) / sizeof(names[0]))) return names[detail];
    if (detail == 100U) return "port_sample_failed";
    if (detail == 101U) return "open_loop_start_failed";
    if (detail == 102U) return "scan_timeout";
    if (detail == 103U) return "result_invalid";
    if (detail == 104U) return "target_frequency_not_reached_or_lost";
    return "unknown";
  }
  if (error == MOTOR_COMMISSIONING_ERROR_HALL_OFFSET)
  {
    if (detail == 1U) return "candidate_read_failed";
    if (detail == 2U) return "measurement_failed";
    if (detail == 3U) return "invalid_argument";
    if (detail == 4U) return "quadrature_voltage_too_low";
    if (detail == 5U) return "correction_exceeded";
    if (detail == 6U) return "candidate_update_failed";
    return "unknown";
  }
  if (error == MOTOR_COMMISSIONING_ERROR_CURRENT_Q)
  {
    static const char *const names[] = {"ok", "invalid_argument",
      "pwm_busy", "config_failed", "start_failed", "startup_timeout",
      "control_lost", "hall_lost", "overcurrent", "pwm_fault", "aborted"};
    return (detail < (sizeof(names) / sizeof(names[0]))) ? names[detail] : "unknown";
  }
  if (error == MOTOR_COMMISSIONING_ERROR_CURRENT_PI)
    return (detail == 1U) ? "pi_design_failed" : "unknown";
  if (error == MOTOR_COMMISSIONING_ERROR_PARAMETER)
    return (detail == 1U) ? "candidate_update_failed" :
           ((detail == 2U) ? "trial_or_restore_failed" : "unknown");
  if (error == MOTOR_COMMISSIONING_ERROR_FLUX)
  {
    static const char *const names[] = {"ok", "measurement_failed",
      "candidate_read_failed", "frequency_too_low", "back_emf_invalid",
      "flux_out_of_range", "candidate_update_failed"};
    return (detail < (sizeof(names) / sizeof(names[0]))) ? names[detail] : "unknown";
  }
  return (detail == 1U) ? "test_failed" : "unknown";
}

/** @brief 原子更新当前任务步骤号。@param step 从1开始的步骤号。@return 无。 */
static void commissioning_step_set(uint32_t step)
{
  commissioning_status.step = step;
}

/** @brief 按当前活动参数和原始Hall状态重载运行时解码器。 @param 无。 @return 成功返回true。 */
static bool commissioning_hall_decoder_reload(void)
{
  motor_parameter_t p; motor_hall_port_sample_t raw;
  return motor_parameter_active_read(&p) && motor_hall_port_sample_read(&raw) &&
    motor_hall_decoder_init(p.hall_positive_next,system_core_clock,
                            raw.state,raw.timestamp_cycles) &&
    motor_current_control_parameter_reload();
}

/** @brief 保存退出时的电流环、相电流、转子和PWM快照。 @param result 结果。 @return 无。 */
static void commissioning_iq_snapshot(commissioning_iq_result_t *result)
{
  motor_current_control_status_t control;
  motor_current_sample_state_t current;
  motor_rotor_feedback_t rotor;
  motor_pwm_port_status_t pwm;

  if (motor_current_control_status_read(&control))
  {
    result->final_direct_current_ma = control.direct_feedback_ma;
    result->final_quadrature_current_ma = control.quadrature_feedback_ma;
    result->final_direct_voltage_mv = control.direct_voltage_mv;
    result->final_quadrature_voltage_mv = control.quadrature_voltage_mv;
    result->final_electrical_angle_u16 = control.electrical_angle_u16;
  }
  if (motor_current_sample_state_read(&current))
  {
    result->final_phase_a_ma = current.phase_a_ma;
    result->final_phase_b_ma = current.phase_b_ma;
    result->final_phase_c_ma = current.phase_c_ma;
  }
  if (motor_rotor_feedback_read(&rotor))
  {
    result->final_frequency_millihz = rotor.electrical_frequency_millihz;
    result->final_direction = rotor.direction;
    result->final_speed_valid = rotor.speed_valid;
    result->final_hall_state = rotor.source_state;
  }
  if (motor_pwm_port_status_read(&pwm))
  {
    result->final_pwm_software_enabled = pwm.software_output_enabled;
    result->final_gate_driver_enabled = pwm.gate_driver_enabled;
    result->final_pwm_moe_enabled = pwm.timer_main_output_enabled;
    result->final_pwm_break_active = pwm.break_flag_active;
    result->final_nfault_high = pwm.nfault_high;
  }
}

/** @brief 按电流环/电流采样故障归类测量失败原因。 @return 状态码。 */
static commissioning_iq_status_t commissioning_iq_fault_status_get(void)
{
  motor_current_control_status_t control;
  motor_current_sample_state_t current;

  if (motor_current_sample_state_read(&current) && current.overcurrent_fault)
    return COMMISSIONING_IQ_STATUS_OVERCURRENT;
  if (motor_current_control_status_read(&control))
  {
    if (control.fault == MOTOR_CURRENT_CONTROL_FAULT_HALL)
      return COMMISSIONING_IQ_STATUS_HALL_LOST;
    if (control.fault == MOTOR_CURRENT_CONTROL_FAULT_OVERCURRENT)
      return COMMISSIONING_IQ_STATUS_OVERCURRENT;
    if (control.fault == MOTOR_CURRENT_CONTROL_FAULT_PWM)
      return COMMISSIONING_IQ_STATUS_PWM_FAULT;
  }
  return COMMISSIONING_IQ_STATUS_CONTROL_LOST;
}

/**
 * @brief 经正式电流启动路径进入Hall电流闭环，测量低Iq稳态平均值。
 * @param result 输出统计及快照，不允许为空。
 * @param direct_kp_q15 d轴比例增益。
 * @param quadrature_kp_q15 q轴比例增益。
 * @param integral_gain_q15 dq共用积分增益。
 * @return 启动、稳定等待和统计全部完成返回true。
 * @details 低功率限压/限流配置只在本次测量期间有效，退出时由调用方的
 *          参数重载恢复正式限制。主循环1 ms轮询，所有等待均有超时。
 */
static bool commissioning_iq_measure(commissioning_iq_result_t *result,
                                     int32_t direct_kp_q15,
                                     int32_t quadrature_kp_q15,
                                     int32_t integral_gain_q15)
{
  motor_current_control_config_t config;
  motor_current_control_command_t command;
  motor_current_control_status_t control;
  motor_control_status_t status;
  int64_t id_sum = 0, iq_sum = 0, vd_sum = 0, vq_sum = 0;
  uint32_t elapsed_ms;
  uint32_t count = 0U;
  int32_t value;
  bool flux_task = (commissioning_status.task == MOTOR_COMMISSIONING_TASK_FLUX);
  motor_parameter_t measurement_parameter;
  uint32_t settle_ms;
  uint32_t measure_ms;

  if (result == NULL) return false;
  (void)memset(result, 0, sizeof(*result));
  if ((direct_kp_q15 <= 0) || (quadrature_kp_q15 <= 0) ||
      (integral_gain_q15 <= 0))
  {
    result->status = COMMISSIONING_IQ_STATUS_INVALID_ARGUMENT;
    return false;
  }
  if (motor_pwm_port_output_is_enabled())
  {
    result->status = COMMISSIONING_IQ_STATUS_PWM_BUSY;
    return false;
  }

  if (!motor_parameter_active_read(&measurement_parameter)) return false;
  settle_ms = flux_task ? measurement_parameter.flux_settle_ms :
                         measurement_parameter.offset_settle_ms;
  measure_ms = flux_task ? measurement_parameter.flux_measure_ms :
                          measurement_parameter.offset_measure_ms;
  config.direct_kp_q15 = direct_kp_q15;
  config.quadrature_kp_q15 = quadrature_kp_q15;
  config.integral_gain_q15 = integral_gain_q15;
  config.voltage_limit_percent = flux_task ? measurement_parameter.flux_voltage_pct :
                                           measurement_parameter.offset_voltage_pct;
  config.hard_voltage_limit_mv = (int32_t)(flux_task ? measurement_parameter.flux_voltage_mv :
                                                    measurement_parameter.offset_voltage_mv);
  config.command_limit_ma = MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA;
  config.abort_current_ma = MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA;
  if (!motor_current_control_config_set(&config))
  {
    result->status = COMMISSIONING_IQ_STATUS_CONFIG_FAILED;
    return false;
  }

  /* 逻辑方向的正Iq，与正式"current start 0 <iq>"同一条I/F→Hall路径。 */
  command.direct_reference_ma = 0;
  command.quadrature_reference_ma = (int32_t)(flux_task ? measurement_parameter.flux_iq_ma :
                                                       measurement_parameter.offset_iq_ma);
  if (!motor_control_current_control_start(&command))
  {
    result->status = COMMISSIONING_IQ_STATUS_START_FAILED;
    commissioning_iq_snapshot(result);
    return false;
  }

  for (elapsed_ms = 0U; ; elapsed_ms++)
  {
    motor_control_poll();
    if (commissioning_abort_requested)
    {
      result->status = COMMISSIONING_IQ_STATUS_ABORTED;
      break;
    }
    if ((!motor_control_status_read(&status)) ||
        (status.state == MOTOR_CONTROL_STATE_FAULT) ||
        (!motor_current_control_status_read(&control)))
    {
      result->status = commissioning_iq_fault_status_get();
      break;
    }
    if (status.state == MOTOR_CONTROL_STATE_CURRENT_STARTING)
    {
      if (elapsed_ms >= MOTOR_COMMISSIONING_IQ_STARTUP_TIMEOUT_MS)
      {
        result->status = COMMISSIONING_IQ_STATUS_STARTUP_TIMEOUT;
        break;
      }
      wk_delay_ms(1U);
      continue;
    }
    if ((status.state != MOTOR_CONTROL_STATE_CURRENT_CONTROL) ||
        (control.state != MOTOR_CURRENT_CONTROL_RUNNING))
    {
      result->status = commissioning_iq_fault_status_get();
      break;
    }
    break; /* 已进入Hall电流闭环。 */
  }
  if (result->status != COMMISSIONING_IQ_STATUS_OK)
  {
    commissioning_iq_snapshot(result);
    motor_control_stop();
    return false;
  }

  /* 闭环稳定等待。 */
  for (elapsed_ms = 0U; elapsed_ms < settle_ms +
                                     measure_ms;
       elapsed_ms++)
  {
    wk_delay_ms(1U);
    motor_control_poll();
    if (commissioning_abort_requested)
    {
      result->status = COMMISSIONING_IQ_STATUS_ABORTED;
      break;
    }
    if ((!motor_control_status_read(&status)) ||
        (status.state != MOTOR_CONTROL_STATE_CURRENT_CONTROL) ||
        (!motor_current_control_status_read(&control)) ||
        (control.state != MOTOR_CURRENT_CONTROL_RUNNING))
    {
      result->status = commissioning_iq_fault_status_get();
      break;
    }
    if (elapsed_ms < settle_ms) continue;
    id_sum += control.direct_feedback_ma;
    iq_sum += control.quadrature_feedback_ma;
    vd_sum += control.direct_voltage_mv;
    vq_sum += control.quadrature_voltage_mv;
    count++;
    value = (control.direct_feedback_ma < 0) ?
      -control.direct_feedback_ma : control.direct_feedback_ma;
    if (value > result->direct_peak_ma) result->direct_peak_ma = value;
    value = (control.quadrature_feedback_ma < 0) ?
      -control.quadrature_feedback_ma : control.quadrature_feedback_ma;
    if (value > result->quadrature_peak_ma) result->quadrature_peak_ma = value;
  }

  commissioning_iq_snapshot(result);
  motor_control_stop();
  result->sample_count = count;
  if ((result->status != COMMISSIONING_IQ_STATUS_OK) || (count == 0U))
  {
    if (result->status == COMMISSIONING_IQ_STATUS_OK)
      result->status = COMMISSIONING_IQ_STATUS_CONTROL_LOST;
    return false;
  }
  result->direct_average_ma = (int32_t)(id_sum / (int64_t)count);
  result->quadrature_average_ma = (int32_t)(iq_sum / (int64_t)count);
  result->direct_voltage_average_mv = (int32_t)(vd_sum / (int64_t)count);
  result->quadrature_voltage_average_mv = (int32_t)(vq_sum / (int64_t)count);
  return true;
}


void motor_commissioning_init(void)
{
  commissioning_status.state = MOTOR_COMMISSIONING_IDLE;
  commissioning_status.task = MOTOR_COMMISSIONING_TASK_NONE;
  commissioning_status.step = 0U; commissioning_status.error = MOTOR_COMMISSIONING_ERROR_NONE;
  commissioning_status.error_detail = 0U;
  commissioning_status.run_count = 0U;
  commissioning_abort_requested = false; commissioning_hall_collecting = false;
}

static bool commissioning_ready(void)
{
  motor_control_status_t status;
  return motor_control_status_read(&status) &&
    (status.state == MOTOR_CONTROL_STATE_READY) &&
    (!motor_pwm_port_output_is_enabled());
}

static bool commissioning_offset_run(void)
{
  motor_current_calibration_result_t result;
  if (!motor_current_calibration_run(1024U, 500U, &result)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_CURRENT_OFFSET, 1U); return false;
  }
  if (!motor_current_sample_offsets_set(result.phase_a_offset_raw,
                                        result.phase_b_offset_raw)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_CURRENT_OFFSET, 2U); return false;
  }
  LOGI("Commissioning current offset: PASS a=%u b=%u samples=%lu\r\n",
    result.phase_a_offset_raw, result.phase_b_offset_raw, result.sample_count);
  return true;
}

static bool commissioning_resistance_run(void)
{
  motor_resistance_identification_result_t result;
  if (!motor_resistance_identification_run(&result)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_RESISTANCE,
                            (uint32_t)result.status); return false;
  }
  if (!motor_parameter_candidate_field_set(
      MOTOR_PARAMETER_FIELD_PHASE_RESISTANCE_MOHM,
      (int32_t)result.resistance_average_mohm)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U); return false;
  }
  LOGI("Commissioning Rs: PASS phase=%lu mOhm (single_point=%lu) low=%u mV/%ld mA high=%u mV/%ld mA offset=%ld mV samples=%lu candidate=1\r\n",
    result.resistance_average_mohm, result.resistance_via_phase_a_mohm,
    result.low_voltage_mv, result.low_current_ma,
    result.applied_voltage_mv, result.phase_a_average_ma,
    result.offset_voltage_mv, result.sample_count);
  return true;
}

static bool commissioning_inductance_run(void)
{
  motor_parameter_t p; motor_inductance_identification_result_t result;
  motor_current_sample_state_t current = {0};
  motor_pwm_port_status_t pwm = {0};
  if (!motor_parameter_candidate_read(&p)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U); return false;
  }
  if (!motor_inductance_identification_run(p.phase_resistance_mohm, &result)) {
    (void)motor_current_sample_state_read(&current);
    (void)motor_pwm_port_status_read(&pwm);
    LOGE("Commissioning L diag: status=%u phase=%ld/%ld/%ld mA oc_count=%lu oc=%u trip=%ld/%ld/%ld mA pwm_sw/gate/moe/bif/nfault=%u/%u/%u/%u/%u\r\n",
      (unsigned int)result.status, current.phase_a_ma, current.phase_b_ma,
      current.phase_c_ma, (unsigned long)current.overcurrent_count,
      current.overcurrent_fault ? 1U : 0U,
      current.overcurrent_trip_phase_a_ma,
      current.overcurrent_trip_phase_b_ma,
      current.overcurrent_trip_phase_c_ma,
      pwm.software_output_enabled ? 1U : 0U,
      pwm.gate_driver_enabled ? 1U : 0U,
      pwm.timer_main_output_enabled ? 1U : 0U,
      pwm.break_flag_active ? 1U : 0U, pwm.nfault_high ? 1U : 0U);
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_INDUCTANCE,
                            (uint32_t)result.status); return false;
  }
  p.direct_inductance_uh = result.direct_inductance_uh;
  p.quadrature_inductance_uh = result.quadrature_inductance_uh;
  if (!motor_parameter_candidate_set(&p)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U); return false;
  }
  LOGI("Commissioning L: PASS ld=%lu lq=%lu uH id_amp=%lu iq_amp=%lu mA candidate=1\r\n",
    result.direct_inductance_uh, result.quadrature_inductance_uh,
    result.direct_current_amplitude_ma, result.quadrature_current_amplitude_ma);
  return true;
}

static bool commissioning_pi_run(void)
{
  motor_parameter_t p; motor_current_pi_design_result_t result;
  if (!motor_parameter_candidate_read(&p) ||
      !motor_current_pi_design(p.phase_resistance_mohm, p.direct_inductance_uh,
        p.quadrature_inductance_uh, p.current_loop_bandwidth_hz,
        MOTOR_PWM_FREQUENCY_HZ, &result)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_CURRENT_PI, 1U); return false;
  }
  p.current_d_kp_q15=result.direct_kp_q15; p.current_q_kp_q15=result.quadrature_kp_q15;
  p.current_ki_q15=result.integral_gain_q15;
  if (!motor_parameter_candidate_set(&p)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U); return false;
  }
  LOGI("Commissioning current PI: PASS kp_d=%ld kp_q=%ld ki=%ld candidate=1\r\n",
    result.direct_kp_q15,result.quadrature_kp_q15,result.integral_gain_q15);
  return true;
}

/**
 * @brief 临时应用候选参数并执行一次正Iq低功率闭环测量。
 * @param result 输出稳定段dq电压及电流统计，不允许为空。
 * @return 测试完成且原活动参数及Hall解码器均恢复时返回true。
 */
static bool commissioning_offset_measurement_run(
  commissioning_iq_result_t *result)
{
  motor_parameter_t backup;
  motor_parameter_t trial;
  bool measurement_ok = false;
  bool restore_ok;

  if (!motor_parameter_trial_begin(&backup)) return false;
  if (motor_parameter_active_read(&trial) &&
      commissioning_hall_decoder_reload())
  {
    measurement_ok = commissioning_iq_measure(
      result, trial.current_d_kp_q15, trial.current_q_kp_q15,
      trial.current_ki_q15);
  }
  motor_control_stop();
  restore_ok = motor_parameter_trial_end(&backup) &&
               commissioning_hall_decoder_reload();
  return measurement_ok && restore_ok;
}

/**
 * @brief 根据正Iq闭环稳定段平均Vd/Vq生成Hall转子补偿候选值。
 * @param measurement 输出本次低功率测量结果，不允许为空。
 * @return 测量、角度求解和候选参数更新全部成功时返回true。
 */
static bool commissioning_hall_offset_run(
  commissioning_iq_result_t *measurement)
{
  motor_parameter_t candidate;
  motor_hall_offset_identification_input_t input;
  motor_hall_offset_identification_result_t result;

  if ((measurement == NULL) ||
      (!motor_parameter_candidate_read(&candidate)))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_OFFSET, 1U);
    return false;
  }
  if (!commissioning_offset_measurement_run(measurement))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_OFFSET, 2U);
    return false;
  }

  input.direct_voltage_mv = measurement->direct_voltage_average_mv;
  input.quadrature_voltage_mv = measurement->quadrature_voltage_average_mv;
  input.current_offset_u16 = candidate.hall_rotor_offset_u16;
  input.maximum_correction_u16 =
    MOTOR_HALL_OFFSET_MAXIMUM_CORRECTION_U16;
  input.minimum_quadrature_voltage_mv =
    MOTOR_HALL_OFFSET_MINIMUM_VQ_MV;
  LOGI("Hall offset measurement: inverted=%u vd/vq=%ld/%ld mV id/iq=%ld/%ld mA frequency=%lu mHz\r\n",
    (unsigned int)candidate.direction_inverted,
    (long)input.direct_voltage_mv, (long)input.quadrature_voltage_mv,
    (long)measurement->direct_average_ma, (long)measurement->quadrature_average_ma,
    (unsigned long)measurement->final_frequency_millihz);
  if (!motor_hall_offset_identify_directional(&input,
        candidate.direction_inverted != 0U, &result))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_OFFSET,
                            3U + (uint32_t)result.status - 1U);
    return false;
  }

  candidate.hall_rotor_offset_u16 = result.candidate_offset_u16;
  if (!motor_parameter_candidate_set(&candidate))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_OFFSET, 6U);
    return false;
  }
  LOGI("Commissioning Hall offset: PASS old=%u correction=%d (%u.%u deg) candidate=%u vd/vq=%ld/%ld mV candidate=1\r\n",
    input.current_offset_u16, result.correction_u16,
    result.correction_degrees_x10 / 10U,
    result.correction_degrees_x10 % 10U,
    result.candidate_offset_u16, input.direct_voltage_mv,
    input.quadrature_voltage_mv);
  return true;
}

void motor_commissioning_hall_edge_process(void)
{
  motor_hall_port_sample_t sample; motor_open_loop_status_t open;
  uint8_t state; bool enough=true;
  if (!commissioning_hall_collecting ||
      !motor_hall_port_sample_read(&sample) || (sample.state==0U) || (sample.state==7U) ||
      !motor_open_loop_status_read(&open)) return;
  if (sample.state == commissioning_hall_previous_state) return;
  if (motor_hall_calibration_edge_add(&commissioning_hall,
      commissioning_hall_previous_state, sample.state,
      open.electrical_angle_u16, sample.timestamp_cycles) != 0)
    commissioning_hall_collecting=false;
  commissioning_hall_previous_state=sample.state;
  for(state=1U;state<=6U;state++)
  {
    uint32_t count=(commissioning_hall.state==MOTOR_HALL_CALIBRATION_FORWARD_SCAN)?
      commissioning_hall.forward_angle[state].count:commissioning_hall.reverse_angle[state].count;
    if(count<MOTOR_COMMISSIONING_HALL_SAMPLES) enough=false;
  }
  if(enough) commissioning_hall_collecting=false;
}

static bool commissioning_hall_direction_run(int8_t direction)
{
  motor_open_loop_command_t command; motor_hall_port_sample_t sample;
  motor_control_status_t motor_status;
  motor_open_loop_status_t open_loop_status;
  motor_hall_calibration_error_t scan_error;
  uint32_t start;
  uint32_t timeout=(system_core_clock/1000U)*MOTOR_COMMISSIONING_HALL_TIMEOUT_MS;
  int32_t physical_target_frequency_millihz;
  uint8_t state;
  bool target_reached=false;
  bool scan_control_valid=true;

  (void)memset(&motor_status, 0, sizeof(motor_status));
  (void)memset(&open_loop_status, 0, sizeof(open_loop_status));
  commissioning_hall_collecting=false;
  if (motor_hall_calibration_scan_begin(&commissioning_hall,direction) !=
      MOTOR_HALL_CALIBRATION_OK) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN,
      (commissioning_hall.error != MOTOR_HALL_CALIBRATION_OK) ?
      (uint32_t)commissioning_hall.error : 100U); return false;
  }
  /* 使用旋转的正Vd磁场，使开环命令角直接表示Hall标定的励磁轴。 */
  command.direct_voltage_mv=((int32_t)motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_HALL_SCAN_MV));
  command.quadrature_voltage_mv=0;
  physical_target_frequency_millihz=
    direction*((int32_t)motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_HALL_SCAN_MHZ));
  command.target_frequency_millihz=physical_target_frequency_millihz;
  /* 统一入口接收逻辑方向；辨识流程中的direction指定物理扫描方向。 */
  if (motor_parameter_direction_inverted_get())
    command.target_frequency_millihz=-command.target_frequency_millihz;
  command.acceleration_millihz_per_s=((int32_t)motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_HALL_SCAN_MHZ));
  if (!motor_control_open_loop_start(&command)) {
    commissioning_hall_collecting=false;
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 101U);
    return false;
  }

  /* 加速阶段不采样；达到目标频率后再等待负载角稳定。 */
  start=motor_timebase_cycles_get();
  while (!commissioning_abort_requested &&
         (motor_timebase_cycles_elapsed(start) <
          ((system_core_clock/1000U)*MOTOR_COMMISSIONING_HALL_TARGET_TIMEOUT_MS)))
  {
    motor_control_poll();
    if (!motor_control_status_read(&motor_status) ||
        (motor_status.state != MOTOR_CONTROL_STATE_OPEN_LOOP) ||
        !motor_open_loop_status_read(&open_loop_status))
      break;
    if ((open_loop_status.state == MOTOR_OPEN_LOOP_RUNNING) &&
        (open_loop_status.actual_frequency_millihz ==
         physical_target_frequency_millihz))
    {
      target_reached=true;
      break;
    }
    wk_delay_ms(1U);
  }
  if (commissioning_abort_requested) {
    motor_control_stop();
    return false;
  }
  if (!target_reached) {
    LOGE("Hall scan target wait failed: logical=%ld physical=%ld actual=%ld mHz motor=%u open=%u\r\n",
      (long)command.target_frequency_millihz,
      (long)physical_target_frequency_millihz,
      (long)open_loop_status.actual_frequency_millihz,
      (unsigned int)motor_status.state, (unsigned int)open_loop_status.state);
    motor_control_stop();
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 104U);
    return false;
  }

  start=motor_timebase_cycles_get();
  while (!commissioning_abort_requested &&
         (motor_timebase_cycles_elapsed(start) <
          ((system_core_clock/1000U)*MOTOR_COMMISSIONING_HALL_SETTLE_MS)))
  {
    motor_control_poll();
    if (!motor_control_status_read(&motor_status) ||
        (motor_status.state != MOTOR_CONTROL_STATE_OPEN_LOOP) ||
        !motor_open_loop_status_read(&open_loop_status) ||
        (open_loop_status.state != MOTOR_OPEN_LOOP_RUNNING) ||
        (open_loop_status.actual_frequency_millihz !=
         physical_target_frequency_millihz))
    {
      LOGE("Hall scan settle failed: logical=%ld physical=%ld actual=%ld mHz motor=%u open=%u\r\n",
        (long)command.target_frequency_millihz,
        (long)physical_target_frequency_millihz,
        (long)open_loop_status.actual_frequency_millihz,
        (unsigned int)motor_status.state, (unsigned int)open_loop_status.state);
      motor_control_stop();
      commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 104U);
      return false;
    }
    wk_delay_ms(1U);
  }
  if (commissioning_abort_requested) {
    motor_control_stop();
    return false;
  }
  if (!motor_hall_port_sample_read(&sample) ||
      (sample.state < 1U) || (sample.state > 6U)) {
    motor_control_stop();
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 100U);
    return false;
  }

  commissioning_hall_previous_state=sample.state;
  commissioning_hall_collecting=true;
  start=motor_timebase_cycles_get();
  while (commissioning_hall_collecting && !commissioning_abort_requested &&
         motor_timebase_cycles_elapsed(start)<timeout) {
    motor_control_poll();
    if (!motor_control_status_read(&motor_status) ||
        (motor_status.state != MOTOR_CONTROL_STATE_OPEN_LOOP))
    {
      scan_control_valid=false;
      commissioning_hall_collecting=false;
    }
    else
      wk_delay_ms(1U);
  }
  commissioning_hall_collecting=false; motor_control_stop();
  if (commissioning_abort_requested) return false;
  if (!scan_control_valid) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 104U);
    return false;
  }
  if (commissioning_hall.state == MOTOR_HALL_CALIBRATION_FAULT) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN,
                            (uint32_t)commissioning_hall.error); return false;
  }
  if (motor_timebase_cycles_elapsed(start)>=timeout) {
    (void)motor_hall_port_sample_read(&sample);
    LOGE("Hall scan timeout: dir=%d hall=%u raw_edges=%lu target=%ld mHz samples=%lu/%lu/%lu/%lu/%lu/%lu\r\n",
      (int)direction, (unsigned int)sample.state, (unsigned long)sample.edge_count,
      (long)physical_target_frequency_millihz,
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[1].count : commissioning_hall.reverse_angle[1].count),
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[2].count : commissioning_hall.reverse_angle[2].count),
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[3].count : commissioning_hall.reverse_angle[3].count),
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[4].count : commissioning_hall.reverse_angle[4].count),
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[5].count : commissioning_hall.reverse_angle[5].count),
      (unsigned long)((direction > 0) ? commissioning_hall.forward_angle[6].count : commissioning_hall.reverse_angle[6].count));
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 102U); return false;
  }
  scan_error = motor_hall_calibration_scan_end(&commissioning_hall);
  if (scan_error != MOTOR_HALL_CALIBRATION_OK) {
    for (state=1U; state<=6U; state++) {
      const motor_hall_calibration_angle_accumulator_t *forward =
        &commissioning_hall.forward_angle[state];
      const motor_hall_calibration_angle_accumulator_t *reverse =
        &commissioning_hall.reverse_angle[state];
      uint16_t forward_mean = forward->reference_angle_u16;
      uint16_t reverse_mean = reverse->reference_angle_u16;
      uint16_t difference = 0U;

      if (forward->count != 0U)
        forward_mean = (uint16_t)(forward_mean +
          (int32_t)(forward->delta_sum / (int64_t)forward->count));
      if (reverse->count != 0U)
        reverse_mean = (uint16_t)(reverse_mean +
          (int32_t)(reverse->delta_sum / (int64_t)reverse->count));
      if ((forward->count != 0U) && (reverse->count != 0U)) {
        int16_t signed_difference = (int16_t)(reverse_mean-forward_mean);
        difference = (uint16_t)((signed_difference < 0) ?
          -(int32_t)signed_difference : signed_difference);
      }
      LOGE("Commissioning Hall diag: direction=%ld state=%u samples=%lu/%lu mean=%u/%u difference=%u f_delta=%ld/%ld r_delta=%ld/%ld\r\n",
        (long)direction,state,(unsigned long)forward->count,
        (unsigned long)reverse->count,forward_mean,reverse_mean,difference,
        (long)forward->minimum_delta,(long)forward->maximum_delta,
        (long)reverse->minimum_delta,(long)reverse->maximum_delta);
    }
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN,
                            (uint32_t)scan_error); return false;
  }
  return true;
}

static bool commissioning_hall_run(void)
{
  motor_hall_calibration_config_t config={MOTOR_COMMISSIONING_HALL_SAMPLES,7000U,15000U,1200U,2000U,0U};
  motor_hall_calibration_result_t result; motor_parameter_t p;
  /* ISR在每个状态达到样本数后仍会继续采集，因此使用固定扫描时间形成多圈样本。 */
  if (motor_hall_calibration_init(&commissioning_hall,&config)!=0) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN,
                            (uint32_t)commissioning_hall.error); return false;
  }
  commissioning_hall_collecting=true;
  /* direction_run以超时作为失败，故由边沿处理在全部状态达到门槛时结束采集。 */
  if (!commissioning_hall_direction_run(1) || !commissioning_hall_direction_run(-1) ||
      !motor_hall_calibration_result_get(&commissioning_hall,&result) ||
      !motor_parameter_candidate_read(&p)) {
    if (commissioning_status.error == MOTOR_COMMISSIONING_ERROR_NONE)
      commissioning_error_set(MOTOR_COMMISSIONING_ERROR_HALL_SCAN, 103U);
    return false;
  }
  for (uint8_t i=0U;i<8U;i++){p.hall_positive_next[i]=result.positive_next[i];p.hall_entry_angle_u16[i]=result.entry_angle_u16[i];}
  if (!motor_parameter_candidate_set(&p)) {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U); return false;
  }
  LOGI("Commissioning Hall: PASS max_dev=%u reverse_residual=%u candidate=1\r\n",
    result.maximum_edge_deviation_u16,
    result.maximum_forward_reverse_residual_u16);
  LOGI("Commissioning Hall next: %u/%u/%u/%u/%u/%u\r\n",
    (unsigned int)result.positive_next[1],
    (unsigned int)result.positive_next[2],
    (unsigned int)result.positive_next[3],
    (unsigned int)result.positive_next[4],
    (unsigned int)result.positive_next[5],
    (unsigned int)result.positive_next[6]);
  LOGI("Commissioning Hall angle: %u/%u/%u/%u/%u/%u\r\n",
    (unsigned int)result.entry_angle_u16[1],
    (unsigned int)result.entry_angle_u16[2],
    (unsigned int)result.entry_angle_u16[3],
    (unsigned int)result.entry_angle_u16[4],
    (unsigned int)result.entry_angle_u16[5],
    (unsigned int)result.entry_angle_u16[6]);
  return true;
}

static bool commissioning_speed_pi_run(void)
{
  motor_parameter_t candidate;
  if (!motor_parameter_candidate_read(&candidate) ||
      candidate.speed_inertia_nkg_m2 == 0U || candidate.flux_linkage_uwb == 0U ||
      candidate.pole_pairs == 0U)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_SPEED_PI, 1U);
    return false;
  }

  const double two_pi = 6.283185307179586;
  const double inertia = candidate.speed_inertia_nkg_m2 / 1000000000.0;
  const double torque_constant = 1.5 * candidate.pole_pairs *
    (candidate.flux_linkage_uwb / 1000000.0);
  const double omega = two_pi * MOTOR_SPEED_PI_TUNING_BANDWIDTH_HZ;
  const double kp_q20 = inertia * omega / torque_constant * (two_pi / 60.0) * 1048576.0;
  /* Flash Ki keeps the 1 ms parameter convention; the ADC speed loop scales it. */
  const double ki_q20 = kp_q20 * omega /
    (MOTOR_SPEED_PI_TUNING_ZERO_RATIO * MOTOR_SPEED_LOOP_FREQUENCY_HZ);
  if (!(kp_q20 >= 0.5 && kp_q20 <= INT32_MAX - 0.5 &&
        ki_q20 >= 0.5 && ki_q20 <= INT32_MAX - 0.5))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_SPEED_PI, 2U);
    return false;
  }

  candidate.speed_kp_q20 = (int32_t)(kp_q20 + 0.5);
  candidate.speed_ki_q20 = (int32_t)(ki_q20 + 0.5);
  if (!motor_parameter_candidate_set(&candidate))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U);
    return false;
  }
  LOGI("Commissioning speed PI: PASS kp_q20=%ld ki_q20=%ld bandwidth_hz=%u candidate=1\r\n",
    (long)candidate.speed_kp_q20, (long)candidate.speed_ki_q20,
    (unsigned int)MOTOR_SPEED_PI_TUNING_BANDWIDTH_HZ);
  return true;
}

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
#define COMMISSIONING_INERTIA_MAX_MS 60000U
#define COMMISSIONING_INERTIA_SAMPLES_PER_MS (MOTOR_PWM_FREQUENCY_HZ / 1000U)
#define COMMISSIONING_INERTIA_CURRENT_MAX_MA 24000L
#define COMMISSIONING_INERTIA_STOP_MRPM 30000L

static inertia_identification_t commissioning_inertia;
static volatile bool commissioning_inertia_active;
static volatile uint32_t commissioning_inertia_last_tick_cycles;
static uint32_t commissioning_inertia_current_count;
static int32_t commissioning_inertia_iq_ma;

static void commissioning_inertia_end(inertia_identification_status_t status)
{
  commissioning_inertia.capture.status = status;
  motor_current_control_stop();
  commissioning_inertia_active = false;
}

void motor_commissioning_inertia_fast_process(void)
{
  if (!commissioning_inertia_active) return;

  motor_current_control_status_t current;
  if (commissioning_abort_requested || !motor_pwm_port_fault_check() ||
      !motor_pwm_port_output_is_enabled() || !motor_current_control_status_read(&current) ||
      current.state != MOTOR_CURRENT_CONTROL_RUNNING)
  {
    commissioning_inertia_end(commissioning_abort_requested ?
      INERTIA_IDENT_CANCELLED : INERTIA_IDENT_OUTPUT_ERROR);
    return;
  }

  /* During PWM settling the current controller still publishes the previous
     run's dq values. Wait for a new sample before checking current limits. */
  if (current.sample_count == commissioning_inertia_current_count) return;

  inertia_identification_sample_t sample = {0};
  const bool fresh_speed = motor_rotor_feedback_encoder_fast_speed_read(&sample.speed_mrpm);
  sample.id_ma = current.direct_feedback_ma;
  sample.iq_ma = current.quadrature_feedback_ma;
  sample.valid = fresh_speed && !current.voltage_limited;
  commissioning_inertia_current_count = current.sample_count;
  commissioning_inertia_last_tick_cycles = motor_timebase_cycles_get();

  inertia_identification_tick(&commissioning_inertia, &sample);
  if (commissioning_inertia.capture.status != INERTIA_IDENT_RUNNING)
  {
    commissioning_inertia_end(commissioning_inertia.capture.status);
    return;
  }

  const int32_t target_ma = inertia_identification_target(&commissioning_inertia);
  if (target_ma != commissioning_inertia_iq_ma)
  {
    const motor_current_control_command_t command = {0, target_ma};
    if (!motor_current_control_command_set(&command))
    {
      commissioning_inertia_end(INERTIA_IDENT_OUTPUT_ERROR);
      return;
    }
    commissioning_inertia_iq_ma = target_ma;
  }
}

static bool commissioning_inertia_start(void)
{
  motor_parameter_t parameter;
  motor_rotor_feedback_t rotor;
  const motor_current_control_command_t zero_current = {0, 0};
  if (!motor_parameter_active_read(&parameter) ||
      !motor_rotor_feedback_read(&rotor) || !rotor.valid || !rotor.speed_valid ||
      rotor.mechanical_speed_millirpm > COMMISSIONING_INERTIA_STOP_MRPM ||
      rotor.mechanical_speed_millirpm < -COMMISSIONING_INERTIA_STOP_MRPM)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_INERTIA, INERTIA_IDENT_FEEDBACK);
    return false;
  }

  const inertia_identification_config_t capture_config = {
    .confirmed = true,
    .sample_rate_hz = MOTOR_PWM_FREQUENCY_HZ,
    .block_samples = COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .start_samples = 50U * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .coast_settle_samples = 2U * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .stop_hold_samples = 100U * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .timeout_samples = 5000U * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .total_samples = COMMISSIONING_INERTIA_MAX_MS * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .cycles = 10U,
    .warmup_cycles = 2U,
    .iq_step_ma = 10000L,
    .startup_iq_ma = 10000L,
    .startup_assist_delay_samples = 300U * COMMISSIONING_INERTIA_SAMPLES_PER_MS,
    .speed_low_mrpm = 100000L,
    .speed_high_mrpm = 600000L,
    .speed_turn_mrpm = 700000L,
    .maximum_speed_mrpm = 1000000L,
    .stop_speed_mrpm = COMMISSIONING_INERTIA_STOP_MRPM,
    .maximum_current_ma = COMMISSIONING_INERTIA_CURRENT_MAX_MA,
    .pole_pairs = parameter.pole_pairs,
    .maximum_error_percent = 30U,
    .maximum_reject_percent = 20U
  };
  if (!inertia_identification_init(&commissioning_inertia, &capture_config) ||
      !inertia_identification_start(&commissioning_inertia, parameter.flux_linkage_uwb,
        parameter.direct_inductance_uh * 1000U, parameter.quadrature_inductance_uh * 1000U, false) ||
      !motor_control_current_control_start(&zero_current))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_INERTIA, INERTIA_IDENT_OUTPUT_ERROR);
    return false;
  }

  commissioning_inertia_last_tick_cycles = motor_timebase_cycles_get();
  commissioning_inertia_current_count = 0U;
  commissioning_inertia_iq_ma = 0;
  commissioning_inertia_active = true;
  return true;
}

static bool commissioning_inertia_evaluate(void)
{
  motor_control_status_t motor;
  (void)motor_control_status_read(&motor);
  if (motor.state == MOTOR_CONTROL_STATE_FAULT || commissioning_abort_requested)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_INERTIA,
      commissioning_abort_requested ? INERTIA_IDENT_CANCELLED : INERTIA_IDENT_OUTPUT_ERROR);
    return false;
  }

  inertia_identification_result_t result;
  inertia_identification_evaluate(&commissioning_inertia.config,
    &commissioning_inertia.capture, &result);
  if (result.status != INERTIA_IDENT_SUCCESS)
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_INERTIA, (uint32_t)result.status);
    LOGE("Commissioning inertia: cycle=%lu phase=%lu\r\n",
         (unsigned long)result.cycle, (unsigned long)result.phase);
    return false;
  }

  const uint32_t inertia_nkg_m2 = (uint32_t)((double)result.inertia_kg_m2 * 1000000000.0 + 0.5);
  if (!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_INERTIA_NKG_M2,
                                           (int32_t)inertia_nkg_m2))
  {
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 1U);
    return false;
  }
  LOGI("Commissioning inertia: PASS J_nkg_m2=%lu candidate=1\r\n",
       (unsigned long)inertia_nkg_m2);
  return true;
}
#endif

bool motor_commissioning_task_supported(motor_commissioning_task_t task)
{
  switch (task)
  {
    case MOTOR_COMMISSIONING_TASK_HALL:
    case MOTOR_COMMISSIONING_TASK_HALL_OFFSET:
      return MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL;
    case MOTOR_COMMISSIONING_TASK_INERTIA:
      return MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER;
    case MOTOR_COMMISSIONING_TASK_CURRENT_OFFSET:
    case MOTOR_COMMISSIONING_TASK_RESISTANCE:
    case MOTOR_COMMISSIONING_TASK_INDUCTANCE:
    case MOTOR_COMMISSIONING_TASK_CURRENT_PI:
    case MOTOR_COMMISSIONING_TASK_FLUX:
    case MOTOR_COMMISSIONING_TASK_SPEED_PI:
      return true;
    default:
      return false;
  }
}

static bool commissioning_finish(bool ok);

bool motor_commissioning_run(motor_commissioning_task_t task)
{
  bool ok=false;
  commissioning_iq_result_t q_result;
  if (!motor_commissioning_task_supported(task) || !commissioning_ready() ||
      (commissioning_status.state==MOTOR_COMMISSIONING_RUNNING)) return false;
  commissioning_status.state=MOTOR_COMMISSIONING_RUNNING;
  commissioning_status.task=task; commissioning_status.step=0U;
  commissioning_status.error=MOTOR_COMMISSIONING_ERROR_NONE;
  commissioning_status.error_detail=0U; commissioning_abort_requested=false;
  LOGI("Commissioning: started task=%u\r\n",(unsigned int)task);
  commissioning_step_set(1U);
  if (task==MOTOR_COMMISSIONING_TASK_CURRENT_OFFSET) ok=commissioning_offset_run();
  else if(task==MOTOR_COMMISSIONING_TASK_RESISTANCE) ok=commissioning_resistance_run();
  else if(task==MOTOR_COMMISSIONING_TASK_INDUCTANCE) ok=commissioning_inductance_run();
  else if(task==MOTOR_COMMISSIONING_TASK_HALL) ok=commissioning_hall_run();
  else if(task==MOTOR_COMMISSIONING_TASK_HALL_OFFSET)
  {
    ok=commissioning_hall_offset_run(&q_result);
  }
  else if(task==MOTOR_COMMISSIONING_TASK_CURRENT_PI) ok=commissioning_pi_run();
  else if(task==MOTOR_COMMISSIONING_TASK_SPEED_PI) ok=commissioning_speed_pi_run();
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  else if(task==MOTOR_COMMISSIONING_TASK_INERTIA)
  {
    if (commissioning_inertia_start()) return true;
  }
#endif
  else if(task==MOTOR_COMMISSIONING_TASK_FLUX)
  {
    ok=commissioning_offset_measurement_run(&q_result);
    if(ok) ok=commissioning_flux_result_print(&q_result);
    else commissioning_error_set(MOTOR_COMMISSIONING_ERROR_FLUX, 1U);
  }
  return commissioning_finish(ok);
}

static bool commissioning_finish(bool ok)
{
  const motor_commissioning_task_t task = commissioning_status.task;
  motor_control_stop(); commissioning_hall_collecting=false;
  commissioning_status.run_count++;
  if(ok && !commissioning_abort_requested)
  {
    commissioning_status.state=MOTOR_COMMISSIONING_WAIT_ACCEPT;
    LOGI("Commissioning: PASS task=%u run=%lu, review diff then accept/discard\r\n",
      (unsigned int)task,commissioning_status.run_count);
    return true;
  }
  commissioning_status.state=MOTOR_COMMISSIONING_FAULT;
  if (commissioning_abort_requested)
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_ABORTED, 1U);
  else if (commissioning_status.error == MOTOR_COMMISSIONING_ERROR_NONE)
    commissioning_error_set(MOTOR_COMMISSIONING_ERROR_PARAMETER, 2U);
  LOGE("Commissioning: FAIL task=%u step=%lu error=%s(%u) detail=%s(%lu)\r\n",
    (unsigned int)task, (unsigned long)commissioning_status.step,
    motor_commissioning_error_name_get(commissioning_status.error),
    (unsigned int)commissioning_status.error,
    motor_commissioning_error_detail_name_get(commissioning_status.error,
                                               commissioning_status.error_detail),
    (unsigned long)commissioning_status.error_detail);
  return false;
}

void motor_commissioning_poll(void)
{
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  if (commissioning_status.state != MOTOR_COMMISSIONING_RUNNING ||
      commissioning_status.task != MOTOR_COMMISSIONING_TASK_INERTIA)
    return;

  const uint32_t timeout_cycles = system_core_clock / 200U;
  if (commissioning_inertia_active &&
      (commissioning_abort_requested ||
       motor_timebase_cycles_elapsed(commissioning_inertia_last_tick_cycles) >= timeout_cycles))
  {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (commissioning_inertia_active &&
        (commissioning_abort_requested ||
         motor_timebase_cycles_elapsed(commissioning_inertia_last_tick_cycles) >= timeout_cycles))
    {
      commissioning_inertia_end(commissioning_abort_requested ?
        INERTIA_IDENT_CANCELLED : INERTIA_IDENT_TIMEOUT);
    }
    __set_PRIMASK(primask);
  }
  if (!commissioning_inertia_active)
    (void)commissioning_finish(commissioning_inertia_evaluate());
#endif
}

bool motor_commissioning_abort(void)
{
  if(commissioning_status.state!=MOTOR_COMMISSIONING_RUNNING) return false;
  commissioning_abort_requested=true; commissioning_hall_collecting=false;
  motor_pwm_port_emergency_stop(); return true;
}

bool motor_commissioning_status_read(motor_commissioning_status_t *status)
{
  uint32_t primask;
  if(status==NULL) return false;
  primask=__get_PRIMASK();__disable_irq();*status=commissioning_status;__set_PRIMASK(primask);
  return true;
}

bool motor_commissioning_review_complete(bool accepted)
{
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if (commissioning_status.state != MOTOR_COMMISSIONING_WAIT_ACCEPT)
  {
    __set_PRIMASK(primask);
    return false;
  }
  commissioning_status.state = accepted ? MOTOR_COMMISSIONING_COMPLETE :
                                          MOTOR_COMMISSIONING_IDLE;
  commissioning_status.task = accepted ? commissioning_status.task :
                                          MOTOR_COMMISSIONING_TASK_NONE;
  commissioning_status.step = 0U;
  commissioning_status.error = MOTOR_COMMISSIONING_ERROR_NONE;
  commissioning_status.error_detail = 0U;
  __set_PRIMASK(primask);
  return true;
}
