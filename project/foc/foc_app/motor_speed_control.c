/**
 * @file    motor_speed_control.c
 * @brief   电机速度闭环控制器 功能实现
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include <stddef.h>
#include "at32f45x.h"
#include "motor_board_config.h"
#include "motor_control_config.h"
#include "motor_current_control.h"
#include "motor_direction.h"
#include "motor_parameter.h"
#include "motor_ramp.h"
#include "motor_speed_control.h"
#include "motor_speed_feedback.h"
#include "motor_speed_pi.h"

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
#include "motor_speed_dob.h"
#include "motor_timebase.h"
#define MOTOR_SPEED_PROCESS_HZ (MOTOR_PWM_FREQUENCY_HZ / MOTOR_SPEED_ENCODER_DIVIDER)
#if (MOTOR_PWM_FREQUENCY_HZ % MOTOR_SPEED_ENCODER_DIVIDER != 0U) || \
    (MOTOR_SPEED_PROCESS_HZ % MOTOR_SPEED_LOOP_FREQUENCY_HZ != 0U)
#error "Encoder speed-loop frequency must be an integer multiple of the Ki base rate"
#endif
#else
#define MOTOR_SPEED_PROCESS_HZ MOTOR_SPEED_LOOP_FREQUENCY_HZ
#endif
#define MOTOR_SPEED_STABLE_TICKS (MOTOR_SPEED_PROCESS_HZ / 10U)

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
static motor_speed_dob_t motor_speed_dob;
static uint32_t motor_speed_dob_center_cycles, motor_speed_dob_end_cycles;
static int32_t motor_speed_acceleration_coefficient_q20;
static int64_t motor_speed_acceleration_delta_q16;
static uint16_t motor_speed_feedforward_gain_q15;

static void motor_speed_model_prepare(const motor_parameter_t *parameter)
{
  motor_speed_acceleration_coefficient_q20 = 0;
  motor_speed_dob = (motor_speed_dob_t){0};
  if (parameter->speed_inertia_nkg_m2 == 0U ||
      parameter->flux_linkage_uwb == 0U || parameter->pole_pairs == 0U)
    return;

  /* J/Kt times the mechanical acceleration represented by 1 mrpm per tick.
     The mrpm-to-rpm and A-to-mA factors cancel. */
  const double inertia = (double)parameter->speed_inertia_nkg_m2 / 1000000000.0;
  const double flux = (double)parameter->flux_linkage_uwb / 1000000.0;
  const double coefficient = (6.283185307179586 / 60.0) * MOTOR_SPEED_PROCESS_HZ *
    inertia * 1048576.0 / (1.5 * parameter->pole_pairs * flux);
  if (coefficient >= 0.5 && coefficient <= INT32_MAX - 0.5)
    motor_speed_acceleration_coefficient_q20 = (int32_t)(coefficient + 0.5);
  motor_speed_dob_init(&motor_speed_dob, motor_speed_acceleration_coefficient_q20,
    MOTOR_SPEED_PROCESS_HZ, parameter->speed_dob_bandwidth_hz,
    parameter->speed_dob_gain_permille, parameter->speed_dob_limit_ma);
}

static int32_t motor_speed_disturbance_step(const motor_speed_feedback_t *speed,
                                            int32_t total_limit, int32_t sign)
{
  const uint32_t end = speed->timestamp_cycles;
  const uint32_t center = end - speed->window_cycles / 2U;
  const uint32_t age_us = motor_timebase_cycles_to_us(motor_timebase_cycles_elapsed(end));
  if (total_limit == 0 || age_us > 1000U || motor_speed_dob.coefficient_q20 == 0)
  {
    motor_speed_dob_reset(&motor_speed_dob);
    return 0;
  }
  if (motor_speed_dob.primed && end == motor_speed_dob_end_cycles)
    return motor_speed_dob.compensation_ma;

  /* Encoder timestamps mark request time, ahead of the corresponding ADC. */
  const uint32_t lag_us = age_us > MOTOR_ENCODER_SAMPLE_LEAD_US ?
    age_us - MOTOR_ENCODER_SAMPLE_LEAD_US : 0U;
  int32_t mean_ma;
  if (!motor_current_control_iq_mean_read(motor_timebase_cycles_to_us(speed->window_cycles),
                                         lag_us, &mean_ma))
  {
    motor_speed_dob_reset(&motor_speed_dob);
    return 0;
  }
  const uint32_t dt_us = motor_timebase_cycles_to_us(center - motor_speed_dob_center_cycles);
  motor_speed_dob_center_cycles = center;
  motor_speed_dob_end_cycles = end;
  return motor_speed_dob_step(&motor_speed_dob, speed->filtered_speed_millirpm,
                              sign * mean_ma, dt_us);
}

static void motor_speed_feedforward_reset(void)
{
  motor_speed_dob_reset(&motor_speed_dob);
  motor_speed_acceleration_delta_q16 = 0;
  motor_speed_feedforward_gain_q15 = 0U;
}

static int32_t motor_speed_feedforward_step(int32_t reference_delta_mrpm)
{
  if (motor_speed_acceleration_coefficient_q20 == 0) return 0;

  const uint32_t next_gain = motor_speed_feedforward_gain_q15 + MOTOR_SPEED_ACCEL_FF_GAIN_STEP_Q15;
  motor_speed_feedforward_gain_q15 = (uint16_t)(
    next_gain < MOTOR_SPEED_ACCEL_FF_GAIN_Q15 ? next_gain : MOTOR_SPEED_ACCEL_FF_GAIN_Q15);
  const int64_t delta_error = (int64_t)reference_delta_mrpm * 65536 -
                              motor_speed_acceleration_delta_q16;
  motor_speed_acceleration_delta_q16 += delta_error * MOTOR_SPEED_ACCEL_FF_FILTER_Q15 / 32768;

  const int64_t delta = motor_speed_acceleration_delta_q16;
  const int64_t coefficient = motor_speed_acceleration_coefficient_q20;
  const int64_t current_q20 = (delta / 65536) * coefficient +
    (delta % 65536) * coefficient / 65536;
  const int64_t current_ma = (current_q20 / 1048576) * motor_speed_feedforward_gain_q15 / 32768;
  if (current_ma > MOTOR_SPEED_ACCEL_FF_LIMIT_MA) return MOTOR_SPEED_ACCEL_FF_LIMIT_MA;
  if (current_ma < -MOTOR_SPEED_ACCEL_FF_LIMIT_MA) return -MOTOR_SPEED_ACCEL_FF_LIMIT_MA;
  return (int32_t)current_ma;
}
#endif

static motor_speed_control_config_t motor_speed_control_config;
static motor_speed_pi_t motor_speed_controller;
/* Keep a lower (including zero) live CAN request across PI/DOB reloads. */
static int32_t motor_speed_can_limit_ma = MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA;
static motor_ramp_t motor_speed_ramp;
static volatile motor_speed_control_status_t motor_speed_control_status;
static void motor_speed_terms_clear(void)
{
  motor_speed_control_status.acceleration_feedforward_ma = 0;
  motor_speed_control_status.dob_valid = false;
  motor_speed_control_status.dob_estimate_ma = 0;
  motor_speed_control_status.dob_compensation_ma = 0;
  motor_speed_control_status.pi_raw_ma = 0;
}

static int32_t motor_speed_control_pi_target_ma;
static int8_t motor_speed_run_direction;
static uint32_t motor_speed_reverse_zero_ticks;
static bool motor_speed_startup_slew_active;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL)
static bool motor_speed_hall_feedback_established;
#endif
static uint32_t motor_speed_startup_stable_ticks;
static uint32_t motor_speed_slew_remainder;
static bool motor_speed_control_config_set(  const motor_speed_control_config_t *config);

/**
 * @brief 锁存速度控制故障并安全停止底层电流环。
 * @param fault 非NONE的速度控制故障原因。
 * @return 无。
 * @details 先记录故障状态，再调用电流控制停止接口关闭PWM；故障由统一motor_control轮询上报。
 */
static void motor_speed_control_fault_set(
  motor_speed_control_fault_t fault)
{
  motor_speed_control_status.fault = fault;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  motor_speed_feedforward_reset();
#endif
  motor_speed_terms_clear();
  motor_speed_control_status.state = MOTOR_SPEED_CONTROL_FAULT;
  motor_current_control_stop();
}

/**
 * @brief 计算32位有符号数绝对值。
 * @param value 输入值；本模块调用值均受配置限幅，不会传入INT32_MIN。
 * @return 输入值的非负绝对值。
 */
static int32_t motor_speed_control_abs(int32_t value)
{
  return (value < 0) ? -value : value;
}

/**
 * @brief 判断有符号milli-rpm指令是否在配置范围内。
 * @param speed_millirpm 待检查机械转速，单位0.001 rpm。
 * @return 在正负最高转速范围内返回true，否则返回false。
 */
static bool motor_speed_control_command_valid(int32_t speed_millirpm)
{
  int64_t maximum_millirpm =
    (int64_t)motor_speed_control_config.maximum_speed_rpm * 1000L;
  return ((int64_t)speed_millirpm != 0) &&
         ((int64_t)speed_millirpm <= maximum_millirpm) &&
         ((int64_t)speed_millirpm >= -maximum_millirpm);
}

void motor_speed_control_init(void)
{
  motor_parameter_t parameter;

  motor_speed_can_limit_ma = MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA;
  (void)motor_parameter_active_read(&parameter);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  motor_speed_model_prepare(&parameter);
  motor_speed_feedforward_reset();
#endif
  motor_speed_control_config.proportional_gain_q20 = parameter.speed_kp_q20;
  motor_speed_control_config.integral_gain_q20 = parameter.speed_ki_q20;
  motor_speed_control_config.current_limit_ma =
    (int32_t)parameter.speed_current_limit_ma;
  motor_speed_control_config.maximum_speed_rpm =
    (int32_t)parameter.speed_maximum_rpm;
  motor_speed_control_config.acceleration_rpm_per_s =
    parameter.speed_acceleration_rpm_per_s;
  motor_speed_control_config.deceleration_rpm_per_s = parameter.speed_deceleration_rpm_per_s;
  (void)motor_speed_pi_init(
    &motor_speed_controller,
    motor_speed_control_config.proportional_gain_q20,
    motor_speed_control_config.integral_gain_q20,
    motor_speed_control_config.current_limit_ma);
  (void)motor_ramp_init(&motor_speed_ramp, 0, 0,
    motor_speed_control_config.acceleration_rpm_per_s * 1000U);
  motor_speed_control_status.state = MOTOR_SPEED_CONTROL_STOPPED;
  motor_speed_control_status.fault = MOTOR_SPEED_CONTROL_FAULT_NONE;
  motor_speed_control_status.target_speed_millirpm = 0;
  motor_speed_control_status.ramped_speed_millirpm = 0;
  motor_speed_control_status.feedback_speed_millirpm = 0;
  motor_speed_control_status.quadrature_current_command_ma = 0;
  motor_speed_control_status.update_count = 0U;
  motor_speed_terms_clear();
  motor_speed_control_pi_target_ma = 0;
}

bool motor_speed_control_parameter_reload(void)
{
  motor_parameter_t parameter;
  motor_speed_control_config_t config = motor_speed_control_config;

  if (!motor_parameter_active_read(&parameter)) return false;
  config.proportional_gain_q20 = parameter.speed_kp_q20;
  config.integral_gain_q20 = parameter.speed_ki_q20;
  config.maximum_speed_rpm = (int32_t)parameter.speed_maximum_rpm;
  config.acceleration_rpm_per_s = parameter.speed_acceleration_rpm_per_s;
  config.deceleration_rpm_per_s = parameter.speed_deceleration_rpm_per_s;
  config.current_limit_ma = (int32_t)parameter.speed_current_limit_ma;
  if (!motor_speed_control_config_set(&config)) return false;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  motor_speed_model_prepare(&parameter);
  motor_speed_feedforward_reset();
#endif
  return true;
}

static bool motor_speed_control_config_set(
  const motor_speed_control_config_t *config)
{
  if ((config == NULL) ||
      (motor_speed_control_status.state != MOTOR_SPEED_CONTROL_STOPPED) ||
      (config->proportional_gain_q20 < 0) ||
      (config->integral_gain_q20 < 0) ||
      (config->current_limit_ma <= 0) ||
      (config->current_limit_ma > MOTOR_CURRENT_COMMAND_MAX_MA) ||
      (config->maximum_speed_rpm <= 0) ||
      (config->acceleration_rpm_per_s == 0U) ||
      (config->deceleration_rpm_per_s == 0U) ||
      (config->deceleration_rpm_per_s > (UINT32_MAX / 1000U)) ||
      (config->acceleration_rpm_per_s > (UINT32_MAX / 1000U)))
  {
    return false;
  }

  motor_speed_control_config = *config;
  (void)motor_speed_pi_init(
    &motor_speed_controller,
    config->proportional_gain_q20,
    config->integral_gain_q20,
    config->current_limit_ma);
  if (motor_speed_can_limit_ma < config->current_limit_ma)
    motor_speed_controller.output_limit_ma = motor_speed_can_limit_ma;
  (void)motor_ramp_init(&motor_speed_ramp, 0, 0,
                        config->acceleration_rpm_per_s * 1000U);
  return true;
}

static bool motor_speed_control_start_locked(int32_t target_speed_millirpm,
                               int32_t initial_quadrature_current_ma)
{
  motor_current_control_status_t current_control;
  motor_speed_feedback_t speed_feedback;
  int32_t logical_initial_current_ma;

  if ((motor_speed_control_status.state != MOTOR_SPEED_CONTROL_STOPPED) ||
      (!motor_speed_control_command_valid(target_speed_millirpm)) ||
      (!motor_current_control_status_read(&current_control)) ||
      (current_control.state != MOTOR_CURRENT_CONTROL_RUNNING) ||
      (!motor_speed_feedback_read(&speed_feedback)) ||
      (initial_quadrature_current_ma >
       motor_speed_controller.output_limit_ma) ||
      (initial_quadrature_current_ma <
       -motor_speed_controller.output_limit_ma))
  {
    return false;
  }
  /* 静止或反馈尚未建立时按0 rpm启动；只拒绝明确反向旋转。 */
  if (!speed_feedback.valid)
  {
    speed_feedback.filtered_speed_millirpm = 0;
    speed_feedback.raw_speed_millirpm = 0;
  }

  if (!motor_direction_transform_s32(
        initial_quadrature_current_ma,
        motor_parameter_direction_inverted_get(),
        &logical_initial_current_ma))
  {
    return false;
  }
  (void)motor_speed_pi_output_seed(&motor_speed_controller,
                                   logical_initial_current_ma);
  (void)motor_ramp_init(
    &motor_speed_ramp,
    speed_feedback.filtered_speed_millirpm,
    target_speed_millirpm,
    motor_speed_control_config.acceleration_rpm_per_s * 1000U);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  motor_speed_feedforward_reset();
#endif
  motor_speed_terms_clear();
  motor_speed_startup_slew_active = true;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL)
  motor_speed_hall_feedback_established = speed_feedback.valid;
#endif
  motor_speed_startup_stable_ticks = 0U;
  motor_speed_slew_remainder = 0U;
  motor_speed_run_direction = speed_feedback.filtered_speed_millirpm != 0 ?
    (speed_feedback.filtered_speed_millirpm < 0 ? -1 : 1) :
    (target_speed_millirpm < 0 ? -1 : 1);
  motor_speed_reverse_zero_ticks = 0U;
  motor_speed_control_status.fault = MOTOR_SPEED_CONTROL_FAULT_NONE;
  motor_speed_control_status.target_speed_millirpm = target_speed_millirpm;
  motor_speed_control_status.ramped_speed_millirpm =
    speed_feedback.filtered_speed_millirpm;
  motor_speed_control_status.feedback_speed_millirpm =
    speed_feedback.filtered_speed_millirpm;
  motor_speed_control_status.quadrature_current_command_ma =
    logical_initial_current_ma;
  motor_speed_control_status.update_count = 0U;
  motor_speed_control_pi_target_ma = logical_initial_current_ma;
  motor_speed_control_status.state = MOTOR_SPEED_CONTROL_RUNNING;
  return true;
}

bool motor_speed_control_start(int32_t target_speed_millirpm,
                               int32_t initial_quadrature_current_ma)
{
  uint32_t primask = __get_PRIMASK();
  bool ok;
  __disable_irq();
  ok = motor_speed_control_start_locked(target_speed_millirpm, initial_quadrature_current_ma);
  __set_PRIMASK(primask);
  return ok;
}

static bool motor_speed_control_target_set_locked(int32_t target_speed_millirpm)
{
  if ((motor_speed_control_status.state != MOTOR_SPEED_CONTROL_RUNNING) ||
      (!motor_speed_control_command_valid(target_speed_millirpm)))
  {
    return false;
  }

  if (!motor_ramp_target_set(
        &motor_speed_ramp,
        target_speed_millirpm,
        motor_speed_control_config.acceleration_rpm_per_s * 1000U))
  {
    return false;
  }
  if (((int64_t)motor_speed_control_status.target_speed_millirpm *
       target_speed_millirpm) < 0) motor_speed_reverse_zero_ticks = 0U;
  motor_speed_control_status.target_speed_millirpm = target_speed_millirpm;
  return true;
}

bool motor_speed_control_target_set(int32_t target_speed_millirpm)
{
  uint32_t primask = __get_PRIMASK();
  bool ok;
  __disable_irq();
  ok = motor_speed_control_target_set_locked(target_speed_millirpm);
  __set_PRIMASK(primask);
  return ok;
}

void motor_speed_control_stop(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  motor_speed_control_status.state = MOTOR_SPEED_CONTROL_STOPPED;
  motor_speed_pi_reset(&motor_speed_controller);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  motor_speed_feedforward_reset();
#endif
  motor_speed_terms_clear();
  (void)motor_ramp_init(&motor_speed_ramp, 0, 0,
    motor_speed_control_config.acceleration_rpm_per_s * 1000U);
  motor_speed_control_status.state = MOTOR_SPEED_CONTROL_STOPPED;
  motor_speed_startup_slew_active = false;
  motor_speed_startup_stable_ticks = 0U;
  motor_speed_slew_remainder = 0U;
  motor_speed_run_direction = 0;
  motor_speed_reverse_zero_ticks = 0U;
  motor_speed_control_status.fault = MOTOR_SPEED_CONTROL_FAULT_NONE;
  motor_speed_control_status.target_speed_millirpm = 0;
  motor_speed_control_status.ramped_speed_millirpm = 0;
  motor_speed_control_status.feedback_speed_millirpm = 0;
  motor_speed_control_status.quadrature_current_command_ma = 0;
  motor_speed_control_pi_target_ma = 0;
  __set_PRIMASK(primask);
}

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
static int32_t motor_speed_control_iq_limit(int32_t direct_reference_ma, int32_t torque_limit_ma)
{
  const int32_t available_ma = motor_current_control_available_iq(direct_reference_ma);
  return available_ma < torque_limit_ma ? available_ma : torque_limit_ma;
}
#endif

void motor_speed_control_process(void)
{
  motor_speed_feedback_t speed_feedback;
  motor_current_control_command_t current_command;
  int32_t ramped_speed_millirpm;
  int32_t quadrature_current_ma;
  int32_t physical_quadrature_current_ma;
  int32_t ramp_target;
  uint32_t ramp_rate;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  int64_t requested_iq_ma;
  int32_t feedforward_ma;
  bool iq_limited;
#else
  int32_t previous_integral_ma;
  int32_t previous_integral_remainder;
#endif
  int32_t previous_iq;
  int32_t slew_step;
  int32_t speed_tolerance;

  if (motor_speed_control_status.state != MOTOR_SPEED_CONTROL_RUNNING)
  {
    return;
  }

  if (!motor_speed_feedback_read(&speed_feedback)) return;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  if (!motor_current_control_direct_reference_read(&current_command.direct_reference_ma))
#else
  if (!motor_current_control_is_running())
#endif
  {
    motor_speed_control_fault_set(
      MOTOR_SPEED_CONTROL_FAULT_CURRENT_CONTROL);
    return;
  }

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  const uint8_t voltage_block = motor_current_control_voltage_block_take();
#endif
  if (!speed_feedback.valid)
  {
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
    motor_speed_reverse_zero_ticks = 0U;
    motor_speed_startup_stable_ticks = 0U;
    /* The legacy invalid-speed path holds the previous command. Remove
     * any additive DOB torque without increasing or reversing the hold. */
    const int32_t last = motor_speed_control_status.quadrature_current_command_ma;
    const int32_t extra = motor_speed_control_status.dob_compensation_ma;
    if ((int64_t)last * extra > 0)
    {
      const int32_t hold = motor_speed_control_abs(extra) < motor_speed_control_abs(last) ?
        last - extra : 0;
      current_command.quadrature_reference_ma = hold *
        motor_direction_sign_get(motor_parameter_direction_inverted_get());
      if (!motor_current_control_command_set(&current_command))
      {
        motor_speed_control_fault_set(MOTOR_SPEED_CONTROL_FAULT_COMMAND);
        return;
      }
      motor_speed_control_status.quadrature_current_command_ma = hold;
    }
    motor_speed_feedforward_reset();
    motor_speed_terms_clear();
    return;
#else
    if (motor_speed_hall_feedback_established &&
        !motor_speed_feedback_standstill_confirmed())
    {
      /* A missing running sample is not a zero-speed measurement. */
      motor_speed_reverse_zero_ticks = 0U;
      motor_speed_startup_stable_ticks = 0U;
      return;
    }
    speed_feedback.filtered_speed_millirpm = 0;
    speed_feedback.raw_speed_millirpm = 0;
#endif
  }
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL)
  else
  {
    motor_speed_hall_feedback_established = true;
  }
#endif
  if (motor_speed_control_abs(speed_feedback.filtered_speed_millirpm) >
      (int32_t)(MOTOR_SPEED_OVERSPEED_RPM * 1000U))
  {
    motor_speed_control_fault_set(MOTOR_SPEED_CONTROL_FAULT_OVERSPEED);
    return;
  }


#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  const int32_t total_limit = motor_speed_control_iq_limit(
    current_command.direct_reference_ma, motor_speed_controller.output_limit_ma);
#else
  current_command.direct_reference_ma = 0;
  const int32_t total_limit = motor_speed_controller.output_limit_ma;
#endif

  ramp_target = motor_speed_control_status.target_speed_millirpm;
  if (((int64_t)ramp_target * motor_speed_run_direction) < 0)
  {
    /* Decelerate the command to zero, then confirm measured standstill. */
    if ((motor_speed_ramp.current == 0) &&
        ((speed_feedback.valid &&
          motor_speed_control_abs(speed_feedback.filtered_speed_millirpm) <= 30000) ||
         (!speed_feedback.valid && motor_speed_feedback_standstill_confirmed())))
      motor_speed_reverse_zero_ticks++;
    else motor_speed_reverse_zero_ticks = 0U;
    if (motor_speed_reverse_zero_ticks >= MOTOR_SPEED_STABLE_TICKS)
    {
      motor_speed_run_direction = ramp_target < 0 ? -1 : 1;
      motor_speed_reverse_zero_ticks = 0U;
      motor_speed_pi_reset(&motor_speed_controller);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
      motor_speed_feedforward_reset();
#endif
      motor_speed_startup_slew_active = true;
      motor_speed_startup_stable_ticks = 0U;
      motor_speed_slew_remainder = 0U;
    }
    else ramp_target = 0;
  }
  else motor_speed_reverse_zero_ticks = 0U;
  ramp_rate = motor_speed_control_abs(ramp_target) <
              motor_speed_control_abs(motor_speed_ramp.current) ?
    motor_speed_control_config.deceleration_rpm_per_s :
    motor_speed_control_config.acceleration_rpm_per_s;
  /* Do not run the speed reference ahead while torque is constrained.
   * Deceleration/reversal always retains its requested ramp. */
  if ((((int64_t)ramp_target * motor_speed_ramp.current) >= 0) &&
      (motor_speed_control_abs(ramp_target) > motor_speed_control_abs(motor_speed_ramp.current)) &&
      ((total_limit == 0) ||
       (motor_speed_control_abs(motor_speed_control_status.quadrature_current_command_ma) >=
        total_limit) ||
       (motor_speed_startup_slew_active && motor_speed_control_pi_target_ma !=
        motor_speed_control_status.quadrature_current_command_ma)) &&
      ((total_limit == 0) ||
       (motor_speed_control_abs(motor_speed_ramp.current -
         speed_feedback.filtered_speed_millirpm) >= 30000)))
    ramp_target = motor_speed_ramp.current;
  (void)motor_ramp_target_set(&motor_speed_ramp, ramp_target, ramp_rate * 1000U);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  const int32_t previous_reference_mrpm = motor_speed_ramp.current;
#endif
  ramped_speed_millirpm = motor_ramp_process(
    &motor_speed_ramp, MOTOR_SPEED_PROCESS_HZ);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  const int32_t error = ramped_speed_millirpm - speed_feedback.filtered_speed_millirpm;
  const int32_t sign = motor_direction_sign_get(motor_parameter_direction_inverted_get());
  const int64_t physical_error = (int64_t)error * sign;
  const bool inhibit = (physical_error > 0 && (voltage_block & MOTOR_CURRENT_VOLTAGE_BLOCK_POSITIVE)) ||
                       (physical_error < 0 && (voltage_block & MOTOR_CURRENT_VOLTAGE_BLOCK_NEGATIVE));
  const int32_t raw_iq_ma = motor_speed_pi_step_raw(&motor_speed_controller,
    ramped_speed_millirpm, speed_feedback.filtered_speed_millirpm,
    MOTOR_SPEED_PROCESS_HZ / MOTOR_SPEED_LOOP_FREQUENCY_HZ, inhibit);
  /* Share the available Iq between PI and feedforward, including opposing signs. */
  feedforward_ma = motor_speed_feedforward_step(ramped_speed_millirpm - previous_reference_mrpm);
  const int32_t dob_ma = motor_speed_disturbance_step(&speed_feedback, total_limit, sign);
  requested_iq_ma = (int64_t)raw_iq_ma + feedforward_ma + dob_ma;
  if (requested_iq_ma > total_limit)
    motor_speed_control_pi_target_ma = total_limit;
  else if (requested_iq_ma < -total_limit)
    motor_speed_control_pi_target_ma = -total_limit;
  else
    motor_speed_control_pi_target_ma = (int32_t)requested_iq_ma;
  iq_limited = requested_iq_ma != motor_speed_control_pi_target_ma;
#else
  previous_integral_ma = motor_speed_controller.integral_ma;
  previous_integral_remainder = motor_speed_controller.integral_remainder_q20;
  motor_speed_control_pi_target_ma = motor_speed_pi_process(
    &motor_speed_controller, ramped_speed_millirpm,
    speed_feedback.filtered_speed_millirpm);
#endif

  quadrature_current_ma = motor_speed_control_pi_target_ma;
  if (motor_speed_startup_slew_active)
  {
    previous_iq = motor_speed_control_status.quadrature_current_command_ma;
    motor_speed_slew_remainder += motor_parameter_debug_get(
      MOTOR_PARAMETER_FIELD_SPEED_STARTUP_IQ_SLEW_MA_S);
    slew_step = (int32_t)(motor_speed_slew_remainder / MOTOR_SPEED_PROCESS_HZ);
    motor_speed_slew_remainder %= MOTOR_SPEED_PROCESS_HZ;
    /* Torque reduction is immediate. A sign change first unloads to zero. */
    if (((int64_t)previous_iq * quadrature_current_ma) < 0)
      quadrature_current_ma = 0;
    else if (quadrature_current_ma > motor_speed_control_abs(previous_iq) + slew_step)
      quadrature_current_ma = motor_speed_control_abs(previous_iq) + slew_step;
    else if (quadrature_current_ma < -motor_speed_control_abs(previous_iq) - slew_step)
      quadrature_current_ma = -motor_speed_control_abs(previous_iq) - slew_step;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL)
    if (quadrature_current_ma != motor_speed_control_pi_target_ma)
    {
      /* Freeze integration while the requested torque cannot yet be applied. */
      motor_speed_controller.integral_ma = previous_integral_ma;
      motor_speed_controller.integral_remainder_q20 = previous_integral_remainder;
      motor_speed_controller.output_ma = quadrature_current_ma;
    }
#endif
    speed_tolerance = motor_speed_control_abs(
      motor_speed_control_status.target_speed_millirpm) / 10;
    if (speed_tolerance < 30000) speed_tolerance = 30000;
    if (speed_feedback.valid &&
        (((int64_t)speed_feedback.filtered_speed_millirpm *
          motor_speed_control_status.target_speed_millirpm) > 0) &&
        (ramped_speed_millirpm == motor_speed_control_status.target_speed_millirpm) &&
        (motor_speed_control_abs(speed_feedback.filtered_speed_millirpm -
          ramped_speed_millirpm) <= speed_tolerance) &&
        (quadrature_current_ma == motor_speed_control_pi_target_ma))
      motor_speed_startup_stable_ticks++;
    else motor_speed_startup_stable_ticks = 0U;
    if (motor_speed_startup_stable_ticks >= MOTOR_SPEED_STABLE_TICKS)
      motor_speed_startup_slew_active = false;
  }
  /* Zero speed under load is allowed: keep producing the limited Iq command. */
  if (!motor_direction_transform_s32(
        quadrature_current_ma,
        motor_parameter_direction_inverted_get(),
        &physical_quadrature_current_ma))
  {
    motor_speed_control_fault_set(MOTOR_SPEED_CONTROL_FAULT_COMMAND);
    return;
  }
  current_command.quadrature_reference_ma = physical_quadrature_current_ma;
  if (!motor_current_control_command_set(&current_command))
  {
    motor_speed_control_fault_set(
      MOTOR_SPEED_CONTROL_FAULT_CURRENT_CONTROL);
    return;
  }

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  /* Track the final command after current and slew limits. */
  motor_speed_pi_back_calculate(&motor_speed_controller, requested_iq_ma, quadrature_current_ma,
    MOTOR_SPEED_PI_TRACKING_GAIN_Q15, MOTOR_SPEED_PI_TRACKING_DEADBAND_MA);
#endif
  {
    uint32_t snapshot_primask = __get_PRIMASK();
    __disable_irq();
    motor_speed_control_status.ramped_speed_millirpm =
      ramped_speed_millirpm;
    motor_speed_control_status.feedback_speed_millirpm =
      speed_feedback.filtered_speed_millirpm;
    motor_speed_control_status.quadrature_current_command_ma =
      quadrature_current_ma;
    motor_speed_control_status.proportional_ma = (int32_t)((((int64_t)ramped_speed_millirpm - speed_feedback.filtered_speed_millirpm) * motor_speed_controller.proportional_gain_q20) >> 20);
    motor_speed_control_status.integral_ma = motor_speed_controller.integral_ma;
    motor_speed_control_status.pi_output_ma = motor_speed_controller.output_ma;
    motor_speed_control_status.current_limit_ma = total_limit;
    motor_speed_control_status.current_limited =
      motor_speed_control_abs(motor_speed_control_pi_target_ma) >= total_limit;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
    motor_speed_control_status.pi_raw_ma = raw_iq_ma;
    motor_speed_control_status.dob_valid = motor_speed_dob.valid;
    motor_speed_control_status.dob_estimate_ma = motor_speed_dob.estimate_ma;
    motor_speed_control_status.dob_compensation_ma = dob_ma;
    motor_speed_control_status.acceleration_feedforward_ma = feedforward_ma;
    motor_speed_control_status.current_limited |= iq_limited ||
      quadrature_current_ma != motor_speed_control_pi_target_ma;
#endif
    motor_speed_control_status.update_count++;
    __set_PRIMASK(snapshot_primask);
  }
}

bool motor_speed_control_status_read(motor_speed_control_status_t *status)
{
  uint32_t primask;

  if (status == NULL)
  {
    return false;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *status = motor_speed_control_status;
  if (primask == 0U)
  {
    __enable_irq();
  }
  return true;
}

int32_t motor_speed_control_maximum_rpm_get(void)
{
  return motor_speed_control_config.maximum_speed_rpm;
}

bool motor_speed_control_current_limit_set(int32_t limit_ma)
{
  uint32_t primask;
  motor_current_control_status_t current;

  if (limit_ma < 0) return false;
  if (limit_ma > MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA)
    limit_ma = MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA;
  /* The speed ISR and foreground share the current limit and state. */
  primask = __get_PRIMASK();
  __disable_irq();
  motor_speed_can_limit_ma = limit_ma;
  /* A CAN request may reduce the active ceiling, never replace it. */
  if (limit_ma > motor_speed_control_config.current_limit_ma)
    limit_ma = motor_speed_control_config.current_limit_ma;
  if ((motor_speed_control_status.state == MOTOR_SPEED_CONTROL_RUNNING) &&
      (limit_ma > motor_speed_controller.output_limit_ma))
  {
    motor_speed_startup_slew_active = true;
    motor_speed_startup_stable_ticks = 0U;
    motor_speed_slew_remainder = 0U;
  }
  motor_speed_controller.output_limit_ma = limit_ma;
  motor_speed_control_status.current_limit_ma = limit_ma;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_HALL)
  if (motor_speed_controller.integral_ma > limit_ma)
    motor_speed_controller.integral_ma = limit_ma;
  else if (motor_speed_controller.integral_ma < -limit_ma)
    motor_speed_controller.integral_ma = -limit_ma;
#else
  if (limit_ma == 0)
  {
    motor_speed_pi_reset(&motor_speed_controller);
    motor_speed_feedforward_reset();
    motor_speed_terms_clear();
  }
#endif
  if (motor_speed_controller.output_ma > limit_ma)
    motor_speed_controller.output_ma = limit_ma;
  else if (motor_speed_controller.output_ma < -limit_ma)
    motor_speed_controller.output_ma = -limit_ma;
  if (limit_ma == 0) motor_speed_controller.integral_remainder_q20 = 0;
  if (motor_speed_control_status.state == MOTOR_SPEED_CONTROL_RUNNING)
  {
    const bool current_running = motor_current_control_status_read(&current) &&
      current.state == MOTOR_CURRENT_CONTROL_RUNNING;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
    if (current_running)
      limit_ma = motor_speed_control_iq_limit(current.command.direct_reference_ma, limit_ma);
#endif
    if (motor_speed_control_status.quadrature_current_command_ma > limit_ma)
      motor_speed_control_status.quadrature_current_command_ma = limit_ma;
    else if (motor_speed_control_status.quadrature_current_command_ma < -limit_ma)
      motor_speed_control_status.quadrature_current_command_ma = -limit_ma;
    motor_speed_control_pi_target_ma =
      motor_speed_control_status.quadrature_current_command_ma;
    if (current_running)
    {
      if (current.command.quadrature_reference_ma > limit_ma)
        current.command.quadrature_reference_ma = limit_ma;
      else if (current.command.quadrature_reference_ma < -limit_ma)
        current.command.quadrature_reference_ma = -limit_ma;
      (void)motor_current_control_command_set(&current.command);
    }
  }
  __set_PRIMASK(primask);
  return true;
}
