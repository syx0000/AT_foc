/**
 * @file    motor_parameter.c
 * @brief   运行时电机参数管理 功能实现
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include <stddef.h>
#include <string.h>
#include "at32f45x.h"
#include "motor_control.h"
#include "motor_control_config.h"
#include "motor_parameter.h"
#include "motor_pwm_port.h"
#include "motor_can.h"
#include "motor_profile_60bldc140_24v.h"
#include "motor_current_pi_design.h"
#include "motor_board_config.h"

#define MOTOR_PARAMETER_POLE_PAIRS_MAX             64U
#define MOTOR_PARAMETER_RESISTANCE_MOHM_MAX     100000U
#define MOTOR_PARAMETER_INDUCTANCE_UH_MAX      1000000U
#define MOTOR_PARAMETER_FLUX_LINKAGE_UWB_MAX    1000000U
#define MOTOR_PARAMETER_CURRENT_BANDWIDTH_HZ_MAX   2000U
#define MOTOR_PARAMETER_HALL_DELAY_US_MAX           1000U
#define MOTOR_PARAMETER_SPEED_ACCELERATION_MAX   100000U

static volatile motor_parameter_t motor_parameter_active;
static motor_parameter_t motor_parameter_candidate;
static bool motor_parameter_trial_active;

bool motor_parameter_candidate_24v_profile(void)
{
  motor_parameter_t p;
  motor_control_status_t control;
  motor_current_pi_design_result_t pi;
  if (motor_parameter_trial_active || !motor_control_status_read(&control) ||
      control.state != MOTOR_CONTROL_STATE_READY || motor_pwm_port_output_is_enabled())
    return false;
  if (!motor_parameter_active_read(&p) ||
      !motor_current_pi_design(MOTOR_24V_PROFILE_RS_MOHM,
        MOTOR_24V_PROFILE_LD_UH, MOTOR_24V_PROFILE_LQ_UH,
        MOTOR_24V_PROFILE_BANDWIDTH_HZ, MOTOR_PWM_FREQUENCY_HZ, &pi)) return false;
  p.pole_pairs = MOTOR_24V_PROFILE_POLE_PAIRS;
  p.phase_resistance_mohm = MOTOR_24V_PROFILE_RS_MOHM;
  p.direct_inductance_uh = MOTOR_24V_PROFILE_LD_UH;
  p.quadrature_inductance_uh = MOTOR_24V_PROFILE_LQ_UH;
  p.current_loop_bandwidth_hz = MOTOR_24V_PROFILE_BANDWIDTH_HZ;
  p.current_d_kp_q15 = pi.direct_kp_q15;
  p.current_q_kp_q15 = pi.quadrature_kp_q15;
  p.current_ki_q15 = pi.integral_gain_q15;
  p.speed_maximum_rpm = MOTOR_24V_PROFILE_MAXIMUM_RPM;
  p.speed_current_limit_ma = MOTOR_24V_PROFILE_CURRENT_MA;
  p.speed_acceleration_rpm_per_s = MOTOR_24V_PROFILE_ACCEL_RPM_S;
  p.speed_deceleration_rpm_per_s = MOTOR_24V_PROFILE_DECEL_RPM_S;
  p.speed_startup_iq_slew_ma_s = MOTOR_24V_PROFILE_IQ_SLEW_MA_S;
  return motor_parameter_candidate_set(&p);
}

/**
 * @brief 生成与当前编译配置完全一致的默认电机参数。
 * @param parameter 输出默认参数，不允许为空。
 * @return 无。
 */
void motor_parameter_defaults_build(motor_parameter_t *parameter)
{
  static const uint8_t hall_positive_next[8] =
  {
    0U,
    MOTOR_HALL_POSITIVE_NEXT_STATE_1,
    MOTOR_HALL_POSITIVE_NEXT_STATE_2,
    MOTOR_HALL_POSITIVE_NEXT_STATE_3,
    MOTOR_HALL_POSITIVE_NEXT_STATE_4,
    MOTOR_HALL_POSITIVE_NEXT_STATE_5,
    MOTOR_HALL_POSITIVE_NEXT_STATE_6,
    0U
  };
  static const uint16_t hall_entry_angle_u16[8] =
  {
    0U,
    MOTOR_HALL_EDGE_ANGLE_STATE_1_U16,
    MOTOR_HALL_EDGE_ANGLE_STATE_2_U16,
    MOTOR_HALL_EDGE_ANGLE_STATE_3_U16,
    MOTOR_HALL_EDGE_ANGLE_STATE_4_U16,
    MOTOR_HALL_EDGE_ANGLE_STATE_5_U16,
    MOTOR_HALL_EDGE_ANGLE_STATE_6_U16,
    0U
  };

  memset(parameter, 0, sizeof(*parameter));
#define DEBUG_DEFAULT(id, name, def, low, high) parameter->name = def;
  MOTOR_PARAMETER_DEBUG_FIELDS(DEBUG_DEFAULT)
#undef DEBUG_DEFAULT
  parameter->pole_pairs = MOTOR_POLE_PAIRS;
  parameter->direction_inverted = MOTOR_DIRECTION_INVERTED;
  parameter->hall_delay_compensation_us =
    MOTOR_HALL_DYNAMIC_COMPENSATION_DELAY_US;
  parameter->phase_resistance_mohm = MOTOR_PHASE_RESISTANCE_MOHM;
  parameter->direct_inductance_uh = MOTOR_DIRECT_INDUCTANCE_UH;
  parameter->quadrature_inductance_uh = MOTOR_QUADRATURE_INDUCTANCE_UH;
  parameter->flux_linkage_uwb = MOTOR_FLUX_LINKAGE_UWB;
  parameter->current_loop_bandwidth_hz = MOTOR_CURRENT_LOOP_BANDWIDTH_HZ;
  parameter->current_d_kp_q15 = MOTOR_CURRENT_PI_D_KP_Q15;
  parameter->current_q_kp_q15 = MOTOR_CURRENT_PI_Q_KP_Q15;
  parameter->current_ki_q15 = MOTOR_CURRENT_PI_KI_Q15;
  parameter->speed_kp_q20 = MOTOR_SPEED_PI_KP_Q20;
  parameter->speed_ki_q20 = MOTOR_SPEED_PI_KI_Q20;
  parameter->speed_maximum_rpm = (uint32_t)MOTOR_SPEED_CONTROL_MAXIMUM_SPEED_RPM;
  parameter->speed_acceleration_rpm_per_s =
    MOTOR_SPEED_CONTROL_ACCELERATION_RPM_PER_S;
  parameter->speed_current_limit_ma =
    (uint32_t)MOTOR_SPEED_CONTROL_DEFAULT_CURRENT_MA;
  parameter->hall_rotor_offset_u16 = MOTOR_HALL_ROTOR_ANGLE_OFFSET_U16;
  parameter->encoder_electrical_zero_u16 = 0U;  /* 对齐标定后通过 CLI 写入 */
  (void)memcpy(parameter->hall_positive_next, hall_positive_next,
               sizeof(hall_positive_next));
  (void)memcpy(parameter->hall_entry_angle_u16, hall_entry_angle_u16,
               sizeof(hall_entry_angle_u16));
}

/**
 * @brief 校验Hall正向跳转表是否由状态1..6构成唯一闭环。
 * @param positive_next 待校验的8元素正向后继表，不允许为空。
 * @return 六个状态各有唯一前驱且从状态1经过6步回到状态1时返回true。
 */
static bool motor_parameter_hall_sequence_validate(
  const uint8_t positive_next[MOTOR_PARAMETER_HALL_STATE_COUNT])
{
  bool visited[8] = {false, false, false, false,
                     false, false, false, false};
  uint8_t predecessor_count[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
  uint8_t state;
  uint8_t index;
  uint8_t changed_bits;

  if ((positive_next[0] != 0U) || (positive_next[7] != 0U))
  {
    return false;
  }
  for (state = 1U; state <= 6U; state++)
  {
    if ((positive_next[state] < 1U) || (positive_next[state] > 6U) ||
        (positive_next[state] == state))
    {
      return false;
    }
    changed_bits = (uint8_t)(state ^ positive_next[state]);
    if ((changed_bits != 1U) && (changed_bits != 2U) &&
        (changed_bits != 4U))
    {
      return false;
    }
    predecessor_count[positive_next[state]]++;
  }
  for (state = 1U; state <= 6U; state++)
  {
    if (predecessor_count[state] != 1U)
    {
      return false;
    }
  }

  state = 1U;
  for (index = 0U; index < 6U; index++)
  {
    if (visited[state])
    {
      return false;
    }
    visited[state] = true;
    state = positive_next[state];
  }
  return (state == 1U);
}

void motor_parameter_init(void)
{
  motor_parameter_t defaults;

  motor_parameter_defaults_build(&defaults);
  motor_parameter_active = defaults;
  motor_parameter_candidate = defaults;
  motor_parameter_trial_active = false;
}

bool motor_parameter_boot_load(const motor_parameter_t *parameter)
{
  uint32_t primask;

  if (motor_parameter_trial_active || !motor_parameter_validate(parameter))
    return false;
  primask = __get_PRIMASK();
  __disable_irq();
  motor_parameter_active = *parameter;
  motor_parameter_candidate = *parameter;
  __set_PRIMASK(primask);
  return true;
}

bool motor_parameter_defaults_restore(void)
{
  motor_parameter_t defaults;

  if (motor_parameter_trial_active) return false;
  motor_parameter_defaults_build(&defaults);
  return motor_parameter_boot_load(&defaults);
}

bool motor_parameter_active_read(motor_parameter_t *parameter)
{
  uint32_t primask;

  if (parameter == NULL)
  {
    return false;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *parameter = motor_parameter_active;
  if (primask == 0U)
  {
    __enable_irq();
  }
  return true;
}

bool motor_parameter_direction_inverted_get(void)
{
  return (motor_parameter_active.direction_inverted != 0U);
}

uint8_t motor_parameter_pole_pairs_get(void)
{
  return motor_parameter_active.pole_pairs;
}

uint8_t motor_parameter_encoder_geometry_read(uint16_t *electrical_zero_u16)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint8_t pole_pairs = motor_parameter_active.pole_pairs;
  *electrical_zero_u16 = motor_parameter_active.encoder_electrical_zero_u16;
  __set_PRIMASK(primask);
  return pole_pairs;
}

bool motor_parameter_candidate_read(motor_parameter_t *parameter)
{
  if (parameter == NULL)
  {
    return false;
  }
  *parameter = motor_parameter_candidate;
  return true;
}

bool motor_parameter_validate(const motor_parameter_t *parameter)
{
  return (parameter != NULL) &&
    (parameter->pole_pairs > 0U) &&
    (parameter->pole_pairs <= MOTOR_PARAMETER_POLE_PAIRS_MAX) &&
    (parameter->direction_inverted <= 1U) &&
    (parameter->hall_delay_compensation_us <=
     MOTOR_PARAMETER_HALL_DELAY_US_MAX) &&
    (parameter->phase_resistance_mohm > 0U) &&
    (parameter->phase_resistance_mohm <=
     MOTOR_PARAMETER_RESISTANCE_MOHM_MAX) &&
    (parameter->direct_inductance_uh > 0U) &&
    (parameter->direct_inductance_uh <=
     MOTOR_PARAMETER_INDUCTANCE_UH_MAX) &&
    (parameter->quadrature_inductance_uh > 0U) &&
    (parameter->quadrature_inductance_uh <=
     MOTOR_PARAMETER_INDUCTANCE_UH_MAX) &&
    (parameter->flux_linkage_uwb > 0U) &&
    (parameter->flux_linkage_uwb <= MOTOR_PARAMETER_FLUX_LINKAGE_UWB_MAX) &&
    (parameter->current_loop_bandwidth_hz > 0U) &&
    (parameter->current_loop_bandwidth_hz <=
     MOTOR_PARAMETER_CURRENT_BANDWIDTH_HZ_MAX) &&
    (parameter->current_d_kp_q15 >= 0) &&
    (parameter->current_q_kp_q15 >= 0) &&
    (parameter->current_ki_q15 >= 0) &&
    (parameter->speed_kp_q20 >= 0) &&
    (parameter->speed_ki_q20 >= 0) &&
    (parameter->speed_maximum_rpm > 0U) &&
    (parameter->speed_maximum_rpm < (uint32_t)MOTOR_SPEED_OVERSPEED_RPM) &&
    (parameter->speed_acceleration_rpm_per_s > 0U) &&
    (parameter->speed_acceleration_rpm_per_s <=
     MOTOR_PARAMETER_SPEED_ACCELERATION_MAX) &&
    (parameter->speed_current_limit_ma > 0U) &&
    (parameter->speed_current_limit_ma <=
     (uint32_t)MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA) &&
#define DEBUG_VALID(id, name, def, low, high) \
    ((parameter->name - (uint32_t)(low)) <= (uint32_t)((high) - (low))) &&
    MOTOR_PARAMETER_DEBUG_FIELDS(DEBUG_VALID)
#undef DEBUG_VALID
    (parameter->startup_timeout_ms > parameter->startup_align_ms) &&
    ((parameter->startup_ramp_mhz_s % 1000U) == 0U) &&
    (parameter->startup_align_ma < MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA) &&
    (parameter->offset_iq_ma < MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA) &&
    (parameter->flux_iq_ma < MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA) &&
    (parameter->startup_if_max_ma < MOTOR_COMMISSIONING_IQ_ABORT_CURRENT_MA) &&
    (parameter->hall_positive_next[0] == 0U) &&
    (parameter->hall_positive_next[7] == 0U) &&
    (parameter->hall_entry_angle_u16[0] == 0U) &&
    (parameter->hall_entry_angle_u16[7] == 0U) &&
    motor_parameter_hall_sequence_validate(
      parameter->hall_positive_next);
}

bool motor_parameter_candidate_set(const motor_parameter_t *parameter)
{
  if (!motor_parameter_validate(parameter))
  {
    return false;
  }
  motor_parameter_candidate = *parameter;
  return true;
}

bool motor_parameter_candidate_field_set(motor_parameter_field_t field,
                                         int32_t value)
{
  motor_parameter_t updated = motor_parameter_candidate;

  switch (field)
  {
    case MOTOR_PARAMETER_FIELD_POLE_PAIRS:
      if ((value < 0) || (value > 255)) return false;
      updated.pole_pairs = (uint8_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_DIRECTION_INVERTED:
      if ((value != 0) && (value != 1)) return false;
      updated.direction_inverted = (uint8_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_PHASE_RESISTANCE_MOHM:
      if (value < 0) return false;
      updated.phase_resistance_mohm = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_DIRECT_INDUCTANCE_UH:
      if (value < 0) return false;
      updated.direct_inductance_uh = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_QUADRATURE_INDUCTANCE_UH:
      if (value < 0) return false;
      updated.quadrature_inductance_uh = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_LOOP_BANDWIDTH_HZ:
      if (value < 0) return false;
      updated.current_loop_bandwidth_hz = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_D_KP_Q15:
      updated.current_d_kp_q15 = value;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_Q_KP_Q15:
      updated.current_q_kp_q15 = value;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_KI_Q15:
      updated.current_ki_q15 = value;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_KP_Q20:
      updated.speed_kp_q20 = value;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_KI_Q20:
      updated.speed_ki_q20 = value;
      break;
    case MOTOR_PARAMETER_FIELD_HALL_ROTOR_OFFSET_U16:
      if ((value < 0) || (value > 65535)) return false;
      updated.hall_rotor_offset_u16 = (uint16_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_ENCODER_ELECTRICAL_ZERO_U16:
      if ((value < 0) || (value > 65535)) return false;
      updated.encoder_electrical_zero_u16 = (uint16_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_HALL_DELAY_COMPENSATION_US:
      if ((value < 0) || (value > MOTOR_PARAMETER_HALL_DELAY_US_MAX))
        return false;
      updated.hall_delay_compensation_us = (uint16_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_FLUX_LINKAGE_UWB:
      if ((value <= 0) || ((uint32_t)value > MOTOR_PARAMETER_FLUX_LINKAGE_UWB_MAX))
        return false;
      updated.flux_linkage_uwb = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_MAXIMUM_RPM:
      if (value <= 0) return false;
      updated.speed_maximum_rpm = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S:
      if (value <= 0) return false;
      updated.speed_acceleration_rpm_per_s = (uint32_t)value;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_CURRENT_LIMIT_MA:
      if (value <= 0) return false;
      updated.speed_current_limit_ma = (uint32_t)value;
      break;
#define DEBUG_SET(id, name, def, low, high) \
    case MOTOR_PARAMETER_FIELD_##id: \
      if (value < 0) return false; \
      updated.name = (uint32_t)value; break;
    MOTOR_PARAMETER_DEBUG_FIELDS(DEBUG_SET)
#undef DEBUG_SET
    default:
      return false;
  }

  return motor_parameter_candidate_set(&updated);
}

bool motor_parameter_field_value_read(const motor_parameter_t *parameter,
                                      motor_parameter_field_t field,
                                      int32_t *value)
{
  if ((parameter == NULL) || (value == NULL))
  {
    return false;
  }

  switch (field)
  {
    case MOTOR_PARAMETER_FIELD_POLE_PAIRS:
      *value = parameter->pole_pairs;
      break;
    case MOTOR_PARAMETER_FIELD_DIRECTION_INVERTED:
      *value = parameter->direction_inverted;
      break;
    case MOTOR_PARAMETER_FIELD_PHASE_RESISTANCE_MOHM:
      *value = (int32_t)parameter->phase_resistance_mohm;
      break;
    case MOTOR_PARAMETER_FIELD_DIRECT_INDUCTANCE_UH:
      *value = (int32_t)parameter->direct_inductance_uh;
      break;
    case MOTOR_PARAMETER_FIELD_QUADRATURE_INDUCTANCE_UH:
      *value = (int32_t)parameter->quadrature_inductance_uh;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_LOOP_BANDWIDTH_HZ:
      *value = (int32_t)parameter->current_loop_bandwidth_hz;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_D_KP_Q15:
      *value = parameter->current_d_kp_q15;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_Q_KP_Q15:
      *value = parameter->current_q_kp_q15;
      break;
    case MOTOR_PARAMETER_FIELD_CURRENT_KI_Q15:
      *value = parameter->current_ki_q15;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_KP_Q20:
      *value = parameter->speed_kp_q20;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_KI_Q20:
      *value = parameter->speed_ki_q20;
      break;
    case MOTOR_PARAMETER_FIELD_HALL_ROTOR_OFFSET_U16:
      *value = parameter->hall_rotor_offset_u16;
      break;
    case MOTOR_PARAMETER_FIELD_ENCODER_ELECTRICAL_ZERO_U16:
      *value = parameter->encoder_electrical_zero_u16;
      break;
    case MOTOR_PARAMETER_FIELD_HALL_DELAY_COMPENSATION_US:
      *value = parameter->hall_delay_compensation_us;
      break;
    case MOTOR_PARAMETER_FIELD_FLUX_LINKAGE_UWB:
      *value = (int32_t)parameter->flux_linkage_uwb;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_MAXIMUM_RPM:
      *value = (int32_t)parameter->speed_maximum_rpm;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S:
      *value = (int32_t)parameter->speed_acceleration_rpm_per_s;
      break;
    case MOTOR_PARAMETER_FIELD_SPEED_CURRENT_LIMIT_MA:
      *value = (int32_t)parameter->speed_current_limit_ma;
      break;
#define DEBUG_READ(id, name, def, low, high) \
    case MOTOR_PARAMETER_FIELD_##id: *value = (int32_t)parameter->name; break;
    MOTOR_PARAMETER_DEBUG_FIELDS(DEBUG_READ)
#undef DEBUG_READ
    default:
      return false;
  }
  return true;
}

uint32_t motor_parameter_debug_get(motor_parameter_field_t field)
{
  switch (field)
  {
#define DEBUG_GET(id, name, def, low, high) \
    case MOTOR_PARAMETER_FIELD_##id: return motor_parameter_active.name;
    MOTOR_PARAMETER_DEBUG_FIELDS(DEBUG_GET)
#undef DEBUG_GET
    default: return 0U;
  }
}

bool motor_parameter_encoder_zero_apply(uint16_t zero, uint8_t pole_pairs)
{
  motor_control_status_t control;
  const uint32_t primask = __get_PRIMASK();
  bool accepted;

  __disable_irq();
  accepted = !motor_parameter_trial_active &&
    motor_parameter_active.pole_pairs == pole_pairs &&
    motor_parameter_candidate.pole_pairs == pole_pairs &&
    motor_control_status_read(&control) && control.state == MOTOR_CONTROL_STATE_READY &&
    !motor_pwm_port_output_is_enabled() &&
    tmr_flag_get(MOTOR_PWM_TIMER, TMR_BRK_FLAG) == RESET;
  if (accepted)
  {
    const uint16_t active_zero = motor_parameter_active.encoder_electrical_zero_u16;
    const uint16_t candidate_zero = motor_parameter_candidate.encoder_electrical_zero_u16;
    motor_parameter_active.encoder_electrical_zero_u16 = zero;
    motor_parameter_candidate.encoder_electrical_zero_u16 = zero;
    if (tmr_flag_get(MOTOR_PWM_TIMER, TMR_BRK_FLAG) != RESET)
    {
      motor_parameter_active.encoder_electrical_zero_u16 = active_zero;
      motor_parameter_candidate.encoder_electrical_zero_u16 = candidate_zero;
      accepted = false;
    }
  }
  __set_PRIMASK(primask);
  return accepted;
}

bool motor_parameter_candidate_accept(void)
{
  motor_control_status_t control;
  uint32_t primask;

  if (motor_parameter_trial_active ||
      (!motor_parameter_validate(&motor_parameter_candidate)) ||
      (!motor_control_status_read(&control)) ||
      (control.state != MOTOR_CONTROL_STATE_READY) ||
      motor_pwm_port_output_is_enabled())
  {
    return false;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  motor_parameter_active = motor_parameter_candidate;
  if (primask == 0U)
  {
    __enable_irq();
  }
  return true;
}

bool motor_parameter_trial_begin(motor_parameter_t *active_backup)
{
  motor_control_status_t control;
  uint32_t primask;
  if ((active_backup == NULL) || motor_parameter_trial_active ||
      (!motor_parameter_validate(&motor_parameter_candidate)) ||
      (!motor_control_status_read(&control)) ||
      (control.state != MOTOR_CONTROL_STATE_READY) ||
      motor_pwm_port_output_is_enabled()) return false;
  (void)motor_parameter_active_read(active_backup);
  primask=__get_PRIMASK(); __disable_irq();
  motor_parameter_active=motor_parameter_candidate;
  motor_parameter_trial_active=true;
  __set_PRIMASK(primask);
  return true;
}

bool motor_parameter_trial_end(const motor_parameter_t *active_backup)
{
  uint32_t primask;
  if ((!motor_parameter_trial_active) ||
      (!motor_parameter_validate(active_backup)) ||
      motor_pwm_port_output_is_enabled()) return false;
  primask=__get_PRIMASK(); __disable_irq();
  motor_parameter_active=*active_backup;
  motor_parameter_trial_active=false;
  __set_PRIMASK(primask);
  return true;
}

void motor_parameter_candidate_discard(void)
{
  motor_parameter_t active;

  (void)motor_parameter_active_read(&active);
  motor_parameter_candidate = active;
}

bool motor_parameter_diff_read(motor_parameter_diff_t *diff)
{
  motor_parameter_t active;
  int32_t active_value;
  int32_t candidate_value;
  uint32_t field;

  if (diff == NULL)
  {
    return false;
  }
  (void)motor_parameter_active_read(&active);
  diff->scalar_fields = 0U;
  for (field = 0U; field < (uint32_t)MOTOR_PARAMETER_FIELD_COUNT; field++)
  {
    (void)motor_parameter_field_value_read(
      &active, (motor_parameter_field_t)field, &active_value);
    (void)motor_parameter_field_value_read(
      &motor_parameter_candidate, (motor_parameter_field_t)field,
      &candidate_value);
    if (active_value != candidate_value)
    {
      diff->scalar_fields |= (1ULL << field);
    }
  }
  diff->hall_sequence_changed =
    (memcmp(active.hall_positive_next,
            motor_parameter_candidate.hall_positive_next,
            sizeof(active.hall_positive_next)) != 0);
  diff->hall_angle_changed =
    (memcmp(active.hall_entry_angle_u16,
            motor_parameter_candidate.hall_entry_angle_u16,
            sizeof(active.hall_entry_angle_u16)) != 0);
  diff->any_changed = (diff->scalar_fields != 0U) ||
    diff->hall_sequence_changed || diff->hall_angle_changed;
  return true;
}
