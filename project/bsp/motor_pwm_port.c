/**
 * @file    motor_pwm_port.c
 * @brief   电机PWM硬件端口 功能实现
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include <stddef.h>
#include "at32f45x_conf.h"
#include "motor_pwm_port.h"
#include "motor_board_config.h"

static bool motor_pwm_gate_driver_enabled;
static bool motor_pwm_command_valid;
static bool motor_pwm_output_enabled;

/**
 * @brief 将单相PWM原始比较值限制在定时器有效范围内。
 * @param compare 请求的比较值，单位为定时器计数。
 * @return 输入未越界时返回原值；超过上限时返回MOTOR_PWM_COMPARE_MAX。
 */
static uint16_t motor_pwm_compare_clamp(uint16_t compare)
{
  if (compare > MOTOR_PWM_COMPARE_MAX)
  {
    return (uint16_t)MOTOR_PWM_COMPARE_MAX;
  }
  return compare;
}

void motor_pwm_port_init(void)
{
  gpio_bits_reset(MOTOR_GATE_ENABLE_PORT, MOTOR_GATE_ENABLE_PIN);
  tmr_output_enable(MOTOR_PWM_TIMER, FALSE);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_1, 0U);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_2, 0U);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_3, 0U);
  motor_pwm_gate_driver_enabled = false;
  motor_pwm_command_valid = false;
  motor_pwm_output_enabled = false;
  tmr_interrupt_enable(MOTOR_PWM_TIMER, TMR_BRK_INT, TRUE);
  nvic_irq_enable(TMR1_BRK_TMR9_IRQn, 0, 0);
}

void motor_pwm_port_gate_driver_set(bool enable)
{
  if (enable)
  {
    gpio_bits_set(MOTOR_GATE_ENABLE_PORT, MOTOR_GATE_ENABLE_PIN);
    motor_pwm_gate_driver_enabled = true;
  }
  else
  {
    gpio_bits_reset(MOTOR_GATE_ENABLE_PORT, MOTOR_GATE_ENABLE_PIN);
    tmr_output_enable(MOTOR_PWM_TIMER, FALSE);
    motor_pwm_gate_driver_enabled = false;
    motor_pwm_output_enabled = false;
  }
}

bool motor_pwm_port_fault_clear(void)
{
  if (gpio_input_data_bit_read(MOTOR_PWM_BREAK_PORT,
                               MOTOR_PWM_BREAK_PIN) == RESET)
  {
    return false;
  }

  tmr_flag_clear(MOTOR_PWM_TIMER, TMR_BRK_FLAG);
  __DSB();

  if (tmr_flag_get(MOTOR_PWM_TIMER, TMR_BRK_FLAG) != RESET)
  {
    return false;
  }
  tmr_interrupt_enable(MOTOR_PWM_TIMER, TMR_BRK_INT, TRUE);
  return true;
}

bool motor_pwm_port_output_enable(void)
{
  if ((!motor_pwm_gate_driver_enabled) ||
      (!motor_pwm_command_valid) ||
      (!motor_pwm_port_fault_check()))
  {
    return false;
  }

  MOTOR_PWM_TIMER->brk_bit.brken = FALSE;
  __DSB();

  if (!motor_pwm_port_fault_check())
  {
    return false;
  }

  tmr_output_enable(MOTOR_PWM_TIMER, TRUE);
  motor_pwm_output_enabled = (MOTOR_PWM_TIMER->brk_bit.oen != 0U);
  return motor_pwm_output_enabled;
}

void motor_pwm_port_recovery_prepare(void)
{
  motor_pwm_port_output_disable();
  motor_pwm_port_gate_driver_set(false);
  tmr_flag_clear(MOTOR_PWM_TIMER, TMR_BRK_FLAG);
  tmr_interrupt_enable(MOTOR_PWM_TIMER, TMR_BRK_INT, TRUE);
}

bool motor_pwm_port_fault_check(void)
{
  return motor_pwm_gate_driver_enabled &&
    gpio_input_data_bit_read(MOTOR_PWM_BREAK_PORT, MOTOR_PWM_BREAK_PIN) != RESET &&
    tmr_flag_get(MOTOR_PWM_TIMER, TMR_BRK_FLAG) == RESET;
}

void motor_pwm_port_output_disable(void)
{
  tmr_output_enable(MOTOR_PWM_TIMER, FALSE);
  motor_pwm_output_enabled = false;
}

void motor_pwm_port_emergency_stop(void)
{
  gpio_bits_reset(MOTOR_GATE_ENABLE_PORT, MOTOR_GATE_ENABLE_PIN);
  tmr_output_enable(MOTOR_PWM_TIMER, FALSE);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_1, 0U);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_2, 0U);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_3, 0U);
  motor_pwm_gate_driver_enabled = false;
  motor_pwm_command_valid = false;
  motor_pwm_output_enabled = false;
}

#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
static void motor_pwm_compare_preload_set(confirm_state enable)
{
  tmr_output_channel_buffer_enable(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_1, enable);
  tmr_output_channel_buffer_enable(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_2, enable);
  tmr_output_channel_buffer_enable(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_3, enable);
}
#endif
void motor_pwm_port_compare_set(const motor_pwm_compare_t *compare)
{
  uint16_t clamped_a;
  uint16_t clamped_b;
  uint16_t clamped_c;

  if (compare == NULL)
  {
    return;
  }
  clamped_a = motor_pwm_compare_clamp(compare->phase_a);
  clamped_b = motor_pwm_compare_clamp(compare->phase_b);
  clamped_c = motor_pwm_compare_clamp(compare->phase_c);
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (!motor_pwm_output_enabled)
  {
    /* Prime the active compares while MOE is off so enabling cannot expose
       an old command before the first timer update. */
    motor_pwm_compare_preload_set(FALSE);
    tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_1, clamped_a);
    tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_2, clamped_b);
    tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_3, clamped_c);
    motor_pwm_compare_preload_set(TRUE);
  }
#endif
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_1, clamped_a);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_2, clamped_b);
  tmr_channel_value_set(MOTOR_PWM_TIMER, TMR_SELECT_CHANNEL_3, clamped_c);
  motor_pwm_command_valid = true;
#if (MOTOR_POS_SENSOR_TYPE == MOTOR_POS_SENSOR_ENCODER)
  __set_PRIMASK(primask);
#endif
}

bool motor_pwm_port_output_is_enabled(void)
{
  return motor_pwm_output_enabled;
}

bool motor_pwm_port_status_read(motor_pwm_port_status_t *status)
{
  if (status == NULL)
  {
    return false;
  }

  status->software_output_enabled = motor_pwm_output_enabled;
  status->gate_driver_enabled = motor_pwm_gate_driver_enabled;
  status->timer_main_output_enabled =
    (MOTOR_PWM_TIMER->brk_bit.oen != 0U);
  status->break_flag_active =
    (tmr_flag_get(MOTOR_PWM_TIMER, TMR_BRK_FLAG) != RESET);
  status->nfault_high =
    (gpio_input_data_bit_read(MOTOR_PWM_BREAK_PORT,
                              MOTOR_PWM_BREAK_PIN) != RESET);
  return true;
}

