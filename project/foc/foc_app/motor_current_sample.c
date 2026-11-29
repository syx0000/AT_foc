/**
 * @file    motor_current_sample.c
 * @brief   三相电流采样与保护 功能实现
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include "at32f45x.h"
#include "motor_current_sample.h"
#include "motor_control_config.h"
#include "motor_pwm_port.h"

static volatile bool motor_current_offsets_ready;
static volatile uint16_t motor_current_phase_a_offset_raw;
static volatile uint16_t motor_current_phase_b_offset_raw;
static volatile motor_current_sample_state_t motor_current_state;

/**
 * @brief 计算32位有符号电流的绝对值。
 * @param value 输入电流，单位mA。
 * @return 输入值的无符号绝对值。
 */
static uint32_t motor_current_sample_abs(int32_t value)
{
  return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

void motor_current_sample_init(void)
{
  motor_current_offsets_ready = false;
  motor_current_phase_a_offset_raw = 0U;
  motor_current_phase_b_offset_raw = 0U;
  motor_current_state.phase_a_ma = 0L;
  motor_current_state.phase_b_ma = 0L;
  motor_current_state.phase_c_ma = 0L;
  motor_current_state.phase_a_q15 = 0;
  motor_current_state.phase_b_q15 = 0;
  motor_current_state.phase_c_q15 = 0;
  motor_current_state.sample_count = 0U;
  motor_current_state.overcurrent_count = 0U;
  motor_current_state.overcurrent_fault = false;
  motor_current_state.overcurrent_trip_phase_a_ma = 0L;
  motor_current_state.overcurrent_trip_phase_b_ma = 0L;
  motor_current_state.overcurrent_trip_phase_c_ma = 0L;
}

static bool motor_current_sample_offsets_valid(
  uint16_t phase_a_offset_raw,
  uint16_t phase_b_offset_raw)
{
  uint32_t offset_min = MOTOR_CURRENT_OFFSET_NOMINAL_COUNTS -
                        MOTOR_CURRENT_OFFSET_TOLERANCE_COUNTS;
  uint32_t offset_max = MOTOR_CURRENT_OFFSET_NOMINAL_COUNTS +
                        MOTOR_CURRENT_OFFSET_TOLERANCE_COUNTS;
  uint32_t offset_difference;

  if (((uint32_t)phase_a_offset_raw < offset_min) ||
      ((uint32_t)phase_a_offset_raw > offset_max) ||
      ((uint32_t)phase_b_offset_raw < offset_min) ||
      ((uint32_t)phase_b_offset_raw > offset_max))
  {
    return false;
  }

  if (phase_a_offset_raw >= phase_b_offset_raw)
  {
    offset_difference = phase_a_offset_raw - phase_b_offset_raw;
  }
  else
  {
    offset_difference = phase_b_offset_raw - phase_a_offset_raw;
  }

  return offset_difference <= MOTOR_CURRENT_OFFSET_DIFFERENCE_MAX;
}

bool motor_current_sample_offsets_set(
  uint16_t phase_a_offset_raw,
  uint16_t phase_b_offset_raw)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (!motor_current_sample_offsets_valid(phase_a_offset_raw,
                                           phase_b_offset_raw))
  {
    motor_current_offsets_ready = false;
    __set_PRIMASK(primask);
    return false;
  }

  motor_current_phase_a_offset_raw = phase_a_offset_raw;
  motor_current_phase_b_offset_raw = phase_b_offset_raw;
  motor_current_state.sample_count = 0U;
  motor_current_state.overcurrent_count = 0U;
  motor_current_state.overcurrent_fault = false;
  motor_current_state.overcurrent_trip_phase_a_ma = 0L;
  motor_current_state.overcurrent_trip_phase_b_ma = 0L;
  motor_current_state.overcurrent_trip_phase_c_ma = 0L;
  motor_current_offsets_ready = true;
  __set_PRIMASK(primask);

  return true;
}

static int32_t motor_current_sample_raw_to_ma(
  uint16_t adc_raw,
  uint16_t offset_raw)
{
  const int32_t adc_delta = (int32_t)adc_raw - (int32_t)offset_raw;
#if MOTOR_ADC_REFERENCE_UV == 3300000UL && MOTOR_ADC_FULL_SCALE_COUNTS == 4095U && \
    MOTOR_CURRENT_SHUNT_UOHM == 2500U && MOTOR_CURRENT_CSA_GAIN == 10U
  /* The board scaling reduces exactly to 8800/273. */
  const int32_t current_ma = adc_delta * 8800 / 273;
#else
  const int64_t denominator =
    (int64_t)MOTOR_ADC_FULL_SCALE_COUNTS *
    (int64_t)MOTOR_CURRENT_SHUNT_UOHM *
    (int64_t)MOTOR_CURRENT_CSA_GAIN;

  const int64_t current_ma = (int64_t)adc_delta *
               (int64_t)MOTOR_ADC_REFERENCE_UV * 1000LL /
               denominator;
#endif

#if MOTOR_CURRENT_ADC_POLARITY_POSITIVE == 0U
  return (int32_t)-current_ma;
#else
  return (int32_t)current_ma;
#endif
}

static int16_t motor_current_sample_ma_to_q15(int32_t current_ma)
{
  if (current_ma >= MOTOR_CURRENT_Q15_BASE_MA) return 32767;
  if (current_ma <= -MOTOR_CURRENT_Q15_BASE_MA) return -32768;
#if (MOTOR_CURRENT_Q15_BASE_MA % 1024L == 0L) && (MOTOR_CURRENT_Q15_BASE_MA <= 67108863L)
  return (int16_t)(current_ma * 32 / (MOTOR_CURRENT_Q15_BASE_MA / 1024L));
#else
  return (int16_t)((int64_t)current_ma * 32768LL / MOTOR_CURRENT_Q15_BASE_MA);
#endif
}

bool motor_current_sample_process(const motor_adc_fast_sample_t *sample,
                                  bool monitor_overcurrent)
{

  if ((sample == 0) || (!motor_current_offsets_ready))
  {
    return false;
  }

  motor_current_state.phase_a_raw = sample->phase_a_raw;
  motor_current_state.phase_b_raw = sample->phase_b_raw;
  const int32_t phase_a_ma = motor_current_sample_raw_to_ma(
    sample->phase_a_raw, motor_current_phase_a_offset_raw);
  const int32_t phase_b_ma = motor_current_sample_raw_to_ma(
    sample->phase_b_raw, motor_current_phase_b_offset_raw);
  const int32_t phase_c_ma = -(phase_a_ma + phase_b_ma);
  motor_current_state.phase_a_ma = phase_a_ma;
  motor_current_state.phase_b_ma = phase_b_ma;
  motor_current_state.phase_c_ma = phase_c_ma;
  motor_current_state.phase_a_q15 = motor_current_sample_ma_to_q15(phase_a_ma);
  motor_current_state.phase_b_q15 = motor_current_sample_ma_to_q15(phase_b_ma);
  motor_current_state.phase_c_q15 = motor_current_sample_ma_to_q15(phase_c_ma);
  motor_current_state.sample_count++;

  /* EN_GATE is dropped after any fault, at which point the current-sense
     outputs collapse toward zero ADC codes.  Those samples are not physical
     phase currents and must not create a secondary software-overcurrent. */
  if (!motor_pwm_port_output_is_enabled())
  {
    motor_current_state.overcurrent_count = 0U;
  }
  else if (monitor_overcurrent)
  {
    if (motor_current_state.overcurrent_count <
        MOTOR_SOFTWARE_OVERCURRENT_SAMPLES)
    {
      motor_current_state.overcurrent_count++;
    }
  }
  else
  {
    motor_current_state.overcurrent_count = 0U;
  }

  if ((!motor_current_state.overcurrent_fault) &&
      (motor_current_state.overcurrent_count >=
       MOTOR_SOFTWARE_OVERCURRENT_SAMPLES))
  {
    motor_current_state.overcurrent_fault = true;
    motor_current_state.overcurrent_trip_phase_a_ma =
      motor_current_state.phase_a_ma;
    motor_current_state.overcurrent_trip_phase_b_ma =
      motor_current_state.phase_b_ma;
    motor_current_state.overcurrent_trip_phase_c_ma =
      motor_current_state.phase_c_ma;
    return true;
  }

  return false;
}

bool motor_current_sample_state_read(motor_current_sample_state_t *state)
{
  uint32_t primask;

  if (state == 0)
  {
    return false;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  state->phase_a_raw = motor_current_state.phase_a_raw;
  state->phase_b_raw = motor_current_state.phase_b_raw;
  state->phase_a_offset_raw = motor_current_phase_a_offset_raw;
  state->phase_b_offset_raw = motor_current_phase_b_offset_raw;
  state->phase_a_ma = motor_current_state.phase_a_ma;
  state->phase_b_ma = motor_current_state.phase_b_ma;
  state->phase_c_ma = motor_current_state.phase_c_ma;
  state->phase_a_q15 = motor_current_state.phase_a_q15;
  state->phase_b_q15 = motor_current_state.phase_b_q15;
  state->phase_c_q15 = motor_current_state.phase_c_q15;
  state->sample_count = motor_current_state.sample_count;
  state->overcurrent_count = motor_current_state.overcurrent_count;
  state->overcurrent_fault = motor_current_state.overcurrent_fault;
  state->overcurrent_trip_phase_a_ma =
    motor_current_state.overcurrent_trip_phase_a_ma;
  state->overcurrent_trip_phase_b_ma =
    motor_current_state.overcurrent_trip_phase_b_ma;
  state->overcurrent_trip_phase_c_ma =
    motor_current_state.overcurrent_trip_phase_c_ma;
  __set_PRIMASK(primask);

  return motor_current_offsets_ready && (state->sample_count != 0U);
}

bool motor_current_sample_control_read(motor_current_sample_control_t *sample)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  sample->phase_a_q15 = motor_current_state.phase_a_q15;
  sample->phase_b_q15 = motor_current_state.phase_b_q15;
  sample->overcurrent_fault = motor_current_state.overcurrent_fault;
  const bool valid = motor_current_offsets_ready && motor_current_state.sample_count != 0U;
  __set_PRIMASK(primask);
  return valid;
}

bool motor_current_sample_fault_clear(void)
{
  uint32_t primask;
  bool safe;

  primask = __get_PRIMASK();
  __disable_irq();
  safe = motor_current_offsets_ready &&
    (motor_current_sample_abs(motor_current_state.phase_a_ma) <
     MOTOR_SOFTWARE_OVERCURRENT_MA) &&
    (motor_current_sample_abs(motor_current_state.phase_b_ma) <
     MOTOR_SOFTWARE_OVERCURRENT_MA) &&
    (motor_current_sample_abs(motor_current_state.phase_c_ma) <
     MOTOR_SOFTWARE_OVERCURRENT_MA);
  if (safe)
  {
    motor_current_state.overcurrent_count = 0U;
    motor_current_state.overcurrent_fault = false;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
  return safe;
}
