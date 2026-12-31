#include "motor_speed_dob.h"

#define DOB_BLEND_US 100000U

void motor_speed_dob_reset(motor_speed_dob_t *dob)
{
  dob->primed = false;
  dob->valid = false;
  dob->previous_mrpm = 0;
  dob->estimate_q16 = 0;
  dob->estimate_ma = 0;
  dob->compensation_ma = 0;
  dob->warmup_us = 0U;
}

void motor_speed_dob_init(motor_speed_dob_t *dob, int32_t coefficient_q20,
                          uint32_t rate_hz, uint32_t bandwidth_hz,
                          uint32_t gain_permille, uint32_t limit_ma)
{
  *dob = (motor_speed_dob_t){0};
  if (coefficient_q20 <= 0 || rate_hz < 1000U || rate_hz > 16000U ||
      bandwidth_hz == 0U || bandwidth_hz > 50U ||
      gain_permille > 500U || limit_ma > 10000U) return;
  dob->coefficient_q20 = coefficient_q20;
  dob->nominal_us = 1000000U / rate_hz;
  dob->tau_us = (159155U + bandwidth_hz / 2U) / bandwidth_hz;
  dob->gain_permille = gain_permille;
  dob->limit_ma = limit_ma;
}

int32_t motor_speed_dob_step(motor_speed_dob_t *dob, int32_t speed_mrpm,
                             int32_t mean_iq_ma, uint32_t dt_us)
{
  if (dob->coefficient_q20 == 0) return 0;
  if (!dob->primed || dt_us < dob->nominal_us / 4U || dt_us > 4U * dob->nominal_us)
  {
    motor_speed_dob_reset(dob);
    dob->previous_mrpm = speed_mrpm;
    dob->primed = true;
    return 0;
  }

  /* Q(s) [Iq - J/Kt * d(omega)/dt]. Keep the derivative inside the
   * filter and scale before multiplying by time to avoid 64-bit overflow.
   * mrpm and mA cancel. The mean current covers the encoder speed window. */
  const int64_t delta = (int64_t)speed_mrpm - dob->previous_mrpm;
  dob->previous_mrpm = speed_mrpm;
  const int64_t inertia_ma = (delta * dob->coefficient_q20 / 1048576) *
                              dob->nominal_us / dt_us;
  int64_t residual_ma = mean_iq_ma - inertia_ma;
  /* Bound the observer state independently of the injected current. */
  if (residual_ma > 128000) residual_ma = 128000;
  if (residual_ma < -128000) residual_ma = -128000;
  const int64_t error = residual_ma * 65536 - dob->estimate_q16;
  dob->estimate_q16 += error * dt_us / (dob->tau_us + dt_us / 2U);
  dob->estimate_ma = (int32_t)(dob->estimate_q16 / 65536);
  dob->valid = true;

  /* Reacquire gradually after a dropout, stop or reversal. A gain of
   * zero leaves the estimate available for logging without applying it. */
  dob->warmup_us += dt_us;
  if (dob->warmup_us > DOB_BLEND_US) dob->warmup_us = DOB_BLEND_US;
  int32_t out = dob->estimate_ma * (int32_t)dob->gain_permille / 1000;
  const int32_t limit = (int32_t)dob->limit_ma;
  if (out > limit) out = limit;
  if (out < -limit) out = -limit;
  dob->compensation_ma = out * (int32_t)dob->warmup_us / (int32_t)DOB_BLEND_US;
  return dob->compensation_ma;
}
