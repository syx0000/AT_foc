#ifndef MOTOR_SPEED_DOB_H
#define MOTOR_SPEED_DOB_H

#include <stdbool.h>
#include <stdint.h>

/* All current and speed inputs use the same logical shaft direction.
 * coefficient_q20 = (J / Kt) * 2*pi/60 * nominal_speed_rate * 2^20. */
typedef struct
{
  int32_t coefficient_q20;
  uint32_t nominal_us, tau_us, gain_permille, limit_ma;
  int32_t previous_mrpm, estimate_ma, compensation_ma;
  int64_t estimate_q16;
  uint32_t warmup_us;
  bool primed, valid;
} motor_speed_dob_t;

void motor_speed_dob_reset(motor_speed_dob_t *dob);
void motor_speed_dob_init(motor_speed_dob_t *dob, int32_t coefficient_q20,
                          uint32_t rate_hz, uint32_t bandwidth_hz,
                          uint32_t gain_permille, uint32_t limit_ma);
/* Call once per new velocity window. dt_us is the spacing of window centres. */
int32_t motor_speed_dob_step(motor_speed_dob_t *dob, int32_t speed_mrpm,
                             int32_t mean_iq_ma, uint32_t dt_us);
#endif
