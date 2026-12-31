/* Run the production 4 kHz control path with deterministic ADC/encoder inputs. */
#define __AT32F45x_WK_CONFIG_H
#include "../project/foc/foc_app/motor_speed_control.c"

#if defined(_MSC_VER) && !__STDC_HOSTED__
int _fltused;
void *memcpy(void *d, const void *s, size_t n)
{ unsigned char *a=d; const unsigned char *b=s; while(n--) *a++=*b++; return d; }
void *memset(void *d, int c, size_t n)
{ unsigned char *a=d; while(n--) *a++=(unsigned char)c; return d; }
#endif
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
static motor_parameter_t params;
static motor_current_control_status_t motor;
static motor_speed_feedback_t feedback;
static int32_t physical_iq;
static uint32_t age = 45;
static bool window_ready = true;

bool motor_parameter_active_read(motor_parameter_t *p) { *p = params; return true; }
bool motor_parameter_direction_inverted_get(void) { return true; }
uint32_t motor_parameter_debug_get(motor_parameter_field_t field)
{
  return field == MOTOR_PARAMETER_FIELD_SPEED_STARTUP_IQ_SLEW_MA_S ? 1000000 : 0;
}
bool motor_current_control_status_read(motor_current_control_status_t *s)
{ *s = motor; return true; }
bool motor_current_control_direct_reference_read(int32_t *id)
{ *id = 0; return motor.state == MOTOR_CURRENT_CONTROL_RUNNING; }
bool motor_current_control_command_set(const motor_current_control_command_t *c)
{ motor.command = *c; return true; }
void motor_current_control_stop(void) { motor.state = MOTOR_CURRENT_CONTROL_STOPPED; }
bool motor_speed_feedback_read(motor_speed_feedback_t *s) { *s = feedback; return true; }
bool motor_speed_feedback_standstill_confirmed(void) { return false; }
uint8_t motor_current_control_voltage_block_take(void) { return 0; }
int32_t motor_current_control_available_iq(int32_t id)
{ return id == 0 ? MOTOR_CURRENT_COMMAND_MAX_MA : 0; }
uint32_t motor_timebase_cycles_elapsed(uint32_t t) { (void)t; return age; }
uint32_t motor_timebase_cycles_to_us(uint32_t t) { return t; }
bool motor_current_control_iq_mean_read(uint32_t window, uint32_t lag, int32_t *mean)
{
  *mean = physical_iq;
  return window_ready && window == 4000 && lag == 0;
}

static void ticks(unsigned count)
{
  while (count--)
  {
    feedback.timestamp_cycles += 250U;
    motor_speed_control_process();
  }
}

int main(void)
{
  params.pole_pairs = 5;
  params.flux_linkage_uwb = 5081;
  params.speed_inertia_nkg_m2 = 200000;
  params.speed_kp_q20 = 28968;
  params.speed_ki_q20 = 182;
  params.speed_current_limit_ma = 63000;
  params.speed_maximum_rpm = 4000;
  params.speed_acceleration_rpm_per_s = params.speed_deceleration_rpm_per_s = 100000;
  params.speed_dob_bandwidth_hz = 20;
  params.speed_dob_limit_ma = 1000;
  motor.state = MOTOR_CURRENT_CONTROL_RUNNING;
  feedback.valid = true;
  feedback.window_cycles = 4000;
  feedback.filtered_speed_millirpm = 1002000;
  feedback.timestamp_cycles = UINT32_MAX - 16000U;
  physical_iq = -10000;
  motor_speed_control_init();
  CHECK(motor_speed_control_start(1002000,-10000));
  ticks(600);
  CHECK(motor_speed_control_status.dob_valid);
  CHECK(motor_speed_control_status.dob_estimate_ma >= 9998);
  CHECK(motor_speed_control_status.dob_compensation_ma == 0);
  CHECK(motor.command.quadrature_reference_ma == -10000);
  CHECK(!motor_speed_startup_slew_active);
  CHECK(motor_speed_control_current_limit_set(65900));
  CHECK(motor_speed_controller.output_limit_ma == 63000);
  CHECK(!motor_speed_startup_slew_active);
  motor_speed_control_stop();

  params.speed_dob_gain_permille = 200;
  CHECK(motor_speed_control_parameter_reload());
  CHECK(motor_speed_control_start(1002000,-10000));
  ticks(1);
  CHECK(!motor_speed_control_status.dob_valid);
  ticks(100);
  CHECK(motor_speed_control_status.dob_compensation_ma == 250);
  ticks(500);
  CHECK(motor_speed_control_status.dob_compensation_ma == 1000);
  CHECK(motor.command.quadrature_reference_ma == -11000);
  physical_iq = 10000;
  motor_speed_control_process(); /* Duplicate stamp cannot advance the filter. */
  CHECK(motor_speed_control_status.dob_estimate_ma >= 9998);
  feedback.valid = false;
  ticks(1);
  CHECK(!motor_speed_control_status.dob_valid && motor.command.quadrature_reference_ma == -10000);
  feedback.valid = true;
  ticks(1);
  CHECK(!motor_speed_control_status.dob_valid);
  ticks(500);
  CHECK(motor_speed_control_status.dob_compensation_ma == -1000);
  CHECK(motor.command.quadrature_reference_ma == -9000);
  window_ready = false;
  ticks(1);
  CHECK(!motor_speed_control_status.dob_valid);
  window_ready = true;
  physical_iq = -10000;
  ticks(600);
  CHECK(motor_speed_control_current_limit_set(10500));
  ticks(1);
  CHECK(motor.command.quadrature_reference_ma == -10500 && motor_speed_control_status.current_limited);
  CHECK(motor_speed_control_current_limit_set(0));
  CHECK(!motor_speed_control_status.dob_valid && !motor.command.quadrature_reference_ma);
  ticks(8);
  CHECK(!motor_speed_control_status.dob_compensation_ma && !motor.command.quadrature_reference_ma);
  motor_speed_control_stop();

  /* At the identified J/Kt, a 1 rpm increase in 250 us requires 2198 mA.
     A faster/slower window centre must give the same estimate. */
  motor_speed_dob_t d = motor_speed_dob;
  motor_speed_dob_reset(&d);
  int32_t speed = 0;
  motor_speed_dob_step(&d, speed, 2198, 250);
  for (unsigned n=0; n<500; ++n)
  {
    const int32_t dt = n%2 ? 125 : 375;
    speed += 4*dt;
    motor_speed_dob_step(&d, speed, 2198, dt);
  }
  CHECK(d.valid && d.estimate_ma >= -2 && d.estimate_ma <= 2);
  CHECK(motor_speed_dob_step(&d, speed-5000, 2198, 250)>0);
  CHECK(!motor_speed_dob_step(&d, speed, 2198, 3000) && !d.valid);

  CHECK(motor_speed_control_parameter_reload());
  CHECK(motor_speed_controller.output_limit_ma == 0);
  CHECK(motor_speed_control_current_limit_set(65900));
  CHECK(motor_speed_controller.output_limit_ma == 63000);
  params.speed_inertia_nkg_m2 = 0;
  CHECK(motor_speed_control_parameter_reload());
  CHECK(motor_speed_control_start(1002000,-10000));
  ticks(500);
  CHECK(!motor_speed_control_status.dob_valid && motor.command.quadrature_reference_ma == -10000);
  return 0;
}
