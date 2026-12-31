/* Exercise the real AT32 frame decoder without linking the peripheral drivers. */
#define __CORE_CM4_H_GENERIC
#define __CORE_CM4_H_DEPENDANT
#define __AT32F45x_WK_CONFIG_H
#define __IO volatile
#define __I volatile const
#define __O volatile
static void motor_can_init(void);
static void motor_can_task(void);
#include "../project/src/motor_can.c"

#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

uint32_t motor_parameter_debug_get(motor_parameter_field_t field)
{ return field == MOTOR_PARAMETER_FIELD_CAN_NODE_ID ? 2U : 0U; }

/* The speed-command branch must not run for limit frames. */
int32_t motor_speed_control_maximum_rpm_get(void) { return 4000; }
bool motor_control_status_read(motor_control_status_t *s) { (void)s; return false; }
bool motor_control_speed_control_start(int32_t rpm) { (void)rpm; return false; }
bool motor_control_speed_control_target_set(int32_t rpm) { (void)rpm; return false; }
void motor_control_stop(void) { __builtin_trap(); }

static int32_t received_peak_ma;
bool motor_speed_control_current_limit_set(int32_t peak_ma)
{ received_peak_ma = peak_ma; return true; }

int main(void)
{
  can_rxbuf_type rx = {0};
  rx.id = 2;
  rx.id_type = CAN_ID_STANDARD;
  rx.frame_type = CAN_FRAME_DATA;
  rx.fd_format = CAN_FORMAT_CLASSIC;
  rx.data_length = CAN_DLC_BYTES_3;
  rx.data[0] = 0x14;

  /* Check floor(sqrt(2) * RMS) without using the implementation's multiplier. */
  for (uint32_t raw = 0; raw <= UINT16_MAX; ++raw)
  {
    const uint64_t square = 200ULL * raw * raw;
    rx.data[1] = (uint8_t)(raw >> 8);
    rx.data[2] = (uint8_t)raw;
    CHECK(motor_can_command_apply(&rx));
    CHECK(received_peak_ma >= 0);
    const uint64_t peak = (uint32_t)received_peak_ma;
    CHECK(peak * peak <= square && square < (peak + 1) * (peak + 1));
  }

  CHECK(received_peak_ma == 926804);
  rx.data[1] = 0x0F;
  rx.data[2] = 0xA0; /* 40 A RMS */
  CHECK(motor_can_command_apply(&rx));
  CHECK(received_peak_ma == 56568);
  rx.data[1] = rx.data[2] = 0;
  rx.data_length = CAN_DLC_BYTES_2;
  CHECK(!motor_can_command_apply(&rx));
  rx.data_length = CAN_DLC_BYTES_3;
  rx.id = 1;
  CHECK(!motor_can_command_apply(&rx));
  CHECK(received_peak_ma == 56568);
  rx.id = 2;
  CHECK(motor_can_command_apply(&rx));
  CHECK(received_peak_ma == 0);
  return 0;
}
