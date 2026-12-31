/**
 * @file    motor_parameter_storage_test.c
 * @brief   电机参数Flash双槽存储 单元测试
 * @author  随永祥
 * @date    2026-09-04
 * @version 1.0
 */

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "flash_port.h"
#include "motor_control.h"
#include "motor_parameter.h"
#include "motor_pwm_port.h"

static uint8_t test_flash[2U * FLASH_SECTOR_SIZE];
static bool test_running;
static bool test_pwm_enabled;
#include "../project/foc/foc_app/motor_parameter_storage.c"

HAL_StatusTypeDef flash_port_sector_erase(uint32_t addr)
{
  if ((addr < FLASH_USER_START_ADDR) ||
      (addr >= FLASH_USER_END_ADDR)) return HAL_ERROR;
  memset(&test_flash[addr - FLASH_USER_START_ADDR], 0xFF,
         FLASH_SECTOR_SIZE);
  return HAL_OK;
}

HAL_StatusTypeDef flash_port_write(uint32_t addr, const void *data, uint32_t len)
{
  uint32_t offset = addr - FLASH_USER_START_ADDR;
  uint32_t index;

  if ((addr < FLASH_USER_START_ADDR) ||
      (len > sizeof(test_flash) - offset)) return HAL_ERROR;
  for (index = 0U; index < len; index++) test_flash[offset + index] &=
    ((const uint8_t *)data)[index];
  return HAL_OK;
}

void flash_port_read(uint32_t addr, void *data, uint32_t len)
{
  memcpy(data, &test_flash[addr - FLASH_USER_START_ADDR], len);
}

uint32_t flash_port_crc32(const void *data, uint32_t len)
{
  const uint8_t *byte = data;
  uint32_t crc = 0xFFFFFFFFU;
  uint32_t bit;

  while (len-- != 0U)
  {
    crc ^= *byte++;
    for (bit = 0U; bit < 8U; bit++)
      crc = (crc >> 1) ^ (0xEDB88320U &
            (uint32_t)-(int32_t)(crc & 1U));
  }
  return ~crc;
}

bool motor_control_status_read(motor_control_status_t *status)
{
  memset(status, 0, sizeof(*status));
  status->state = test_running ? MOTOR_CONTROL_STATE_SPEED_CONTROL : MOTOR_CONTROL_STATE_READY;
  return true;
}

bool motor_pwm_port_output_is_enabled(void) { return test_pwm_enabled; }

/* This test has no timer peripheral or active break input. */
#define RESET 0
#define tmr_flag_get(timer, flag) RESET
#include "../project/foc/foc_app/motor_parameter.c"

/* Exercise the real parameter manager, validation, 64-bit diff and Flash migrations. */
int main(void)
{
  motor_parameter_t p, loaded;
  motor_parameter_diff_t diff;
  motor_parameter_storage_status_t status;
  motor_parameter_init();
  assert(motor_parameter_active_read(&p));
  assert(motor_parameter_validate(&p));
  const motor_parameter_t factory = p;
  assert(p.pole_pairs == 5 && p.phase_resistance_mohm == 75 && p.flux_linkage_uwb == 4518);
  assert(p.direct_inductance_uh == 94 && p.quadrature_inductance_uh == 74);
  assert(p.current_loop_bandwidth_hz == 300 && p.current_ki_q15 == 290);
  assert(p.current_d_kp_q15 == 5806 && p.current_q_kp_q15 == 4571);
  assert(p.direction_inverted == 1 && p.speed_kp_q20 == 97733 && p.speed_ki_q20 == 400);
  assert(p.speed_maximum_rpm == 4000 && p.speed_current_limit_ma == 65900);
  assert(p.speed_acceleration_rpm_per_s == 200000 && p.speed_deceleration_rpm_per_s == 90000);
  assert(p.speed_startup_iq_slew_ma_s == 1000000 && p.speed_inertia_nkg_m2 == 600000);
  assert(p.speed_pi_bandwidth_hz == 8 && p.speed_dob_gain_permille == 500);
  assert(p.speed_dob_bandwidth_hz == 20 && p.speed_dob_limit_ma == 5000);
  assert(p.hall_rotor_offset_u16 == 65509 && p.hall_delay_compensation_us == 75);
  assert(p.encoder_electrical_zero_u16 == 0);
  const uint8_t next[8] = {0,3,6,2,5,1,4,0};
  const uint16_t angle[8] = {0,16360,39216,28539,61437,6369,49271,0};
  assert(memcmp(p.hall_positive_next, next, sizeof(next)) == 0);
  assert(memcmp(p.hall_entry_angle_u16, angle, sizeof(angle)) == 0);
  assert(p.startup_align_ma == 10000 && p.startup_align_ms == 250 && p.startup_if_max_ma == 10000);
  assert(p.startup_ramp_mhz_s == 20000 && p.startup_timeout_ms == 3000);
  assert(p.offset_iq_ma == 10000 && p.offset_voltage_pct == 30 && p.offset_voltage_mv == 8400);
  assert(p.offset_settle_ms == 2000 && p.offset_measure_ms == 4000);
  assert(p.flux_iq_ma == 10000 && p.flux_voltage_pct == 30 && p.flux_voltage_mv == 8400);
  assert(p.flux_settle_ms == 2000 && p.flux_measure_ms == 4000);
  assert(p.hall_scan_mv == 1200 && p.hall_scan_mhz == 5000 && p.can_node_id == 1);
  assert(p.stall_speed_rpm == 30 && p.stall_time_ms == 1000);
  test_running=true;
  assert(!motor_parameter_candidate_24v_profile());
  test_running=false; test_pwm_enabled=true;
  assert(!motor_parameter_candidate_24v_profile());
  test_pwm_enabled=false;
  assert(motor_parameter_candidate_24v_profile());
  assert(motor_parameter_candidate_read(&loaded));
  assert(loaded.phase_resistance_mohm==86 && loaded.direct_inductance_uh==71);
  assert(loaded.quadrature_inductance_uh==60);
  assert(loaded.current_loop_bandwidth_hz==2000);
  assert(loaded.current_d_kp_q15==29236 && loaded.current_q_kp_q15==24706);
  assert(loaded.current_ki_q15==2213 && loaded.speed_current_limit_ma==60000);
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_CURRENT_LIMIT_MA, MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_CURRENT_LIMIT_MA, MOTOR_SPEED_CONTROL_CURRENT_LIMIT_MA + 1));
  assert(loaded.speed_maximum_rpm==4000 && loaded.speed_acceleration_rpm_per_s==30000);
  assert(loaded.speed_deceleration_rpm_per_s==30000);
  assert(loaded.speed_startup_iq_slew_ma_s==200000);
  assert(loaded.flux_linkage_uwb==p.flux_linkage_uwb && loaded.speed_kp_q20==p.speed_kp_q20 && loaded.speed_ki_q20==p.speed_ki_q20);
  assert(memcmp(loaded.hall_entry_angle_u16,p.hall_entry_angle_u16,sizeof(p.hall_entry_angle_u16))==0);
  assert(motor_parameter_active_read(&loaded));
  assert(memcmp(&loaded,&p,sizeof(p))==0); /* never changes the running profile */
  motor_parameter_candidate_discard();
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S, 0));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S, 1000000));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_ACCELERATION_RPM_PER_S, 1000001));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DECELERATION_RPM_PER_S, 0));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DECELERATION_RPM_PER_S, 1000000));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DECELERATION_RPM_PER_S, 1000001));
  assert(motor_parameter_candidate_read(&loaded) && loaded.speed_acceleration_rpm_per_s == 1000000U);
  assert(loaded.speed_deceleration_rpm_per_s == 1000000U);
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_CAN_NODE_ID, 128));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_OFFSET_VOLTAGE_PCT, 58));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_STARTUP_TIMEOUT_MS, 100));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_STARTUP_ALIGN_MA, 25000));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_STARTUP_RAMP_MHZ_S, 20500));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_PI_BANDWIDTH_HZ, 0));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_PI_BANDWIDTH_HZ, 31));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_GAIN_PERMILLE, -1));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_GAIN_PERMILLE, 501));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_LIMIT_MA, 10001));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_BANDWIDTH_HZ, 0));
  assert(!motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_BANDWIDTH_HZ, 51));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_INERTIA_NKG_M2, 200000));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_GAIN_PERMILLE, 100));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_LIMIT_MA, 0));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_DOB_BANDWIDTH_HZ, 25));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_SPEED_PI_BANDWIDTH_HZ, 10));
  assert(motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_SPEED_DOB_GAIN_PERMILLE) == 500);
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_CAN_NODE_ID, 7));
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_OFFSET_IQ_MA, 12000));
  assert(motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_CAN_NODE_ID) == 1U);
  assert(motor_parameter_diff_read(&diff));
  assert((diff.scalar_fields & (1ULL << MOTOR_PARAMETER_FIELD_CAN_NODE_ID)) != 0U);
  assert((diff.scalar_fields & (1ULL << MOTOR_PARAMETER_FIELD_SPEED_DOB_GAIN_PERMILLE)) != 0U);
  assert((diff.scalar_fields & (1ULL << MOTOR_PARAMETER_FIELD_SPEED_DOB_LIMIT_MA)) != 0U);
  assert(MOTOR_PARAMETER_FIELD_CAN_NODE_ID >= 32);
  test_running = true;
  assert(!motor_parameter_candidate_accept());
  assert(!motor_parameter_storage_save());
  test_running = false;
  test_pwm_enabled = true;
  assert(!motor_parameter_candidate_accept());
  assert(!motor_parameter_storage_save());
  test_pwm_enabled = false;
  assert(motor_parameter_candidate_accept());
  assert(motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_CAN_NODE_ID) == 7U);
  assert(motor_parameter_active_read(&p));
  assert(p.offset_iq_ma == 12000U && p.flux_iq_ma == 10000U);
  assert(p.speed_dob_gain_permille == 100 && p.speed_dob_limit_ma == 0);
  assert(p.speed_dob_bandwidth_hz == 25 && p.speed_pi_bandwidth_hz == 10);
  assert(p.speed_kp_q20 == 97733 && p.speed_ki_q20 == 400); /* tuning is explicit */
  memset(test_flash, 0xFF, sizeof(test_flash));
  assert(motor_parameter_storage_save());
  assert(motor_parameter_storage_status_read(&status));
  assert(status.sequence == 1U);
  motor_parameter_init();
  assert(motor_parameter_storage_init());
  assert(motor_parameter_active_read(&loaded));
  assert(loaded.speed_acceleration_rpm_per_s == 1000000U && loaded.speed_deceleration_rpm_per_s == 1000000U);
  assert(memcmp(&p, &loaded, sizeof(p)) == 0);
  assert(motor_parameter_storage_defaults());
  assert(motor_parameter_active_read(&loaded) && memcmp(&loaded,&factory,sizeof(factory)) == 0);
  assert(motor_parameter_candidate_read(&loaded) && memcmp(&loaded,&factory,sizeof(factory)) == 0);
  assert(motor_parameter_storage_load()); /* Restoring defaults did not write Flash. */
  assert(motor_parameter_active_read(&loaded) && memcmp(&loaded,&p,sizeof(p)) == 0);
  /* A second write uses the other slot. Damage it: valid first slot survives. */
  assert(motor_parameter_candidate_field_set(MOTOR_PARAMETER_FIELD_CAN_NODE_ID, 8));
  assert(motor_parameter_candidate_accept());
  assert(motor_parameter_storage_save());
  test_flash[FLASH_SECTOR_SIZE + offsetof(motor_parameter_storage_record_t, parameter)] ^= 1U;
  assert(motor_parameter_storage_init());
  assert(motor_parameter_debug_get(MOTOR_PARAMETER_FIELD_CAN_NODE_ID) == 7U);
  /* Historical Flash payload lengths in bytes, independent of today's layout. */
  const uint16_t lengths[] = {0, 0, 72, 80, 84, 164, 168, 172, 172, 176};
  for (uint16_t version=2U; version<=9U; version++)
  {
    uint16_t length = lengths[version];
    motor_parameter_storage_record_t old;
    uint32_t crc, marker=MOTOR_PARAMETER_STORAGE_COMMIT_MARKER;
    uint32_t header=offsetof(motor_parameter_storage_record_t, parameter);
    memset(&old, 0, sizeof(old));
    old.magic=MOTOR_PARAMETER_STORAGE_MAGIC;
    old.format_version=version; old.length=length; old.sequence=42U;
    old.parameter=p;
    old.parameter.pole_pairs=5;
    old.parameter.flux_linkage_uwb=5081;
    old.parameter.speed_kp_q20=18000;
    old.parameter.speed_ki_q20=180;
    old.parameter.speed_acceleration_rpm_per_s=85000;
    old.parameter.speed_deceleration_rpm_per_s=65000;
    old.parameter.speed_startup_iq_slew_ma_s=500000;
    old.parameter.speed_inertia_nkg_m2=200000;
    old.parameter.encoder_electrical_zero_u16=123;
    old.parameter.hall_rotor_offset_u16=1234U;
    crc=flash_port_crc32(&old, header+length);
    memset(test_flash, 0xFF, sizeof(test_flash));
    memcpy(test_flash, &old, header+length);
    memcpy(test_flash+header+length, &crc, 4);
    memcpy(test_flash+header+length+4, &marker, 4);
    motor_parameter_init();
    assert(motor_parameter_storage_init());
    assert(motor_parameter_active_read(&loaded));
    assert(loaded.hall_rotor_offset_u16 == 1234U && loaded.speed_kp_q20 == 18000);
    assert(loaded.speed_ki_q20 == 180 && loaded.pole_pairs == 5 && loaded.flux_linkage_uwb == 5081);
    assert(loaded.speed_inertia_nkg_m2 == (version == 9U ? 200000U : 0U));
    assert(loaded.encoder_electrical_zero_u16 == (version < 7U ? 0 : version == 7U ? 615 : 123));
    assert(loaded.speed_dob_gain_permille == 0 && loaded.speed_pi_bandwidth_hz == 8);
    assert(loaded.speed_dob_limit_ma == 1000 && loaded.speed_dob_bandwidth_hz == 20);
    if (version < 5U) assert(loaded.startup_align_ma == MOTOR_CURRENT_STARTUP_ALIGNMENT_CURRENT_MA);
    assert(loaded.speed_acceleration_rpm_per_s == (version < 3U ? 30000U : 85000U));
    assert(loaded.speed_deceleration_rpm_per_s == (version < 6U ? 30000U : 65000U));
    assert(loaded.speed_startup_iq_slew_ma_s == (version < 7U ? 200000U : 500000U));
    assert(loaded.offset_iq_ma == (version < 5U ? MOTOR_COMMISSIONING_IQ_REFERENCE_MA : p.offset_iq_ma));
    assert(loaded.can_node_id == (version < 5U ? MOTOR_CAN_NODE_ID : p.can_node_id));
    assert(motor_parameter_storage_save());
    assert(motor_parameter_storage_status_read(&status));
    assert(status.sequence == 43U);
    motor_parameter_init();
    assert(motor_parameter_storage_init());
    assert(motor_parameter_active_read(&p));
    assert(memcmp(&p, &loaded, sizeof(p)) == 0);
  }
  return 0;
}
