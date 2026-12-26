#include "../project/foc/foc_app/motor_hall_angle_estimator.c"
uint32_t system_core_clock=192000000U;
static uint32_t now;
static motor_parameter_t p;
static motor_hall_sample_t h;
bool motor_parameter_active_read(motor_parameter_t *out) { *out=p; return true; }
bool motor_hall_decoder_sample_read(motor_hall_sample_t *out) { *out=h; return true; }
uint32_t motor_timebase_cycles_get(void) { return now; }
uint32_t motor_timebase_cycles_elapsed(uint32_t start) { return now-start; }
#define CHECK(x) do { if(!(x)) return __LINE__; } while(0)
int main(void) {
  static const uint8_t next[8]={0,5,3,1,6,4,2,0};
  static const uint16_t angles[8]={0,58890,38627,48251,14958,6537,26968,0};
  uint16_t boundary;
  memcpy(p.hall_positive_next,next,sizeof(next));
  memcpy(p.hall_entry_angle_u16,angles,sizeof(angles));
  p.hall_rotor_offset_u16=448;
  motor_hall_angle_estimator_init();
  h.valid=true; h.direction=1; h.state=5; h.previous_state=1;
  h.electrical_frequency_millihz=10000; h.timestamp_cycles=1;
  motor_hall_angle_estimator_edge_process();
  CHECK(motor_hall_angle_estimator.valid && motor_hall_correction_remaining==0);
  boundary=(uint16_t)(angles[4]+448);
  h.state=4; h.previous_state=5; h.timestamp_cycles=2;
  motor_hall_phase_accumulator=(uint32_t)(uint16_t)(boundary-1000)<<16;
  motor_hall_angle_estimator_edge_process();
  CHECK(motor_hall_correction_remaining==1000);
  CHECK((uint16_t)(motor_hall_phase_accumulator>>16)==(uint16_t)(boundary-1000));
  now=h.timestamp_cycles+12000;
  motor_hall_angle_estimator_fast_process(now);
  CHECK(motor_hall_correction_remaining==980);
  h.timestamp_cycles=3;
  motor_hall_phase_accumulator=(uint32_t)(uint16_t)(boundary-10000)<<16;
  motor_hall_angle_estimator_edge_process();
  CHECK(!motor_hall_correction_remaining && (uint16_t)(motor_hall_phase_accumulator>>16)==boundary);
  h.direction=-1; h.timestamp_cycles=4;
  motor_hall_angle_estimator_edge_process();
  CHECK((uint16_t)(motor_hall_phase_accumulator>>16)==(uint16_t)(angles[next[4]]+448));
  CHECK(motor_hall_phase_step<0 && !motor_hall_correction_remaining);
  h.timestamp_cycles=5; h.electrical_frequency_millihz=9000;
  motor_hall_angle_estimator_edge_process(); CHECK(!motor_hall_correction_remaining);
  motor_hall_angle_estimator_motion_reset();
  CHECK(!motor_hall_angle_estimator.valid && !motor_hall_correction_remaining);
  /* Narrow sector and wrapping sector, in both directions, with delay. */
  p.hall_delay_compensation_us=75;
  for (int dir=-1; dir<=1; dir+=2) {
    for (int state=1; state<=6; ++state) {
      uint16_t start=(uint16_t)(angles[state]+448);
      uint16_t width=(uint16_t)(angles[next[state]]-angles[state]);
      uint16_t center=(uint16_t)(start+width/2);
      now=0xffff0000U;
      motor_hall_angle_estimator_init();
      h.direction=dir; h.state=state; h.timestamp_cycles=++now;
      h.previous_state=next[state];
      if (dir>0) for (int j=1;j<=6;++j) if(next[j]==state) h.previous_state=j;
      h.electrical_frequency_millihz=100000;
      motor_hall_angle_estimator_edge_process();
      CHECK(motor_hall_angle_estimator.dynamic_compensation_u16==dir*492);
      for (int i=0;i<1000;++i) {
        uint16_t before=motor_hall_angle_estimator.electrical_angle_u16;
        now+=12000U;
        motor_hall_angle_estimator_fast_process(now);
        uint16_t angle=motor_hall_angle_estimator.electrical_angle_u16;
        CHECK(motor_hall_angle_estimator.valid);
        CHECK((uint16_t)(angle-start)<=width);
        CHECK((uint16_t)(angle+motor_hall_angle_estimator.voltage_advance_u16-start)<=width);
        if (now-h.timestamp_cycles>=motor_hall_center_after_cycles) {
          int delta=(int16_t)(angle-before);
          CHECK(delta>=-18 && delta<=18);
        }
      }
      CHECK(motor_hall_angle_estimator.electrical_angle_u16==center);
      CHECK(!motor_hall_angle_estimator.dynamic_compensation_u16);
      CHECK(!motor_hall_angle_estimator.voltage_advance_u16);
      now=h.timestamp_cycles+system_core_clock+1;
      motor_hall_angle_estimator_fast_process(now);
      CHECK(!motor_hall_angle_estimator.valid);
    }
  }
  for (int dir=-1;dir<=1;dir+=2) {
    now=0xfffffe00U;
    motor_hall_angle_estimator_init();
    p.hall_delay_compensation_us=10;
    h.direction=dir; h.state=5; h.previous_state=dir>0?1:4;
    h.timestamp_cycles=++now; h.electrical_frequency_millihz=100000;
    motor_hall_angle_estimator_edge_process();
    uint16_t edge=motor_hall_angle_estimator.electrical_angle_u16;
    CHECK(motor_hall_angle_estimator.dynamic_compensation_u16==dir*66);
    CHECK(motor_hall_angle_estimator.voltage_advance_u16==dir*204);
    motor_hall_angle_estimator_fast_process(now-100U);
    CHECK(motor_hall_angle_estimator.electrical_angle_u16==edge);
    motor_hall_angle_estimator_fast_process(now+1920U); /* 10 us across DWT wrap */
    CHECK((int16_t)(motor_hall_angle_estimator.electrical_angle_u16-edge)==(dir>0?65:-66));
    motor_hall_angle_estimator_fast_process(now+1920U);
    CHECK((int16_t)(motor_hall_angle_estimator.electrical_angle_u16-edge)==(dir>0?65:-66));
    motor_hall_angle_estimator_fast_process(now+13920U);
    CHECK((int16_t)(motor_hall_angle_estimator.electrical_angle_u16-edge)==(dir>0?475:-476));
  }
  return 0;
}
