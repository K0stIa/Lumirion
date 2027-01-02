// Direct-drive closed-loop variant ([env:teensy40]) on the simulated rig.
#define HEAD_POLE_PAIRS 11
#define HEAD_GEAR_RATIO 1.0
#define HEAD_OPEN_LOOP 0
#define HEAD_SUPPLY_V 12.0f
#define HEAD_VOLTAGE_LIMIT 8.0f
#define HEAD_PHASE_RESISTANCE 7.2f

#include "../sim/head_sim_tests.h"

// ── Blocker 1: failed FOC alignment ──────────────────────────────────────────
void test_failed_alignment_refuses_to_drive() {
  Outcome o = isolated([] {
    sim::world().foc_alignment_fails = true;
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(300.0);
    send("r\n");
    r.spin(300.0);
    return r.outcome();
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(1.0, o.powered_s);
}

// ── Blocker 2: encoder counting against the motor ────────────────────────────
void test_index_with_reversed_encoder_steps_30_deg() {
  Outcome o = isolated([] {
    sim::world().sensor_sign = -1;
    sim::world().sensor_offset = 85.0 * DEG_TO_RAD;
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(1.4);  // initial dwell, first step, settle
    Outcome first = r.outcome();
    r.spin(18.6);
    Outcome out = r.outcome();
    out.max_excursion = first.max_excursion;
    return out;
  });
  TEST_ASSERT_DOUBLE_WITHIN(1.0, 30.0, o.max_excursion);
  TEST_ASSERT_GREATER_OR_EQUAL(10, o.pulses);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_SHARED_HEAD_SIM_TESTS();
  RUN_TEST(test_failed_alignment_refuses_to_drive);
  RUN_TEST(test_index_with_reversed_encoder_steps_30_deg);
  return UNITY_END();
}
