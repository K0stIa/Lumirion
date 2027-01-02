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
    sim::world().jammed = true;  // the alignment sweep cannot move the rotor
    simtest::boot();
    double during_alignment = sim::world().powered_s;
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(30.0);
    send("r\n");
    r.spin(30.0);
    Outcome out = r.outcome();
    out.powered_s -= during_alignment;
    return out;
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
    simtest::boot();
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
  // The first step may overshoot while it settles; before the fix it ran to about 200 deg.
  TEST_ASSERT_DOUBLE_WITHIN(10.0, 30.0, o.max_excursion);
  TEST_ASSERT_GREATER_OR_EQUAL(5, o.pulses);
}

// ── Jams the closed loop can only tell from friction by waiting ──────────────
void test_jam_just_short_of_an_index_step_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin_until_pulses(3, 30.0);
    double target = simtest::head_deg() + 30.0;
    for (int i = 0; i < 5000 && simtest::head_deg() < target - 1.0; i++) r.spin(0.001);
    sim::world().jammed = true;  // within a degree of the step, not settled
    double before = sim::world().powered_s;
    r.spin(90.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(HEAD_STALL_SLOW_TIMEOUT_MS * 1e-3 + 5.0, o.powered_s);
}

void test_jam_before_the_scan_gets_going_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    double during_alignment = sim::world().powered_s;
    sim::world().jammed = true;
    Run r;
    r.heartbeat_s = 0.5;
    send("v0.5\n");
    r.spin(90.0);
    Outcome out = r.outcome();
    out.powered_s -= during_alignment;
    return out;
  });
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(HEAD_STALL_SLOW_TIMEOUT_MS * 1e-3 + 5.0, o.powered_s);
}

void test_stall_stays_latched_until_stop() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("r\n");
    r.spin(10.0);
    sim::world().jammed = true;
    r.spin(10.0);               // STALL
    sim::world().jammed = false;
    send("r\n");                // refused: still latched
    r.spin(5.0);
    Outcome refused = r.outcome();
    send("x\n");
    send("r\n");                // accepted after the stop
    r.spin(5.0);
    Outcome out = r.outcome();
    out.pulses = refused.powered ? 1 : 0;  // reuse a field: was it powered while latched
    return out;
  });
  TEST_ASSERT_EQUAL(0, o.pulses);
  TEST_ASSERT_TRUE(o.powered);
}

// ── A slow start against friction is not a stall ─────────────────────────────
void test_slow_scan_breaks_away_from_rest() {
  Outcome o = isolated([] {
    simtest::boot();
    sim::world().friction = 0.03;  // needs about 2 V to break away
    Run r;
    r.heartbeat_s = 0.5;
    send("v0.5\n");
    r.spin(40.0);
    return r.outcome();
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_GREATER_THAN_DOUBLE(30.0, fabs(o.head_deg));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_SHARED_HEAD_SIM_TESTS();
  RUN_TEST(test_failed_alignment_refuses_to_drive);
  RUN_TEST(test_index_with_reversed_encoder_steps_30_deg);
  RUN_TEST(test_jam_just_short_of_an_index_step_cuts_power);
  RUN_TEST(test_jam_before_the_scan_gets_going_cuts_power);
  RUN_TEST(test_stall_stays_latched_until_stop);
  RUN_TEST(test_slow_scan_breaks_away_from_rest);
  return UNITY_END();
}
