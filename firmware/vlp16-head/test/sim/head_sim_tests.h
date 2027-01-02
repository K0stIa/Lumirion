// Scenarios shared by both motor variants. Include after defining the HEAD_*
// build flags of the variant under test.
#pragma once

#include "head_sim.h"

using simtest::Outcome;
using simtest::Run;
using simtest::isolated;
using simtest::send;

void setUp() {}
void tearDown() {}

static void note_powered(const Outcome& o) {
  char msg[64];
  snprintf(msg, sizeof(msg), "driver stayed powered for %.2f s", o.powered_s);
  TEST_MESSAGE(msg);
}

// ── Healthy operation (must keep working) ────────────────────────────────────
void test_continuous_scan_keeps_turning() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("v2\n");
    r.spin(61.0);
    return r.outcome();
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_DOUBLE_WITHIN(15.0, 720.0, fabs(o.head_deg));
}

void test_index_steps_and_fires() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(40.0);
    return r.outcome();
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_GREATER_OR_EQUAL(5, o.pulses);
  // One 30 deg step per camera pulse; the run may end between a step and its
  // pulse, while the head is still settling from its overshoot.
  TEST_ASSERT_GREATER_THAN_DOUBLE(30.0 * (o.pulses - 1) - 1.0, fabs(o.head_deg));
  TEST_ASSERT_LESS_THAN_DOUBLE(30.0 * o.pulses + 5.0, fabs(o.head_deg));
}

// ── Blocker 1: a jammed head must not stay powered ───────────────────────────
void test_jam_in_index_mode_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin_until_pulses(4, 30.0);  // standing at a step, the next one is due
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(60.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_jam_at_half_rpm_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("v0.5\n");
    r.spin(10.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(60.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_jam_at_scan_speed_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("r\n");
    r.spin(10.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(60.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_repeating_the_index_command_does_not_hide_a_jam() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin_until_pulses(4, 30.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    for (int i = 0; i < 30; i++) {
      send("i30,500\n");
      r.spin(2.0);
    }
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_snagged_head_cuts_power() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("r\n");
    r.spin(10.0);
    sim::world().snag();  // a cable catches the head and stretches
    double before = sim::world().powered_s;
    r.spin(60.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

// ── Healthy heads that a stall check must leave alone ────────────────────────
void test_index_starts_from_any_rotor_angle() {
  for (double start_rad : {0.25, 0.9, 1.6, 2.4}) {
    Outcome o = isolated([start_rad] {
      sim::world().rotor = start_rad;
      simtest::boot();
      Run r;
      r.heartbeat_s = 0.5;
      send("i30,5000\n");
      r.spin(60.0);
      return r.outcome();
    });
    TEST_ASSERT_TRUE(o.powered);
    TEST_ASSERT_GREATER_OR_EQUAL(4, o.pulses);
  }
}

void test_a_short_hold_does_not_stop_the_scan() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    r.heartbeat_s = 0.5;
    send("r\n");
    r.spin(10.0);
    double before = simtest::head_deg();
    sim::world().jammed = true;
    r.spin(2.0);
    sim::world().jammed = false;
    r.spin(10.0);
    Outcome out = r.outcome();
    out.head_deg -= before;
    return out;
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_GREATER_THAN_DOUBLE(90.0, fabs(o.head_deg));
}

// ── Blocker 3: a silent host must not leave the head spinning ────────────────
void test_silent_host_stops_the_head() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;  // no heartbeat: the Pi is gone
    send("r\n");
    r.spin(120.0);
    return r.outcome();
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_link_watchdog_can_be_disabled_for_bench_use() {
  Outcome o = isolated([] {
    simtest::boot();
    Run r;
    send("w0\n");
    send("r\n");
    r.spin(60.0);
    return r.outcome();
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_GREATER_THAN_DOUBLE(600.0, fabs(o.head_deg));
}

#define RUN_SHARED_HEAD_SIM_TESTS()                            \
  RUN_TEST(test_continuous_scan_keeps_turning);                \
  RUN_TEST(test_index_steps_and_fires);                        \
  RUN_TEST(test_jam_in_index_mode_cuts_power);                 \
  RUN_TEST(test_jam_at_half_rpm_cuts_power);                   \
  RUN_TEST(test_jam_at_scan_speed_cuts_power);                 \
  RUN_TEST(test_repeating_the_index_command_does_not_hide_a_jam); \
  RUN_TEST(test_snagged_head_cuts_power);                      \
  RUN_TEST(test_index_starts_from_any_rotor_angle);            \
  RUN_TEST(test_a_short_hold_does_not_stop_the_scan);          \
  RUN_TEST(test_silent_host_stops_the_head);                   \
  RUN_TEST(test_link_watchdog_can_be_disabled_for_bench_use)
