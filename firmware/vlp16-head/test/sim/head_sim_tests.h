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
    setup();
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
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(20.0);
    return r.outcome();
  });
  TEST_ASSERT_TRUE(o.powered);
  TEST_ASSERT_GREATER_OR_EQUAL(10, o.pulses);
  // One 30 deg step per camera pulse; the run may end between a step and its pulse.
  TEST_ASSERT_GREATER_THAN_DOUBLE(30.0 * (o.pulses - 1) - 1.0, fabs(o.head_deg));
  TEST_ASSERT_LESS_THAN_DOUBLE(30.0 * o.pulses + 1.0, fabs(o.head_deg));
}

// ── Blocker 1: a jammed head must not stay powered ───────────────────────────
void test_jam_in_index_mode_cuts_power() {
  Outcome o = isolated([] {
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("i30,500\n");
    r.spin(5.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(600.0);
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
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("v0.5\n");
    r.spin(10.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(600.0);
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
    setup();
    Run r;
    r.heartbeat_s = 0.5;
    send("r\n");
    r.spin(10.0);
    sim::world().jammed = true;
    double before = sim::world().powered_s;
    r.spin(600.0);
    Outcome out = r.outcome();
    out.powered_s -= before;
    return out;
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

// ── Blocker 3: a silent host must not leave the head spinning ────────────────
void test_silent_host_stops_the_head() {
  Outcome o = isolated([] {
    setup();
    Run r;  // no heartbeat: the Pi is gone
    send("r\n");
    r.spin(3600.0);
    return r.outcome();
  });
  note_powered(o);
  TEST_ASSERT_FALSE(o.powered);
  TEST_ASSERT_LESS_THAN_DOUBLE(10.0, o.powered_s);
}

void test_link_watchdog_can_be_disabled_for_bench_use() {
  Outcome o = isolated([] {
    setup();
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
  RUN_TEST(test_silent_host_stops_the_head);                   \
  RUN_TEST(test_link_watchdog_can_be_disabled_for_bench_use)
