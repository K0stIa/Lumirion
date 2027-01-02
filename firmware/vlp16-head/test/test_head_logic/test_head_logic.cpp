#include <unity.h>

#include "head_logic.h"

using namespace head;

void setUp() {}
void tearDown() {}

static int count_fires(TriggerScheduler& s, double a0, double a1, double step, uint64_t& t,
                       uint64_t dt_us, double* last_angle = nullptr) {
  int fires = 0;
  int n = (int)fabs((a1 - a0) / step);
  double dir = a1 > a0 ? 1 : -1;
  for (int i = 0; i <= n; i++) {
    TriggerScheduler::Result r = s.update(a0 + dir * step * i, t);
    t += dt_us;
    if (r.fire) {
      fires++;
      if (last_angle) *last_angle = r.angle;
    }
  }
  return fires;
}

void test_fires_every_spacing() {
  TriggerScheduler s;
  s.configure(30.0, 0.0, 0);
  uint64_t t = 0;
  double last = 0;
  int fires = count_fires(s, 1.0, 361.0, 0.05, t, 1000, &last);
  TEST_ASSERT_EQUAL(12, fires);
  TEST_ASSERT_EQUAL_DOUBLE(360.0, last);
}

void test_phase_and_reverse() {
  TriggerScheduler s;
  s.configure(30.0, 15.0, 0);
  uint64_t t = 0;
  double last = 0;
  TEST_ASSERT_EQUAL(3, count_fires(s, 0.0, 100.0, 0.1, t, 1000, &last));  // 15, 45, 75
  TEST_ASSERT_EQUAL_DOUBLE(75.0, last);
  // Turning back does not refire 75 (just fired) but does fire 45.
  TEST_ASSERT_EQUAL(1, count_fires(s, 100.0, 40.0, 0.1, t, 1000, &last));
  TEST_ASSERT_EQUAL_DOUBLE(45.0, last);
}

void test_jitter_does_not_refire() {
  TriggerScheduler s;
  s.configure(10.0, 0.0, 0);
  uint64_t t = 0;
  s.update(9.0, t);
  int fires = 0;
  for (int i = 0; i < 50; i++) {
    t += 1000;
    fires += s.update(i % 2 ? 9.99 : 10.01, t).fire;
  }
  TEST_ASSERT_EQUAL(1, fires);
}

void test_min_interval_skips() {
  TriggerScheduler s;
  s.configure(1.0, 0.0, 20000);
  uint64_t t = 0;
  // 1 deg every 5 ms: only every 4th boundary can fire.
  int fires = count_fires(s, 0.5, 40.5, 1.0, t, 5000);
  TEST_ASSERT_EQUAL(10, fires);
  TEST_ASSERT_EQUAL_UINT32(30, s.total_skipped());
}

void test_multi_boundary_jump() {
  TriggerScheduler s;
  s.configure(5.0, 0.0, 0);
  s.update(1.0, 0);
  TriggerScheduler::Result r = s.update(17.0, 1000);
  TEST_ASSERT_TRUE(r.fire);
  TEST_ASSERT_EQUAL_DOUBLE(15.0, r.angle);
  TEST_ASSERT_EQUAL_UINT32(2, r.skipped);
}

void test_disabled() {
  TriggerScheduler s;
  s.configure(0.0, 0.0, 0);
  uint64_t t = 0;
  TEST_ASSERT_EQUAL(0, count_fires(s, 0.0, 720.0, 0.5, t, 1000));
}

void test_unwrapper_gear() {
  Unwrapper u(5.0);
  u.reset(350.0);
  double a = 0;
  for (int i = 0; i <= 1800; i++) a = u.update(fmod(350.0 + i, 360.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, (350.0 + 1800.0) / 5.0, a);  // 1800 motor deg = 360 head deg
  for (int i = 0; i <= 900; i++) a = u.update(Unwrapper::wrap360(350.0 + 1800 - i));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, (350.0 + 900.0) / 5.0, a);
  u.zero();
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, u.update(Unwrapper::wrap360(350.0 + 900)));
}

void test_clock64_wrap() {
  Clock64 c;
  TEST_ASSERT_EQUAL_UINT64(4294967000ULL, c.extend(4294967000UL));
  TEST_ASSERT_EQUAL_UINT64(4294967296ULL + 100, c.extend(100));
}

void test_slew() {
  Slew s(2.0);
  s.set_target(3.0);
  for (int i = 0; i < 10; i++) s.step(0.1);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 2.0, s.value());
  for (int i = 0; i < 10; i++) s.step(0.1);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 3.0, s.value());
}

void test_parse_commands() {
  TEST_ASSERT_TRUE(parse_command("x").cmd == Cmd::Stop);
  TEST_ASSERT_TRUE(parse_command("s").cmd == Cmd::Fast);
  Command c = parse_command("-");
  TEST_ASSERT_TRUE(c.cmd == Cmd::Nudge);
  TEST_ASSERT_EQUAL_DOUBLE(-1.0, c.a);
  c = parse_command("v-2.5");
  TEST_ASSERT_TRUE(c.cmd == Cmd::Velocity);
  TEST_ASSERT_EQUAL_DOUBLE(-2.5, c.a);
  c = parse_command("t30,15");
  TEST_ASSERT_TRUE(c.cmd == Cmd::Trigger);
  TEST_ASSERT_EQUAL(2, c.nargs);
  TEST_ASSERT_EQUAL_DOUBLE(15.0, c.b);
  c = parse_command("i 10, 1500");
  TEST_ASSERT_TRUE(c.cmd == Cmd::Index);
  TEST_ASSERT_EQUAL_DOUBLE(1500.0, c.b);
  TEST_ASSERT_TRUE(parse_command("v").cmd == Cmd::Invalid);
  TEST_ASSERT_TRUE(parse_command("x1").cmd == Cmd::Invalid);
  TEST_ASSERT_TRUE(parse_command("t3a").cmd == Cmd::Invalid);
  TEST_ASSERT_TRUE(parse_command("q").cmd == Cmd::Invalid);
  TEST_ASSERT_TRUE(parse_command("").cmd == Cmd::None);
}

void test_line_reader() {
  LineReader r;
  const char* in = "t30\r\nm\n";
  int got = 0;
  for (const char* p = in; *p; p++) {
    if (r.feed(*p)) {
      got++;
      TEST_ASSERT_EQUAL_STRING(got == 1 ? "t30" : "m", r.line());
    }
  }
  TEST_ASSERT_EQUAL(2, got);
  r.feed('x');
  TEST_ASSERT_TRUE(r.flush_legacy());
  TEST_ASSERT_EQUAL_STRING("x", r.line());
  r.feed('t');
  TEST_ASSERT_FALSE(r.flush_legacy());
}

void test_frames() {
  char out[160];
  encoder_frame(12345678901234ULL, 12.5, 2.0, out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING_LEN("$E,12345678901234,12.5000,2.000*", out, 32);
  const char* payload = "E,12345678901234,12.5000,2.000";
  char hh[3];
  snprintf(hh, sizeof(hh), "%02X", nmea_checksum(payload, strlen(payload)));
  TEST_ASSERT_EQUAL_STRING_LEN(hh, out + 32, 2);
  TEST_ASSERT_EQUAL_CHAR('\n', out[34]);

  trigger_frame(7, 5000000ULL, 2000, 30.0, 30.012, 0, out, sizeof(out));
  TEST_ASSERT_EQUAL_STRING_LEN("$T,7,5000000,2000,30.0000,30.0120,0*", out, 36);
}

void test_travel_check_flags_a_head_that_does_not_move() {
  TravelCheck c;
  c.reset(10.0);
  // 0.5 rpm = 3 deg/s commanded, encoder stuck at 10 deg.
  bool lagging = false;
  for (int i = 0; i < 1000; i++) lagging = c.lagging(0.003, 10.0);
  TEST_ASSERT_TRUE(lagging);
}

void test_travel_check_accepts_a_head_that_follows() {
  TravelCheck c;
  c.reset(0.0);
  double angle = 0.0;
  for (int i = 0; i < 20000; i++) {
    angle -= 0.003;  // encoder counting backwards still follows
    TEST_ASSERT_FALSE(c.lagging(0.003, angle));
  }
}

void test_travel_check_recovers_after_a_brief_hold() {
  TravelCheck c;
  c.reset(0.0);
  double angle = 0.0;
  for (int i = 0; i < 2000; i++) c.lagging(0.003, angle);
  TEST_ASSERT_TRUE(c.lagging(0.003, angle));
  bool lagging = true;
  for (int i = 0; i < 2000; i++) {
    angle += 0.003;
    lagging = c.lagging(0.003, angle);
  }
  TEST_ASSERT_FALSE(lagging);
}

void test_travel_check_knows_when_the_head_got_going() {
  TravelCheck c;
  c.reset(0.0);
  TEST_ASSERT_FALSE(c.followed());
  for (int i = 0; i < 2000; i++) c.lagging(0.003, 0.0);  // commanded, not moving
  TEST_ASSERT_FALSE(c.followed());
  double angle = 0.0;
  for (int i = 0; i < 2000; i++) {
    angle += 0.003;
    c.lagging(0.003, angle);
  }
  TEST_ASSERT_TRUE(c.followed());
  c.reset(angle);
  TEST_ASSERT_FALSE(c.followed());
}

void test_fault_timer_needs_an_unbroken_fault() {
  FaultTimer f(3000000);
  TEST_ASSERT_FALSE(f.update(true, 0));
  TEST_ASSERT_FALSE(f.update(true, 2999999));
  TEST_ASSERT_FALSE(f.update(false, 3000000));
  TEST_ASSERT_FALSE(f.update(true, 3500000));
  TEST_ASSERT_TRUE(f.update(true, 6500000));
}

void test_link_watchdog() {
  LinkWatchdog w(3000);
  w.heard(1000000);
  TEST_ASSERT_FALSE(w.lost(4000000));
  TEST_ASSERT_TRUE(w.lost(4000001));
  w.heard(4000001);
  TEST_ASSERT_FALSE(w.lost(5000000));
  w.set_timeout_ms(0);
  TEST_ASSERT_FALSE(w.lost(999000000));
}

void test_parse_link_command() {
  TEST_ASSERT_TRUE(parse_command("w").cmd == Cmd::Link);
  TEST_ASSERT_EQUAL(0, parse_command("w").nargs);
  Command c = parse_command("w0");
  TEST_ASSERT_TRUE(c.cmd == Cmd::Link);
  TEST_ASSERT_EQUAL(1, c.nargs);
  TEST_ASSERT_EQUAL_DOUBLE(0.0, c.a);
  TEST_ASSERT_TRUE(parse_command("w1,2").cmd == Cmd::Invalid);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_fires_every_spacing);
  RUN_TEST(test_phase_and_reverse);
  RUN_TEST(test_jitter_does_not_refire);
  RUN_TEST(test_min_interval_skips);
  RUN_TEST(test_multi_boundary_jump);
  RUN_TEST(test_disabled);
  RUN_TEST(test_unwrapper_gear);
  RUN_TEST(test_clock64_wrap);
  RUN_TEST(test_slew);
  RUN_TEST(test_parse_commands);
  RUN_TEST(test_line_reader);
  RUN_TEST(test_frames);
  RUN_TEST(test_travel_check_flags_a_head_that_does_not_move);
  RUN_TEST(test_travel_check_accepts_a_head_that_follows);
  RUN_TEST(test_travel_check_recovers_after_a_brief_hold);
  RUN_TEST(test_travel_check_knows_when_the_head_got_going);
  RUN_TEST(test_fault_timer_needs_an_unbroken_fault);
  RUN_TEST(test_link_watchdog);
  RUN_TEST(test_parse_link_command);
  return UNITY_END();
}
