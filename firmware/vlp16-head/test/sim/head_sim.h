// Drives the real src/main.cpp against sim::World. Each scenario runs in a
// forked child so it starts from power-on, and reports what a person at the
// rig could observe: is the driver powered, where is the head, how many
// camera pulses were fired.
#pragma once

#include <sys/wait.h>
#include <unistd.h>
#include <unity.h>

#include "../../src/main.cpp"
#include "simplefoc_sources.h"

namespace simtest {

constexpr uint64_t LOOP_US = 250;
constexpr double DT = LOOP_US * 1e-6;

struct Outcome {
  bool powered = false;       // driver enabled at the end
  double powered_s = 0.0;     // total time the driver was enabled
  double head_deg = 0.0;      // true head angle travelled since power-on
  double max_excursion = 0.0; // largest |head angle| seen
  uint32_t pulses = 0;
};

inline double head_deg() { return sim::world().rotor * RAD_TO_DEG / GEAR; }

// Power-on: the rig as the build variant describes it, then the firmware's setup().
inline void boot() {
  sim::World& w = sim::world();
  w.pole_pairs = HEAD_POLE_PAIRS;
#if HEAD_OPEN_LOOP
  w.inertia = 6e-5;   // light enough for the open-loop field to carry it through a step
#else
  w.friction = 0.01;  // enough for the angle loop to come to rest between steps
#endif
  setup();
}

inline void send(const char* line) { sim::world().host_to_device += line; }

struct Run {
  double heartbeat_s = 0.0;  // host sends "w\n" this often; 0 = silent host
  double max_excursion = 0.0;
  double next_beat = 0.0;
  double elapsed = 0.0;

  void spin(double seconds) {
    long n = lround(seconds / DT);
    for (long i = 0; i < n; i++) {
      if (heartbeat_s > 0 && elapsed >= next_beat) {
        send("w\n");
        next_beat += heartbeat_s;
      }
      loop();
      sim::world().advance_us(LOOP_US);
      elapsed += DT;
      double a = fabs(head_deg());
      if (a > max_excursion) max_excursion = a;
    }
  }

  // Runs until the firmware has fired `pulses` camera pulses (or `max_s` passes).
  void spin_until_pulses(uint32_t pulses, double max_s) {
    for (double t = 0; t < max_s && sim::world().trigger_pulses < pulses; t += 0.001) spin(0.001);
  }

  Outcome outcome() const {
    Outcome o;
    o.powered = sim::world().driver_enabled;
    o.powered_s = sim::world().powered_s;
    o.head_deg = head_deg();
    o.max_excursion = max_excursion;
    o.pulses = sim::world().trigger_pulses;
    return o;
  }
};

// Runs `scenario` in a child process and returns its Outcome.
template <typename F>
Outcome isolated(F scenario) {
  int fd[2];
  TEST_ASSERT_EQUAL(0, pipe(fd));
  pid_t pid = fork();
  if (pid == 0) {
    Outcome o = scenario();
    ssize_t n = write(fd[1], &o, sizeof(o));
    _exit(n == (ssize_t)sizeof(o) ? 0 : 1);
  }
  close(fd[1]);
  Outcome o;
  ssize_t n = read(fd[0], &o, sizeof(o));
  close(fd[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  TEST_ASSERT_EQUAL_MESSAGE(sizeof(o), n, "scenario child died");
  TEST_ASSERT_EQUAL(0, status);
  return o;
}

}  // namespace simtest
