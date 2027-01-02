// Drives the real src/main.cpp against sim::World. Each scenario runs in a
// forked child so it starts from power-on, and reports what a person at the
// rig could observe: is the driver powered, where is the head, how many
// camera pulses were fired.
#pragma once

#include <sys/wait.h>
#include <unistd.h>
#include <unity.h>

#include "../../src/main.cpp"

namespace simtest {

constexpr double DT = 250e-6;

struct Outcome {
  bool powered = false;       // driver enabled at the end
  double powered_s = 0.0;     // total time the driver was enabled
  double head_deg = 0.0;      // true head angle travelled since power-on
  double max_excursion = 0.0; // largest |head angle| seen
  uint32_t pulses = 0;
};

inline double head_deg() { return sim::world().rotor * RAD_TO_DEG / GEAR; }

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
      sim::world().advance(DT);
      elapsed += DT;
      double a = fabs(head_deg());
      if (a > max_excursion) max_excursion = a;
    }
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
