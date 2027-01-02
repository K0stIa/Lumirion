// The vlp16-head firmware (src/main.cpp with SimpleFOC) on a simulated motor,
// running in real time behind a pseudo-terminal, so the real host software can
// talk to it as it would to the Teensy over USB.
//
//   head_sim --link /tmp/ttyTeensy
//
// SIGUSR1 jams the head, SIGUSR2 frees it. Once a second it prints
//   STATE t=<s> powered=<0|1> head_deg=<true angle> jammed=<0|1>
// and it echoes the firmware's '#' status lines.
#include <fcntl.h>
#include <signal.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <string>

#include "main.cpp"
#include "simplefoc_sources.h"

static volatile sig_atomic_t jam_request = -1;
static void on_jam(int) { jam_request = 1; }
static void on_free(int) { jam_request = 0; }

static double wall_s() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char** argv) {
  const char* link_path = nullptr;
  for (int i = 1; i + 1 < argc; i++)
    if (!strcmp(argv[i], "--link")) link_path = argv[i + 1];

  int master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (master < 0 || grantpt(master) || unlockpt(master)) return perror("pty"), 1;
  const char* slave_name = ptsname(master);
  int slave = open(slave_name, O_RDWR | O_NOCTTY);  // held open so the master never sees EIO
  termios tio;
  tcgetattr(slave, &tio);
  cfmakeraw(&tio);
  tcsetattr(slave, TCSANOW, &tio);
  if (link_path) {
    unlink(link_path);
    if (symlink(slave_name, link_path)) return perror("symlink"), 1;
  }
  printf("PORT %s\n", link_path ? link_path : slave_name);
  setvbuf(stdout, nullptr, _IOLBF, 0);
  signal(SIGUSR1, on_jam);
  signal(SIGUSR2, on_free);

  sim::World& w = sim::world();
  w.pole_pairs = HEAD_POLE_PAIRS;
#if HEAD_OPEN_LOOP
  w.inertia = 6e-5;
#else
  w.friction = 0.01;
#endif
  setup();

  const uint64_t sim0 = w.t_us;
  const double wall0 = wall_s();
  uint64_t next_state = sim0;
  std::string status_line;
  for (;;) {
    if (jam_request >= 0) {
      w.jammed = jam_request == 1;
      jam_request = -1;
    }
    char buf[256];
    ssize_t n = read(master, buf, sizeof(buf));
    if (n > 0) w.host_to_device.append(buf, n);
    if (w.host_read_pos == w.host_to_device.size()) {
      w.host_to_device.clear();
      w.host_read_pos = 0;
    }

    loop();
    w.advance_us(250);

    for (size_t i = 0; i < w.device_to_host.size(); i++) {
      char ch = w.device_to_host[i];
      if (ch == '\n') {
        if (!status_line.empty() && status_line[0] == '#') printf("%s\n", status_line.c_str());
        status_line.clear();
      } else {
        status_line += ch;
      }
    }
    if (!w.device_to_host.empty()) {
      // A reader that is away loses data, as it would on a real USB port.
      (void)!write(master, w.device_to_host.data(), w.device_to_host.size());
      w.device_to_host.clear();
    }

    if (w.t_us >= next_state) {
      printf("STATE t=%.1f powered=%d head_deg=%.2f jammed=%d\n", (w.t_us - sim0) * 1e-6,
             w.driver_enabled ? 1 : 0, w.rotor * RAD_TO_DEG / GEAR, w.jammed ? 1 : 0);
      next_state += 500000;
    }
    double ahead = (w.t_us - sim0) * 1e-6 - (wall_s() - wall0);
    if (ahead > 0.002) usleep((useconds_t)(ahead * 1e6));
  }
}
