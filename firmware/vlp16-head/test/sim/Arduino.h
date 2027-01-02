// Minimal Arduino/Teensy surface used by src/main.cpp, backed by sim::World.
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>

#include "sim_world.h"

using std::max;
using std::min;

#define PI 3.14159265358979323846
#define DEG_TO_RAD (PI / 180.0)
#define RAD_TO_DEG (180.0 / PI)
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

inline uint32_t micros() { return (uint32_t)sim::world().t_us; }
inline uint32_t millis() { return (uint32_t)(sim::world().t_us / 1000); }
inline void pinMode(int, int) {}
inline void noInterrupts() {}
inline void interrupts() {}
inline void digitalWriteFast(int, int level) {
  sim::World& w = sim::world();
  bool high = level != LOW;
  if (high && !w.trigger_pin) w.trigger_pulses++;
  w.trigger_pin = high;
}

class UsbSerial {
 public:
  void begin(long) {}
  explicit operator bool() const { return true; }
  int available() {
    sim::World& w = sim::world();
    return (int)(w.host_to_device.size() - w.host_read_pos);
  }
  int read() {
    sim::World& w = sim::world();
    if (w.host_read_pos >= w.host_to_device.size()) return -1;
    return (unsigned char)w.host_to_device[w.host_read_pos++];
  }
  size_t write(const char* buf, size_t n) {
    sim::world().device_to_host.append(buf, n);
    return n;
  }
};

class UartSerial {
 public:
  void begin(long) {}
  size_t write(const char*, size_t n) { return n; }
};

class TwoWire {
 public:
  void begin() {}
  void setClock(long) {}
  void setTimeout(long) {}
};

class IntervalTimer {
 public:
  bool begin(void (*fn)(), uint32_t us) {
    sim::World& w = sim::world();
    w.timer_fn = fn;
    w.timer_due = w.t_us + us;
    return true;
  }
  void end() { sim::world().timer_fn = nullptr; }
};

inline UsbSerial Serial;
inline UartSerial Serial1;
inline TwoWire Wire;
