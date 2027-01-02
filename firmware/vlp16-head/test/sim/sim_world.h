// Host-side world for running src/main.cpp without a Teensy: simulated time,
// a one-axis rotor, the AS5600 reading of it and the USB serial link.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string>

namespace sim {

struct World {
  uint64_t t_us = 1000;

  // Rotor, in the direction the motor calls positive (motor shaft, rad).
  double rotor = 0.0;
  double omega = 0.0;
  bool jammed = false;

  // Encoder mounting: -1 when it counts against the motor's positive direction.
  int sensor_sign = 1;
  double sensor_offset = 0.0;
  bool foc_alignment_fails = false;
  bool foc_failed = false;  // alignment failed: the driver cannot make useful torque

  // What the driver applies, written by the motor stub.
  bool driver_enabled = false;
  bool open_loop = false;
  double vq = 0.0;     // closed loop: torque-producing voltage
  double field = 0.0;  // open loop: commanded field angle, rad

  // Bookkeeping for assertions.
  double powered_s = 0.0;  // time with the driver enabled
  uint32_t trigger_pulses = 0;
  bool trigger_pin = false;

  std::string host_to_device;
  size_t host_read_pos = 0;
  std::string device_to_host;

  void (*timer_fn)() = nullptr;
  uint64_t timer_due = 0;

  double sensor_angle() const { return sensor_sign * rotor + sensor_offset; }

  void advance(double dt) {
    const double kv = 5.0;    // rad/s per volt, no load
    const double tau = 0.05;  // mechanical time constant, s
    if (jammed || (foc_failed && !open_loop)) {
      omega = 0.0;
    } else if (!driver_enabled) {
      omega -= omega * dt / tau;
    } else if (open_loop) {
      double next = rotor + (field - rotor) * (dt / (0.01 + dt));
      omega = (next - rotor) / dt;
    } else {
      omega += (kv * vq - omega) * dt / tau;
    }
    rotor += omega * dt;
    if (driver_enabled) powered_s += dt;
    t_us += (uint64_t)llround(dt * 1e6);
    if (timer_fn && t_us >= timer_due) timer_fn();
  }
};

inline World& world() {
  static World w;
  return w;
}

}  // namespace sim
