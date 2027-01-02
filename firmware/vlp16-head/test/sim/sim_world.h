// Host-side world for running src/main.cpp and the real SimpleFOC library
// without a Teensy: simulated time, a three-phase motor on one axis, the
// 12-bit AS5600 reading of it and the USB serial link.
//
// The plant values are plausible, not measured: tests built on it show that
// the firmware logic reacts, not how the real head behaves.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string>

namespace sim {

struct World {
  uint64_t t_us = 1000;

  // Rotor (motor shaft, rad) and what loads it.
  double rotor = 0.0;
  double omega = 0.0;
  int pole_pairs = 11;
  double inertia = 5e-4;        // kg m^2 at the motor shaft
  double torque_const = 0.1;    // Nm/A, also the back-EMF constant
  double resistance = 7.2;      // ohm
  double friction = 0.005;      // Coulomb friction, Nm
  double viscous = 1e-4;        // Nm s/rad
  bool jammed = false;          // rigid stop
  bool snagged = false;         // springy stop (a cable), around snag_at
  double snag_at = 0.0;
  double snag_stiffness = 0.3;  // Nm/rad

  // Encoder mounting: -1 when it counts against the motor's positive direction.
  int sensor_sign = 1;
  double sensor_offset = 0.0;

  // Driver outputs, written by the driver stub.
  bool driver_enabled = false;
  double ua = 0.0, ub = 0.0, uc = 0.0;

  // Bookkeeping for assertions.
  double powered_s = 0.0;
  uint32_t trigger_pulses = 0;
  bool trigger_pin = false;

  std::string host_to_device;
  size_t host_read_pos = 0;
  std::string device_to_host;

  void (*timer_fn)() = nullptr;
  uint64_t timer_due = 0;

  void snag() {
    snagged = true;
    snag_at = rotor;
  }

  // AS5600: wrapped angle quantised to 4096 counts per turn.
  double sensor_angle() const {
    double a = fmod(sensor_sign * rotor + sensor_offset, 2.0 * M_PI);
    if (a < 0) a += 2.0 * M_PI;
    long count = (long)floor(a / (2.0 * M_PI) * 4096.0) & 4095;
    return count / 4096.0 * 2.0 * M_PI;
  }

  void step(double dt) {
    double torque = -viscous * omega;
    if (driver_enabled) {
      double electrical = pole_pairs * rotor;
      double alpha = (2.0 * ua - ub - uc) / 3.0;
      double beta = (ub - uc) / sqrt(3.0);
      double vq = -sin(electrical) * alpha + cos(electrical) * beta;
      torque += torque_const * (vq - torque_const * omega) / resistance;
      powered_s += dt;
    }
    if (snagged) torque -= snag_stiffness * (rotor - snag_at);
    if (jammed) {
      omega = 0.0;
      return;
    }
    if (omega == 0.0 && fabs(torque) <= friction) return;  // held by friction
    double dir = omega != 0.0 ? (omega > 0 ? 1.0 : -1.0) : (torque > 0 ? 1.0 : -1.0);
    double next = omega + (torque - dir * friction) / inertia * dt;
    if (omega != 0.0 && next * omega < 0) next = 0.0;  // friction stops, never reverses
    omega = next;
    rotor += omega * dt;
  }

  void advance_us(uint64_t us) {
    while (us > 0) {
      uint64_t h = us > 25 ? 25 : us;
      step(h * 1e-6);
      t_us += h;
      us -= h;
      if (timer_fn && t_us >= timer_due) timer_fn();
    }
  }
};

inline World& world() {
  static World w;
  return w;
}

}  // namespace sim
