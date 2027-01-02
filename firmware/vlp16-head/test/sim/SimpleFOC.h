// Stand-in for the parts of SimpleFOC 2.3 that src/main.cpp uses. The control
// laws follow BLDCMotor::move(): angle P -> velocity PI -> voltage in closed
// loop, and a commanded field at a fixed voltage in open loop.
#pragma once

#include "Arduino.h"

enum class MotionControlType { torque, velocity, angle, velocity_openloop, angle_openloop };
enum Direction { CW = 1, CCW = -1, UNKNOWN = 0 };

struct MagneticSensorI2CConfig_s {};
inline MagneticSensorI2CConfig_s AS5600_I2C;

class MagneticSensorI2C {
 public:
  explicit MagneticSensorI2C(MagneticSensorI2CConfig_s) {}
  void init() {}
  void update() {}
  float getAngle() { return (float)sim::world().sensor_angle(); }
  float getMechanicalAngle() {
    double a = fmod(sim::world().sensor_angle(), 2.0 * PI);
    return (float)(a < 0 ? a + 2.0 * PI : a);
  }
  float getSensorAngle() { return getMechanicalAngle(); }
  float getVelocity() { return (float)(sim::world().sensor_sign * sim::world().omega); }
};

class BLDCDriver3PWM {
 public:
  BLDCDriver3PWM(int, int, int, int) {}
  int init() { return 1; }
  float voltage_power_supply = 12.0f;
  long pwm_frequency = 25000;
};

struct PIDController {
  float P = 0, I = 0, D = 0, output_ramp = 0, limit = 0;
};
struct LowPassFilter {
  float Tf = 0;
};
struct DQVoltage_s {
  float q = 0, d = 0;
};

class BLDCMotor {
 public:
  explicit BLDCMotor(int) {}

  MotionControlType controller = MotionControlType::velocity;
  float target = 0;
  float voltage_limit = 12.0f;
  float velocity_limit = 20.0f;
  float phase_resistance = 0;
  float voltage_sensor_align = 3.0f;
  float shaft_angle = 0;
  float shaft_velocity = 0;
  DQVoltage_s voltage;
  PIDController PID_velocity;
  LowPassFilter LPF_velocity;
  PIDController P_angle;
  Direction sensor_direction = Direction::UNKNOWN;
  int8_t enabled = 0;

  void linkDriver(BLDCDriver3PWM*) {}
  void linkSensor(MagneticSensorI2C* s) { sensor_ = s; }
  void init() { last_us_ = sim::world().t_us; }

  // Closed loop: finds which way the encoder counts. Returns 0 on failure and
  // leaves the driver off, as the library does.
  int initFOC() {
    if (sensor_ && sim::world().foc_alignment_fails) {
      sim::world().foc_failed = true;
      disable();
      return 0;
    }
    if (sensor_) sensor_direction = sim::world().sensor_sign > 0 ? Direction::CW : Direction::CCW;
    return 1;
  }

  void enable() {
    enabled = 1;
    integral_ = 0;
    publish();
  }
  void disable() {
    enabled = 0;
    voltage.q = 0;
    publish();
  }
  void loopFOC() {}

  void move() {
    sim::World& w = sim::world();
    double dt = (double)(w.t_us - last_us_) * 1e-6;
    last_us_ = w.t_us;
    bool open = controller == MotionControlType::velocity_openloop ||
                controller == MotionControlType::angle_openloop;
    if (!open && sensor_) {
      shaft_angle = (float)(sensor_direction * sensor_->getAngle());
      shaft_velocity = (float)(sensor_direction * sensor_->getVelocity());
    }
    if (!enabled) return;
    switch (controller) {
      case MotionControlType::velocity_openloop:
        shaft_angle += target * (float)dt;
        voltage.q = voltage_limit;
        break;
      case MotionControlType::angle_openloop: {
        float step = velocity_limit * (float)dt;
        float d = target - shaft_angle;
        shaft_angle += d > step ? step : (d < -step ? -step : d);
        voltage.q = voltage_limit;
        break;
      }
      case MotionControlType::angle: {
        float sp = P_angle.P * (target - shaft_angle);
        velocity_pi(constrain(sp, -velocity_limit, velocity_limit), dt);
        break;
      }
      default: velocity_pi(target, dt); break;
    }
    publish();
  }

 private:
  void velocity_pi(float sp, double dt) {
    float err = sp - shaft_velocity;
    integral_ += PID_velocity.I * err * (float)dt;
    integral_ = constrain(integral_, -PID_velocity.limit, PID_velocity.limit);
    float out = PID_velocity.P * err + integral_;
    voltage.q = constrain(out, -voltage_limit, voltage_limit);
  }
  void publish() {
    sim::World& w = sim::world();
    w.driver_enabled = enabled;
    w.open_loop = controller == MotionControlType::velocity_openloop ||
                  controller == MotionControlType::angle_openloop;
    w.vq = voltage.q;
    w.field = shaft_angle;
  }

  MagneticSensorI2C* sensor_ = nullptr;
  uint64_t last_us_ = 0;
  float integral_ = 0;
};
