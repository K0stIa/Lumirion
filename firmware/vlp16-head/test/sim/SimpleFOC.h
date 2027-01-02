// The real SimpleFOC motor, sensor base and controllers, with only the two
// hardware ends replaced: the AS5600 reads sim::World and the 3-PWM driver
// writes its phase voltages there.
#pragma once

#include "Arduino.h"
#include "BLDCMotor.h"

struct MagneticSensorI2CConfig_s {};
inline MagneticSensorI2CConfig_s AS5600_I2C;

class MagneticSensorI2C : public Sensor {
 public:
  explicit MagneticSensorI2C(MagneticSensorI2CConfig_s) {}
  void init() override { Sensor::init(); }
  float getSensorAngle() override { return (float)sim::world().sensor_angle(); }
};

class BLDCDriver3PWM : public BLDCDriver {
 public:
  BLDCDriver3PWM(int, int, int, int) {
    voltage_power_supply = 12.0f;
    voltage_limit = 12.0f;
  }
  int init() override {
    if (voltage_limit > voltage_power_supply) voltage_limit = voltage_power_supply;
    initialized = true;
    return 1;
  }
  void enable() override {
    sim::world().driver_enabled = true;
    setPwm(0, 0, 0);
  }
  void disable() override {
    setPwm(0, 0, 0);
    sim::world().driver_enabled = false;
  }
  void setPwm(float a, float b, float c) override {
    sim::World& w = sim::world();
    w.ua = a;
    w.ub = b;
    w.uc = c;
  }
  void setPhaseState(PhaseState, PhaseState, PhaseState) override {}
};
