// Lumirion VLP-16 head controller (Teensy 4.0 + SimpleFOC + AS5600)
//
// Spins or indexes the rotating head that carries a Velodyne VLP-16, streams
// timestamped head angles, and hardware-triggers a global-shutter camera
// (InnoMaker CAM-IMX296 XTR input) at chosen head angles.
//
// Motor variants (see platformio.ini):
//   teensy40        DFRobot 4015 gimbal motor, direct drive, 11 pole pairs, closed loop
//   teensy40_belt5  7-pole-pair motor, 12T:60T belt (5:1), open loop
//                   (as in tthom289/vlp16-spin-controller, MIT)
//
// Output frames (USB serial and Serial1 @ 230400), "$...*HH\n" XOR checksum:
//   $E,<t_us>,<angle_deg>,<rpm>
//   $T,<seq>,<t_start_us>,<exposure_us>,<angle_start_deg>,<angle_mid_deg>,<flags>
// Lines starting with '#' are human-readable status.
//
// Commands (newline-terminated; legacy single characters still work):
//   x  stop               r  slow scan (HEAD_SCAN_RPM)   m|s  fast spin (HEAD_FAST_RPM)
//   +/-  nudge 0.5 rpm    v<rpm>  continuous speed       i<step_deg>[,<dwell_ms>] index
//   t<spacing_deg>[,<phase_deg>]  trigger every N degrees (t0 = off)
//   e<us>  exposure       k<ms>  keepalive trigger when idle (k0 = off)
//   p<0|1>  trigger polarity (1 = pin HIGH during exposure, MOSFET shunt wiring)
//   f  fire once          z  zero angle here    h<hz>  encoder rate    ?  config
//   w  host heartbeat     w<ms>  link timeout (w0 = off, for a serial monitor)
//
// Safety: the motor is disabled when the head does not follow its command
// ("STALL", see the stall timeouts below), when no command line arrives for
// the link timeout while it is moving ("LINK"), and it never starts after a
// failed FOC alignment.

#include <Arduino.h>
#include <stdarg.h>
#include <SimpleFOC.h>

#include "head_logic.h"

#ifndef HEAD_POLE_PAIRS
#define HEAD_POLE_PAIRS 11
#endif
#ifndef HEAD_GEAR_RATIO
#define HEAD_GEAR_RATIO 1.0
#endif
#ifndef HEAD_OPEN_LOOP
#define HEAD_OPEN_LOOP 0
#endif
#ifndef HEAD_SUPPLY_V
#define HEAD_SUPPLY_V 12.0f
#endif
#ifndef HEAD_VOLTAGE_LIMIT
#define HEAD_VOLTAGE_LIMIT 8.0f
#endif
#ifndef HEAD_SCAN_RPM
#define HEAD_SCAN_RPM 2.0
#endif
#ifndef HEAD_FAST_RPM
#define HEAD_FAST_RPM 10.0
#endif
#ifndef HEAD_MAX_RPM
#define HEAD_MAX_RPM 30.0
#endif
#ifndef HEAD_ACCEL_RPM_S
#define HEAD_ACCEL_RPM_S 2.0
#endif
// A head that stops following its command is stopped after
// HEAD_STALL_TIMEOUT_MS. The closed-loop controller raises its voltage
// slowly, so a head that has not got going yet (breaking away from rest) or
// is creeping the last fraction of a degree into an index position gets
// HEAD_STALL_SLOW_TIMEOUT_MS instead.
#ifndef HEAD_STALL_TIMEOUT_MS
#define HEAD_STALL_TIMEOUT_MS 3000
#endif
#ifndef HEAD_STALL_SLOW_TIMEOUT_MS
#define HEAD_STALL_SLOW_TIMEOUT_MS 30000
#endif
#ifndef HEAD_LINK_TIMEOUT_MS
#define HEAD_LINK_TIMEOUT_MS 3000
#endif
#ifndef HEAD_TRIGGER_PIN
#define HEAD_TRIGGER_PIN 9
#endif
#ifndef HEAD_TRIGGER_ACTIVE_HIGH
#define HEAD_TRIGGER_ACTIVE_HIGH 1
#endif
#ifndef HEAD_DIRECTION
#define HEAD_DIRECTION 1  // flip to -1 if positive rpm spins the head clockwise from above
#endif

// ── Hardware ──────────────────────────────────────────────────────────────────
BLDCMotor motor = BLDCMotor(HEAD_POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(2, 3, 4, 5);
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
IntervalTimer pulse_timer;

constexpr double GEAR = HEAD_GEAR_RATIO;
constexpr double RPM_TO_RADS = 2.0 * PI / 60.0;
constexpr uint32_t IMX296_EXPOSURE_OFFSET_US = 14;  // exposure = low pulse + 14.26 us

// ── State ─────────────────────────────────────────────────────────────────────
enum class Mode : uint8_t { Stopped, Continuous, Index };
enum class IndexPhase : uint8_t { Move, Settle, Dwell };

Mode mode = Mode::Stopped;
head::Unwrapper unwrap(GEAR);
head::Clock64 clock64;
head::TriggerScheduler sched;
head::Slew speed(HEAD_ACCEL_RPM_S);
head::LineReader reader;

double angle_deg = 0.0;     // platform, continuous, zeroed
double rate_dps = 0.0;      // platform deg/s, filtered
uint64_t angle_t_us = 0;    // time of the angle sample

uint32_t exposure_us = 2000;
uint32_t keepalive_ms = 0;
uint32_t encoder_period_us = 5000;
bool trig_active_high = HEAD_TRIGGER_ACTIVE_HIGH;
volatile bool pulse_busy = false;
uint32_t trig_seq = 0;
uint64_t last_trigger_us = 0;

double index_step_deg = 0.0;
uint32_t index_dwell_ms = 1000;
IndexPhase index_phase = IndexPhase::Move;
double index_target_shaft = 0.0;  // motor shaft rad
uint64_t index_phase_t = 0;
bool index_fired = false;

bool index_stepped = false;        // a step has been commanded since indexing started
double index_step_from_deg = 0.0;  // encoder angle when the current step was commanded

constexpr double ELECTRICAL_TURN_DEG = 360.0 / (HEAD_POLE_PAIRS * HEAD_GEAR_RATIO);
constexpr double INDEX_SETTLE_TOL_DEG = HEAD_OPEN_LOOP ? 0.5 : 0.15;
// Open loop: a rotor that lost sync is off by whole electrical turns, while a
// loaded one lags the field by less than a quarter turn.
constexpr double INDEX_SYNC_TOL_DEG = ELECTRICAL_TURN_DEG / 4.0;
// Closed loop: an index step that is this far from its target has not happened.
constexpr double INDEX_FAR_TOL_DEG = 2.0;
// Open loop: a rotor that is dragged along by the field and snaps back repeats
// itself every electrical turn, so its net travel over one turn is zero.
constexpr double TRAVEL_CHUNK_DEG = HEAD_OPEN_LOOP ? ELECTRICAL_TURN_DEG : 2.0;

bool foc_ok = false;
bool stall_latched = false;  // set by a STALL, cleared only by the stop command
head::TravelCheck travel(TRAVEL_CHUNK_DEG);
head::FaultTimer stall((uint64_t)HEAD_STALL_TIMEOUT_MS * 1000);
head::FaultTimer slow_stall((uint64_t)HEAD_STALL_SLOW_TIMEOUT_MS * 1000);
head::LinkWatchdog host_link(HEAD_LINK_TIMEOUT_MS);
uint64_t last_serial_rx_us = 0;

// ── Output ────────────────────────────────────────────────────────────────────
void emit(const char* buf, int len) {
  if (len <= 0) return;
  Serial.write(buf, len);
  Serial1.write(buf, len);
}

void status(const char* fmt, ...) {
  char buf[160];
  buf[0] = '#';
  buf[1] = ' ';
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf + 2, sizeof(buf) - 3, fmt, ap);
  va_end(ap);
  size_t n = strlen(buf);
  buf[n++] = '\n';
  Serial.write(buf, n);
}

// ── Trigger output ────────────────────────────────────────────────────────────
inline void trig_write(bool active) {
  digitalWriteFast(HEAD_TRIGGER_PIN, active == trig_active_high ? HIGH : LOW);
}

void end_pulse() {
  trig_write(false);
  pulse_timer.end();
  pulse_busy = false;
}

// Starts an exposure now and reports it. `flags` as in head::trigger_frame.
void fire_trigger(int flags) {
  if (pulse_busy) return;
  uint32_t width = exposure_us > IMX296_EXPOSURE_OFFSET_US + 10
                       ? exposure_us - IMX296_EXPOSURE_OFFSET_US
                       : 10;
  noInterrupts();
  uint64_t t0 = clock64.extend(micros());
  trig_write(true);
  pulse_busy = true;
  interrupts();
  pulse_timer.begin(end_pulse, width);

  double dt = (double)(int64_t)(t0 - angle_t_us) * 1e-6;
  double a0 = angle_deg + rate_dps * dt;
  double amid = a0 + rate_dps * exposure_us * 0.5e-6;
  char out[160];
  emit(out, head::trigger_frame(trig_seq++, t0, exposure_us, a0, amid, flags, out, sizeof(out)));
  last_trigger_us = t0;
  sched.note_fired(t0);
}

void configure_scheduler(double spacing, double phase) {
  uint32_t min_interval = exposure_us + 20000;  // IMX296 needs a frame time between triggers
  sched.configure(spacing, phase, min_interval);
}

// ── Motor control ─────────────────────────────────────────────────────────────
double measured_rpm() { return rate_dps / 6.0; }

void set_controller_velocity() {
#if HEAD_OPEN_LOOP
  motor.controller = MotionControlType::velocity_openloop;
#else
  motor.controller = MotionControlType::velocity;
#endif
}

void set_controller_angle() {
#if HEAD_OPEN_LOOP
  motor.controller = MotionControlType::angle_openloop;
#else
  motor.controller = MotionControlType::angle;
#endif
}

void stop_motor() {
  mode = Mode::Stopped;
  speed.force(0.0);
  set_controller_velocity();
  motor.target = 0;
  motor.disable();
  stall.reset();
  slow_stall.reset();
  status("STOPPED");
}

bool motion_refused() {
  if (!foc_ok) {
    status("ERR FOC alignment failed, motor stays off (check encoder and motor wiring, reboot)");
    return true;
  }
  if (stall_latched) {
    status("ERR stalled, motor stays off until x (free the head first)");
    return true;
  }
  return false;
}

void start_continuous(double rpm) {
  if (motion_refused()) return;
  rpm = constrain(rpm, -HEAD_MAX_RPM, HEAD_MAX_RPM);
  if (mode != Mode::Continuous) {
    speed.force(0.0);
    travel.reset(angle_deg);
    set_controller_velocity();
    motor.enable();
  }
  mode = Mode::Continuous;
  speed.set_target(rpm);
  status("CONTINUOUS target %.2f rpm (%.1f deg/s)", rpm, rpm * 6.0);
}

void start_index(double step_deg, uint32_t dwell_ms) {
  if (motion_refused()) return;
  // Repeating the running command changes nothing, so a host that keeps
  // resending it does not keep restarting the stall timers.
  if (mode == Mode::Index && step_deg == index_step_deg && dwell_ms == index_dwell_ms) return;
  index_step_deg = step_deg;
  index_dwell_ms = dwell_ms;
  set_controller_angle();
  motor.enable();
  mode = Mode::Index;
  index_target_shaft = motor.shaft_angle;
  index_stepped = false;
  index_phase = IndexPhase::Dwell;  // start by dwelling at the current angle
  index_phase_t = clock64.extend(micros());
  index_fired = false;
  status("INDEX step %.2f deg dwell %lu ms", step_deg, (unsigned long)dwell_ms);
}

void update_index(uint64_t now) {
  double settle_tol = INDEX_SETTLE_TOL_DEG * GEAR * DEG_TO_RAD;
  double err = motor.shaft_angle - index_target_shaft;
  double ms_in_phase = (double)(now - index_phase_t) * 1e-3;
  switch (index_phase) {
    case IndexPhase::Move:
      if (fabs(err) < settle_tol) {
        index_phase = IndexPhase::Settle;
        index_phase_t = now;
      }
      break;
    case IndexPhase::Settle:
      if (fabs(err) >= settle_tol || fabs(rate_dps) > 0.5) {
        index_phase_t = now;  // not still yet
      } else if (ms_in_phase > 150) {
        index_phase = IndexPhase::Dwell;
        index_phase_t = now;
        index_fired = false;
      }
      break;
    case IndexPhase::Dwell:
      if (!index_fired) {
        fire_trigger(1);
        index_fired = true;
      }
      if (ms_in_phase >= index_dwell_ms) {
        index_target_shaft += HEAD_DIRECTION * index_step_deg * GEAR * DEG_TO_RAD;
        index_step_from_deg = angle_deg;
        index_stepped = true;
        index_phase = IndexPhase::Move;
        index_phase_t = now;
      }
      break;
  }
  motor.target = index_target_shaft;
}

// How far the head is from where indexing has sent it, in platform degrees.
// Open loop: motor.shaft_angle is the commanded field there, so the encoder is
// asked whether the last step arrived (nothing is commanded before the first).
double index_error_deg() {
#if HEAD_OPEN_LOOP
  if (!index_stepped) return 0.0;
  return fabs(fabs(angle_deg - index_step_from_deg) - index_step_deg);
#else
  return fabs(motor.shaft_angle - index_target_shaft) * RAD_TO_DEG / GEAR;
#endif
}

// ── Commands ──────────────────────────────────────────────────────────────────
void print_config() {
  status("CFG pole_pairs=%d gear=%.3f open_loop=%d trig_pin=%d active_high=%d", HEAD_POLE_PAIRS,
         GEAR, HEAD_OPEN_LOOP, HEAD_TRIGGER_PIN, trig_active_high ? 1 : 0);
  status("CFG spacing=%.3f phase=%.3f exposure_us=%lu min_interval_us=%lu keepalive_ms=%lu",
         sched.spacing(), sched.phase(), (unsigned long)exposure_us,
         (unsigned long)sched.min_interval_us(), (unsigned long)keepalive_ms);
  status("CFG encoder_hz=%.1f scan_rpm=%.2f fast_rpm=%.2f skipped=%lu", 1e6 / encoder_period_us,
         HEAD_SCAN_RPM, HEAD_FAST_RPM, (unsigned long)sched.total_skipped());
  status("CFG foc_ok=%d stall_timeout_ms=%d stall_slow_timeout_ms=%d link_timeout_ms=%lu",
         foc_ok ? 1 : 0, HEAD_STALL_TIMEOUT_MS, HEAD_STALL_SLOW_TIMEOUT_MS,
         (unsigned long)host_link.timeout_ms());
}

void handle(const char* line) {
  head::Command c = head::parse_command(line);
  switch (c.cmd) {
    case head::Cmd::None: break;
    case head::Cmd::Stop:
      stall_latched = false;
      stop_motor();
      break;
    case head::Cmd::Scan: start_continuous(HEAD_SCAN_RPM); break;
    case head::Cmd::Fast: start_continuous(HEAD_FAST_RPM); break;
    case head::Cmd::Nudge:
      if (mode == Mode::Continuous) start_continuous(speed.target() + 0.5 * c.a);
      break;
    case head::Cmd::Velocity:
      if (c.a == 0.0) stop_motor();
      else start_continuous(c.a);
      break;
    case head::Cmd::Index:
      if (c.a <= 0.0 || c.a > 180.0) status("ERR index step must be in (0,180]");
      else start_index(c.a, c.nargs > 1 ? (uint32_t)max(0.0, c.b) : 1000);
      break;
    case head::Cmd::Trigger:
      if (c.a < 0.0) status("ERR spacing must be >= 0");
      else {
        configure_scheduler(c.a, c.nargs > 1 ? c.b : 0.0);
        status("TRIGGER spacing %.3f deg phase %.3f deg", c.a, sched.phase());
      }
      break;
    case head::Cmd::Exposure:
      if (c.a < 20 || c.a > 500000) status("ERR exposure must be 20..500000 us");
      else {
        exposure_us = (uint32_t)c.a;
        configure_scheduler(sched.spacing(), sched.phase());
        status("EXPOSURE %lu us", (unsigned long)exposure_us);
      }
      break;
    case head::Cmd::Keepalive:
      keepalive_ms = (uint32_t)max(0.0, c.a);
      status("KEEPALIVE %lu ms", (unsigned long)keepalive_ms);
      break;
    case head::Cmd::Polarity:
      trig_active_high = c.a != 0.0;
      trig_write(false);
      status("POLARITY active_%s", trig_active_high ? "high" : "low");
      break;
    case head::Cmd::Fire: fire_trigger(3); break;
    case head::Cmd::Zero:
      index_step_from_deg -= angle_deg;
      unwrap.zero();
      angle_deg = 0.0;
      travel.reset(angle_deg);
      configure_scheduler(sched.spacing(), sched.phase());
      status("ZERO");
      break;
    case head::Cmd::Rate:
      if (c.a < 1 || c.a > 1000) status("ERR rate must be 1..1000 Hz");
      else encoder_period_us = (uint32_t)(1e6 / c.a);
      break;
    case head::Cmd::Link:
      if (c.nargs == 0) break;
      if (c.a < 0.0) status("ERR link timeout must be >= 0 ms");
      else {
        host_link.set_timeout_ms((uint32_t)c.a);
        status("LINK timeout %lu ms", (unsigned long)host_link.timeout_ms());
      }
      break;
    case head::Cmd::Query: print_config(); break;
    case head::Cmd::Invalid: status("ERR bad command '%s'", line); break;
  }
}

void poll_serial(uint64_t now) {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    last_serial_rx_us = now;
    if (reader.feed(ch)) {
      host_link.heard(now);
      handle(reader.line());
    }
  }
  if (reader.idle_partial() && now - last_serial_rx_us > 300000 && reader.flush_legacy()) {
    host_link.heard(now);
    handle(reader.line());
  }
}

// ── Setup / loop ──────────────────────────────────────────────────────────────
void setup() {
  pinMode(HEAD_TRIGGER_PIN, OUTPUT);
  trig_write(false);

  Serial.begin(115200);
  Serial1.begin(230400);
  while (!Serial && millis() < 3000) {
  }
  status("Lumirion VLP-16 head controller");

  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeout(1000);
  sensor.init();
  if (sensor.getSensorAngle() == 0.0f) status("WARNING encoder may not be responding");

  driver.voltage_power_supply = HEAD_SUPPLY_V;
  driver.pwm_frequency = 25000;
  driver.init();
  motor.linkDriver(&driver);
  motor.voltage_limit = HEAD_VOLTAGE_LIMIT;
  motor.velocity_limit = (float)(HEAD_MAX_RPM * GEAR * RPM_TO_RADS);
#ifdef HEAD_PHASE_RESISTANCE
  motor.phase_resistance = HEAD_PHASE_RESISTANCE;
#endif

#if HEAD_OPEN_LOOP
  // Open loop: the sensor only measures; it is not linked to the motor.
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
  foc_ok = motor.initFOC() == 1;
#else
  motor.linkSensor(&sensor);
  motor.voltage_sensor_align = 4.0f;
  motor.controller = MotionControlType::velocity;
  motor.PID_velocity.P = 0.3f;
  motor.PID_velocity.I = 3.0f;
  motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.output_ramp = 500.0f;
  motor.PID_velocity.limit = HEAD_VOLTAGE_LIMIT;
  motor.LPF_velocity.Tf = 0.05f;
  motor.P_angle.P = 8.0f;
  motor.init();
  status("FOC alignment (head will twitch)");
  foc_ok = motor.initFOC() == 1;
#endif
  motor.disable();
  if (!foc_ok) status("ERR FOC alignment failed, motion commands are refused");

#if HEAD_OPEN_LOOP
  sensor.update();
#endif
  unwrap.reset(sensor.getMechanicalAngle() * RAD_TO_DEG);
  angle_t_us = clock64.extend(micros());
  configure_scheduler(0.0, 0.0);
  print_config();
  status("READY");
}

void loop() {
#if HEAD_OPEN_LOOP
  sensor.update();
#endif
  motor.loopFOC();
  uint64_t now = clock64.extend(micros());

  // Angle and rate from the encoder (same source for $E and $T frames).
  double prev_angle = angle_deg;
  uint64_t prev_t = angle_t_us;
  angle_deg = HEAD_DIRECTION * unwrap.update(sensor.getMechanicalAngle() * RAD_TO_DEG);
  angle_t_us = now;
  double dt = (double)(now - prev_t) * 1e-6;
  if (dt > 0) {
    double inst = (angle_deg - prev_angle) / dt;
    double alpha = dt / (0.03 + dt);
    rate_dps += alpha * (inst - rate_dps);
  }

  // Motion.
  static uint64_t last_ctrl = now;
  double ctrl_dt = (double)(now - last_ctrl) * 1e-6;
  last_ctrl = now;
  bool off_command = false;   // not following at all
  bool slow_command = false;  // not there yet, may still be on its way
  if (mode == Mode::Continuous) {
    double rpm = speed.step(ctrl_dt);
    motor.target = (float)(HEAD_DIRECTION * rpm * GEAR * RPM_TO_RADS);
    slow_command = travel.lagging(rpm * 6.0 * ctrl_dt, angle_deg);
    off_command = slow_command && (HEAD_OPEN_LOOP || travel.followed());
  } else if (mode == Mode::Index) {
    update_index(now);
    double error_deg = index_error_deg();
#if HEAD_OPEN_LOOP
    off_command = slow_command = error_deg > INDEX_SYNC_TOL_DEG;
#else
    off_command = error_deg > INDEX_FAR_TOL_DEG;
    slow_command = error_deg >= INDEX_SETTLE_TOL_DEG;
#endif
  }
  if (mode != Mode::Stopped) {
    bool stalled = stall.update(off_command, now);
    stalled = slow_stall.update(slow_command, now) || stalled;
    if (stalled) {
      stop_motor();
      stall_latched = true;
      status("STALL head not following its command, motor disabled until x");
    } else if (host_link.lost(now)) {
      stop_motor();
      status("LINK no command for %lu ms, motor disabled (w0 turns this off)",
             (unsigned long)host_link.timeout_ms());
    }
  }
  motor.move();

  // Angle-crossing triggers (continuous mode; index mode fires when settled).
  if (mode != Mode::Index) {
    head::TriggerScheduler::Result r = sched.update(angle_deg, now);
    if (r.fire) fire_trigger(0);
  }
  if (keepalive_ms && !pulse_busy && now - last_trigger_us > (uint64_t)keepalive_ms * 1000) {
    fire_trigger(2);
  }

  // Encoder frames.
  static uint64_t next_enc = now;
  if ((int64_t)(now - next_enc) >= 0) {
    char out[96];
    emit(out, head::encoder_frame(now, angle_deg, measured_rpm(), out, sizeof(out)));
    next_enc += encoder_period_us;
    if ((int64_t)(now - next_enc) > (int64_t)encoder_period_us) next_enc = now + encoder_period_us;
  }

  // Human-readable status at 1 Hz.
  static uint64_t next_status = now;
  if ((int64_t)(now - next_status) >= 0) {
    const char* m = mode == Mode::Stopped ? "STOP" : mode == Mode::Continuous ? "CONT" : "INDEX";
    status("%s angle %.2f deg rate %.2f deg/s target %.2f rpm Vq %.2f trig %lu skipped %lu", m,
           angle_deg, rate_dps, speed.value(), motor.voltage.q, (unsigned long)trig_seq,
           (unsigned long)sched.total_skipped());
    next_status += 1000000;
  }

  poll_serial(now);
}
