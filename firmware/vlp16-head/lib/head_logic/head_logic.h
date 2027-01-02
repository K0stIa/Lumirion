// Platform-independent logic for the VLP-16 head controller.
// Header-only and free of Arduino APIs so it can be unit-tested natively
// (`pio test -e native`).
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace head {

// ── Angle unwrapping ─────────────────────────────────────────────────────────
// Turns a wrapped motor-shaft angle into a continuous platform angle.
// With a belt reduction the AS5600 sits on the motor, so the absolute platform
// angle is only known modulo 360/gear until zeroed against a mechanical mark.
class Unwrapper {
 public:
  explicit Unwrapper(double gear_ratio = 1.0) : gear_(gear_ratio) {}

  void reset(double motor_deg_wrapped) {
    last_ = wrap360(motor_deg_wrapped);
    revs_ = 0;
    zero_ = 0.0;
    primed_ = true;
  }

  // Returns platform degrees (continuous, minus the zero offset).
  double update(double motor_deg_wrapped) {
    double m = wrap360(motor_deg_wrapped);
    if (!primed_) reset(m);
    double d = m - last_;
    if (d > 180.0) revs_--;
    if (d < -180.0) revs_++;
    last_ = m;
    return raw() - zero_;
  }

  // Makes the current position read 0.
  void zero() { zero_ = raw(); }
  double raw() const { return (last_ + 360.0 * (double)revs_) / gear_; }
  double gear() const { return gear_; }

  static double wrap360(double a) {
    a = fmod(a, 360.0);
    return a < 0 ? a + 360.0 : a;
  }

 private:
  double gear_;
  double last_ = 0.0;
  long revs_ = 0;
  double zero_ = 0.0;
  bool primed_ = false;
};

// ── 32 -> 64 bit microsecond clock ───────────────────────────────────────────
class Clock64 {
 public:
  uint64_t extend(uint32_t now) {
    if (now < last_) high_ += (uint64_t)1 << 32;
    last_ = now;
    return high_ | now;
  }

 private:
  uint32_t last_ = 0;
  uint64_t high_ = 0;
};

// ── Angle-crossing trigger scheduler ─────────────────────────────────────────
// Fires once each time the platform angle crosses phase + k * spacing, in
// either direction. A boundary that was just fired is not fired again when the
// head jitters back and forth across it. If several boundaries are crossed in
// one update, or the minimum interval has not elapsed, the extra boundaries
// are counted as skipped (the camera cannot run faster than its frame time).
class TriggerScheduler {
 public:
  struct Result {
    bool fire = false;
    long boundary = 0;     // k of the boundary that fired
    double angle = 0.0;    // boundary angle in degrees
    uint32_t skipped = 0;  // boundaries dropped during this update
  };

  void configure(double spacing_deg, double phase_deg, uint32_t min_interval_us) {
    spacing_ = spacing_deg;
    phase_ = phase_deg;
    min_interval_us_ = min_interval_us;
    primed_ = false;
  }

  bool enabled() const { return spacing_ > 0.0; }
  double spacing() const { return spacing_; }
  double phase() const { return phase_; }
  uint32_t min_interval_us() const { return min_interval_us_; }
  uint32_t total_skipped() const { return total_skipped_; }

  // Records an externally fired trigger (index mode, keepalive) so the
  // minimum-interval check accounts for it.
  void note_fired(uint64_t t_us) {
    last_fire_us_ = t_us;
    have_fired_ = true;
  }

  Result update(double angle_deg, uint64_t t_us) {
    Result r;
    if (!enabled()) return r;
    long cell = cell_of(angle_deg);
    if (!primed_) {
      cell_ = cell;
      primed_ = true;
      last_boundary_ = LONG_SENTINEL;
      return r;
    }
    if (cell == cell_) return r;

    // Boundary k sits between cell k-1 and cell k.
    long lo = cell_ < cell ? cell_ + 1 : cell + 1;
    long hi = cell_ < cell ? cell : cell_;
    long target = cell > cell_ ? hi : lo;  // the boundary nearest the new angle
    long n = hi - lo + 1;
    cell_ = cell;

    if (target == last_boundary_) {
      // Jitter back over the boundary we already fired; drop any others.
      r.skipped = (uint32_t)(n - 1);
      total_skipped_ += r.skipped;
      return r;
    }
    bool interval_ok = !have_fired_ || (t_us - last_fire_us_) >= min_interval_us_;
    if (!interval_ok) {
      r.skipped = (uint32_t)n;
      total_skipped_ += r.skipped;
      last_boundary_ = target;
      return r;
    }
    r.fire = true;
    r.boundary = target;
    r.angle = phase_ + spacing_ * (double)target;
    r.skipped = (uint32_t)(n - 1);
    total_skipped_ += r.skipped;
    last_boundary_ = target;
    note_fired(t_us);
    return r;
  }

 private:
  static constexpr long LONG_SENTINEL = -2147483647L;
  long cell_of(double a) const { return (long)floor((a - phase_) / spacing_); }

  double spacing_ = 0.0;
  double phase_ = 0.0;
  uint32_t min_interval_us_ = 0;
  bool primed_ = false;
  long cell_ = 0;
  long last_boundary_ = LONG_SENTINEL;
  bool have_fired_ = false;
  uint64_t last_fire_us_ = 0;
  uint32_t total_skipped_ = 0;
};

// ── Slew-rate limiter for the speed set-point ────────────────────────────────
class Slew {
 public:
  explicit Slew(double rate_per_s = 2.0) : rate_(rate_per_s) {}
  void set_rate(double r) { rate_ = r; }
  void set_target(double t) { target_ = t; }
  void force(double v) { value_ = target_ = v; }
  double target() const { return target_; }
  double value() const { return value_; }
  double step(double dt_s) {
    double d = target_ - value_;
    double m = rate_ * dt_s;
    value_ += d > m ? m : (d < -m ? -m : d);
    return value_;
  }

 private:
  double rate_;
  double target_ = 0.0;
  double value_ = 0.0;
};

// ── Stall detection ──────────────────────────────────────────────────────────
// Says whether the head keeps up with a commanded rotation. Each stretch of
// `chunk_deg` of commanded travel gets its own verdict from the net travel
// the encoder saw over it, so the verdict does not depend on the speed and a
// head that was held for a moment is cleared by its next good stretch.
// Direction is ignored: an encoder that counts backwards is not a stall.
class TravelCheck {
 public:
  explicit TravelCheck(double chunk_deg = 2.0, double min_fraction = 0.3)
      : chunk_(chunk_deg), min_fraction_(min_fraction) {}

  void reset(double measured_deg) {
    commanded_ = 0.0;
    anchor_ = measured_deg;
    lagging_ = false;
    followed_ = false;
  }

  // True once a stretch has been followed since reset(): the head got going.
  bool followed() const { return followed_; }

  // `commanded_step_deg` is the travel asked for since the previous call.
  bool lagging(double commanded_step_deg, double measured_deg) {
    commanded_ += fabs(commanded_step_deg);
    if (commanded_ < chunk_) return lagging_;
    lagging_ = fabs(measured_deg - anchor_) < min_fraction_ * commanded_;
    if (!lagging_) followed_ = true;
    commanded_ = 0.0;
    anchor_ = measured_deg;
    return lagging_;
  }

 private:
  double chunk_;
  double min_fraction_;
  double commanded_ = 0.0;
  double anchor_ = 0.0;
  bool lagging_ = false;
  bool followed_ = false;
};

// Trips once a fault has held for `timeout_us` without a break.
class FaultTimer {
 public:
  explicit FaultTimer(uint64_t timeout_us) : timeout_us_(timeout_us) {}

  void reset() { active_ = false; }

  bool update(bool fault, uint64_t t_us) {
    if (!fault) {
      active_ = false;
      return false;
    }
    if (!active_) {
      active_ = true;
      since_us_ = t_us;
    }
    return t_us - since_us_ >= timeout_us_;
  }

 private:
  uint64_t timeout_us_;
  uint64_t since_us_ = 0;
  bool active_ = false;
};

// ── Host link watchdog ───────────────────────────────────────────────────────
// The host proves it is alive by sending any command line. A timeout of 0
// disables the watchdog (bench use from a serial monitor).
class LinkWatchdog {
 public:
  explicit LinkWatchdog(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}

  void set_timeout_ms(uint32_t ms) { timeout_ms_ = ms; }
  uint32_t timeout_ms() const { return timeout_ms_; }
  void heard(uint64_t t_us) { last_us_ = t_us; }
  bool lost(uint64_t t_us) const {
    return timeout_ms_ > 0 && t_us - last_us_ > (uint64_t)timeout_ms_ * 1000;
  }

 private:
  uint32_t timeout_ms_;
  uint64_t last_us_ = 0;
};

// ── Command parser ───────────────────────────────────────────────────────────
// Line based ("v2.5\n", "t30,15\n"); a bare legacy character ("x", "m", "+")
// is accepted with or without a newline so the old encoder_bridge keeps
// working.
enum class Cmd : uint8_t {
  None,
  Stop,        // x
  Scan,        // r       slow continuous scan
  Fast,        // m / s   fast continuous spin
  Nudge,       // + / -   a = +-delta rpm
  Velocity,    // v<rpm>
  Index,       // i<step_deg>[,<dwell_ms>]
  Trigger,     // t<spacing_deg>[,<phase_deg>]   t0 disables
  Exposure,    // e<us>
  Keepalive,   // k<ms>   0 disables
  Polarity,    // p<0|1>  1 = pin HIGH during exposure
  Fire,        // f       one manual trigger now
  Zero,        // z       current angle becomes 0
  Rate,        // h<hz>   encoder frame rate
  Link,        // w[<ms>] host heartbeat; with a value sets the link timeout, 0 disables
  Query,       // ?
  Invalid,
};

struct Command {
  Cmd cmd = Cmd::None;
  double a = 0.0;
  double b = 0.0;
  int nargs = 0;
};

inline int parse_numbers(const char* s, double* out, int max_n) {
  int n = 0;
  while (*s && n < max_n) {
    while (*s == ' ' || *s == ',') s++;
    if (!*s) break;
    char* end = nullptr;
    double v = strtod(s, &end);
    if (end == s) return -1;
    out[n++] = v;
    s = end;
  }
  while (*s == ' ' || *s == ',') s++;
  return *s ? -1 : n;
}

inline Command parse_command(const char* line) {
  Command c;
  while (*line == ' ' || *line == '\t') line++;
  if (!*line) return c;
  char op = line[0];
  double v[2] = {0, 0};
  int n = parse_numbers(line + 1, v, 2);
  if (n < 0) {
    c.cmd = Cmd::Invalid;
    return c;
  }
  c.nargs = n;
  c.a = v[0];
  c.b = v[1];
  auto need = [&](int lo, int hi, Cmd k) {
    c.cmd = (n >= lo && n <= hi) ? k : Cmd::Invalid;
  };
  switch (op) {
    case 'x': need(0, 0, Cmd::Stop); break;
    case 'r': need(0, 0, Cmd::Scan); break;
    case 'm':
    case 's': need(0, 0, Cmd::Fast); break;
    case '+': need(0, 0, Cmd::Nudge); c.a = 1; break;
    case '-': need(0, 0, Cmd::Nudge); c.a = -1; break;
    case 'v': need(1, 1, Cmd::Velocity); break;
    case 'i': need(1, 2, Cmd::Index); break;
    case 't': need(1, 2, Cmd::Trigger); break;
    case 'e': need(1, 1, Cmd::Exposure); break;
    case 'k': need(1, 1, Cmd::Keepalive); break;
    case 'p': need(1, 1, Cmd::Polarity); break;
    case 'f': need(0, 0, Cmd::Fire); break;
    case 'z': need(0, 0, Cmd::Zero); break;
    case 'h': need(1, 1, Cmd::Rate); break;
    case 'w': need(0, 1, Cmd::Link); break;
    case '?': need(0, 0, Cmd::Query); break;
    default: c.cmd = Cmd::Invalid; break;
  }
  return c;
}

inline bool is_legacy_char(char ch) {
  return ch == 'x' || ch == 'r' || ch == 'm' || ch == 's' || ch == '+' || ch == '-';
}

class LineReader {
 public:
  // Feeds one byte; returns true when `line()` holds a complete command.
  bool feed(char ch) {
    if (ch == '\r') return false;
    if (ch == '\n') {
      buf_[len_] = 0;
      bool ready = len_ > 0;
      len_ = 0;
      if (ready) memcpy(line_, buf_, sizeof(line_));
      return ready;
    }
    if (len_ + 1 >= sizeof(buf_)) {
      len_ = 0;  // overlong garbage: drop it
      return false;
    }
    buf_[len_++] = ch;
    return false;
  }

  // A legacy single character followed by silence counts as a command.
  bool flush_legacy() {
    if (len_ == 1 && is_legacy_char(buf_[0])) {
      line_[0] = buf_[0];
      line_[1] = 0;
      len_ = 0;
      return true;
    }
    return false;
  }

  bool idle_partial() const { return len_ > 0; }
  const char* line() const { return line_; }

 private:
  char buf_[48] = {0};
  char line_[48] = {0};
  size_t len_ = 0;
};

// ── Output frames ────────────────────────────────────────────────────────────
inline uint8_t nmea_checksum(const char* s, size_t n) {
  uint8_t cs = 0;
  for (size_t i = 0; i < n; i++) cs ^= (uint8_t)s[i];
  return cs;
}

inline int u64_to_str(uint64_t v, char* out) {
  char tmp[24];
  int n = 0;
  do {
    tmp[n++] = (char)('0' + (v % 10));
    v /= 10;
  } while (v);
  for (int i = 0; i < n; i++) out[i] = tmp[n - 1 - i];
  out[n] = 0;
  return n;
}

// Wraps a payload as "$<payload>*HH\n". Returns the frame length.
inline int frame(const char* payload, char* out, size_t cap) {
  size_t n = strlen(payload);
  uint8_t cs = nmea_checksum(payload, n);
  return snprintf(out, cap, "$%s*%02X\n", payload, cs);
}

// $E,<t_us>,<angle_deg>,<rpm>
inline int encoder_frame(uint64_t t_us, double angle_deg, double rpm, char* out, size_t cap) {
  char ts[24];
  u64_to_str(t_us, ts);
  char payload[96];
  snprintf(payload, sizeof(payload), "E,%s,%.4f,%.3f", ts, angle_deg, rpm);
  return frame(payload, out, cap);
}

// $T,<seq>,<t_start_us>,<exposure_us>,<angle_start_deg>,<angle_mid_deg>,<flags>
// flags: 0 = angle crossing, 1 = index (head settled), 2 = keepalive, 3 = manual
inline int trigger_frame(uint32_t seq, uint64_t t_start_us, uint32_t exposure_us,
                         double angle_start, double angle_mid, int flags, char* out,
                         size_t cap) {
  char ts[24];
  u64_to_str(t_start_us, ts);
  char payload[128];
  snprintf(payload, sizeof(payload), "T,%lu,%s,%lu,%.4f,%.4f,%d", (unsigned long)seq, ts,
           (unsigned long)exposure_us, angle_start, angle_mid, flags);
  return frame(payload, out, cap);
}

}  // namespace head
