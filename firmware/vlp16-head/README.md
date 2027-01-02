# Teensy firmware — VLP-16 head

Firmware for the Teensy 4.0 that turns the Lumirion head when the lidar is a
**Velodyne VLP-16** (about 830 g) instead of the Hesai Pandar 40P. It spins or
indexes the head, streams a timestamped head angle, and pulses the IMX296
camera trigger at chosen head angles.

The original Pandar firmware stays in [`firmware/teensy-foc/`](../teensy-foc/README.md).
Flash this project only for the VLP-16 head.

| | |
|---|---|
| Board | Teensy 4.0 |
| Driver | SimpleFOC Mini, three PWM lines plus enable |
| Encoder | AS5600 over I2C |
| Library | [SimpleFOC](https://simplefoc.com) 2.3.4 |
| Camera trigger | Teensy pin 9 (see [docs/IMX296_TRIGGER.md](../../docs/IMX296_TRIGGER.md)) |

## Motor variants

`platformio.ini` builds both. Pick the one that matches the mechanics.

| Environment | Motor | Control | Supply / voltage limit |
|---|---|---|---|
| `teensy40` (default head) | DFRobot 4015 gimbal, 11 pole pairs, direct drive | closed-loop velocity | 12 V / 8 V |
| `teensy40_belt5` | 7 pole pairs, 12T:60T belt (5:1), AS5600 on the **motor** shaft | open loop | 11.1 V / 9 V |

The belt variant follows the motor arrangement in
[tthom289/vlp16-spin-controller](https://github.com/tthom289/vlp16-spin-controller) (MIT).
Because the encoder is on the motor shaft, the reported angle is the motor angle
divided by 5. After power-up, park the head on a mechanical mark and send `z`
so angle 0 is that mark. A missed step in open loop is not corrected.

## Safety stops

The firmware cuts motor power by itself in three cases.

| Case | What you see |
|---|---|
| The head stops following its command. Motion commands are then refused until `x`, so free the head first. | `# STALL head not following its command, motor disabled until x` |
| No command line arrives for 3 s while the head is moving (`HEAD_LINK_TIMEOUT_MS`). `encoder_node` sends the heartbeat `w` twice a second, so this fires when the Pi hangs, loses power or USB is unplugged. The next motion command starts the head again. | `# LINK no command for 3000 ms, motor disabled (w0 turns this off)` |
| FOC alignment failed at power-up. Motion commands are refused until a reboot. | `# ERR FOC alignment failed, motor stays off ...` |

How fast a stall is caught:

- Continuous mode compares commanded and measured travel over stretches of
  2 deg (direct drive) or one electrical turn, about 10 deg of head (belt). A
  stretch with less than 30 % of its travel counts as not following, and 3 s
  of that (`HEAD_STALL_TIMEOUT_MS`) stops the motor. At 2 rpm that is 3 to 4 s
  after a jam; at 0.5 rpm the belt build needs up to 10 s, because one stretch
  takes 3.4 s there.
- Index mode stops 3 s after a step that did not happen: more than 2 deg short
  (direct drive), or off by more than a quarter electrical turn (belt).
- The direct-drive controller raises its voltage slowly, so it cannot tell a
  jam from friction in two situations: a head that has not started moving yet,
  and an index step that stops within 2 deg of its target. Both get 30 s
  (`HEAD_STALL_SLOW_TIMEOUT_MS`).
- Not caught: a snag soft enough to let the belt-drive head spring back by
  more than one electrical turn. The encoder then sees travel in every stretch.

These numbers come from the host simulation (`pio test -e native`), which uses
SimpleFOC's own code and a motor model with guessed friction and inertia. They
have not been measured on the rig.

When you drive the head by hand from a serial monitor, send `w0` first.
Otherwise the link watchdog stops the head 3 s after your last command.

`HEAD_DIRECTION` (default `1`) flips the sign of angle and speed. Set it to `-1`
if a positive rpm turns the head clockwise when seen from above. The host can
also set `invert_rotation` in the rig file.

Default speeds: scan `r` = 2 rpm, fast `m`/`s` = 10 rpm, limit 30 rpm, ramp
2 rpm/s. Override with the `HEAD_*` build flags in `platformio.ini`.

## Build and flash

```bash
cd firmware/vlp16-head
pio run                          # both Teensy environments
pio run -e teensy40 -t upload    # direct-drive 4015
pio run -e teensy40_belt5 -t upload
pio test -e native               # host tests (needs gcc): lib/head_logic, and src/main.cpp with SimpleFOC on a simulated motor
```

On first power-up the closed-loop build runs SimpleFOC alignment, so the motor
twitches, then waits stopped for a command.

Host-side testing without a Teensy: `python3 tools/fake_teensy.py --link /tmp/ttyTeensy --autostart 'w0;t30;r'` (`w0` keeps the simulated head turning before a host connects).

## Commands

Newline-terminated. A bare legacy character (`x`, `r`, `m`, `s`, `+`, `-`) is
accepted after 300 ms of silence, so the old dashboard commands still work.

| Command | What it does |
|---|---|
| `x` | Stop and cut motor power. |
| `r` | Continuous scan speed (`HEAD_SCAN_RPM`, default 2 rpm). |
| `m` or `s` | Fast spin (`HEAD_FAST_RPM`, default 10 rpm). |
| `+` / `-` | Nudge the target by 0.5 rpm. |
| `v<rpm>` | Continuous speed, for example `v2.5`. |
| `i<step_deg>[,<dwell_ms>]` | Index: move by `step_deg`, settle 150 ms, dwell, repeat. A trigger with flag 1 is fired at each dwell. |
| `t<spacing_deg>[,<phase_deg>]` | Fire the camera every `spacing_deg` of head angle. `t0` turns triggering off. Recommended `t30`. |
| `e<us>` | Exposure in microseconds (default 2000). The pin pulse is 14 µs shorter, because the IMX296 exposure is the low pulse plus 14.26 µs. |
| `k<ms>` | Keepalive trigger while idle, so libcamera does not time out. `k0` off. `k500` is a practical value during bring-up. |
| `p<0\|1>` | Trigger polarity. `1` (default): pin 9 is HIGH during the exposure, for the MOSFET shunt wiring. `0`: pin is LOW during the exposure. |
| `f` | Fire one exposure now. |
| `w` | Heartbeat. Does nothing except tell the link watchdog the host is alive. |
| `w<ms>` | Link watchdog timeout in milliseconds (default 3000). `w0` turns the watchdog off. |
| `z` | Zero the head angle here. |
| `h<hz>` | Encoder report rate (default 200). |
| `?` | Print the current trigger configuration. |

Minimum spacing between triggers is the exposure plus 20 ms. A boundary that
arrives sooner is skipped and counted.

## Output

USB serial at 115200 baud, and the same lines on Serial1 at 230400 baud.
Each line is `$...*HH`, where `HH` is the XOR of the bytes between `$` and `*`.

```
$E,<t_us>,<angle_deg>,<rpm>*HH
$T,<seq>,<t_start_us>,<exposure_us>,<angle_start_deg>,<angle_mid_deg>,<flags>*HH
```

- `$E` is the head angle. `t_us` is the Teensy microsecond clock. `angle_deg` is continuous (unwrapped).
- `$T` is one camera exposure. `angle_mid_deg` is the angle at mid-exposure, which the colorizer uses as the frame pose.
- `flags`: `0` angle crossing, `1` index dwell, `2` keepalive, `3` manual `f`.
- Lines starting with `#` are status, about once a second.

`encoder_bridge` maps the Teensy clock onto the Pi clock and publishes every
`$E` on `/rotating_platform/joint_state` and every `$T` on
`/rotating_platform/camera_trigger`.

The older `$<t_ms>,<angle_deg>,<rpm>*HH` frames from `firmware/teensy-foc` are
still parsed, so one host node can talk to either firmware. Trigger commands
need this firmware.

## Pins

| Signal | Teensy pin |
|---|---|
| Motor phase PWM | 2, 3, 4 |
| Driver enable | 5 |
| Camera trigger | 9 |
| Encoder SDA / SCL | 18 / 19 |
| Serial1 RX / TX | 0 / 1 |

Pins 2–5 and 18/19 match the TeensyFOC carrier. Pin 9 is free on that board;
wire it as described in the trigger doc. Do not connect pin 9 straight to the
camera `XTR` input.
