# IMX296 hardware trigger and camera mounting

The primary camera is the **InnoMaker CAM-IMX296Mono-GS** (Sony IMX296LLR,
monochrome, MIPI CSI-2) on a Raspberry Pi 5. The same trigger wiring and
register sequence work for the colour **CAM-IMX296Color-GS**. USB3 Vision /
Aravis is optional and is not part of the default launch.

The camera is triggered from the Teensy at chosen head angles, so every frame
has an exact head angle. The angle and the exposure time are logged on
`/rotating_platform/camera_trigger` and used when the cloud is projected into
the image.

Vendor references:

- Trigger setup, I2C sequence and Pi 5 bus numbers: [INNO-MAKER/cam-imx296raw-trigger](https://github.com/INNO-MAKER/cam-imx296raw-trigger)
- Connector and timing: [IMX296 sensor module user manual](https://www.inno-maker.com/wp-content/uploads/2021/05/CAM-IMX296RAW-UserManual-V202.pdf)

## Why the cameras sit on the head

The VLP-16 lies on its side, so its 360° scan plane is vertical. Turning the
head sweeps that plane around the room. A camera bolted to the fixed base would
see only one direction, and most of the dome would have no image.

Both cameras are therefore mounted on the rotating head, next to the lidar, and
turn with it. The pose of a frame in the base frame is the head angle at
mid-exposure, composed with the fixed camera pose on the head. That is why the
mono camera is triggered from the encoder: the angle written in the `$T` record
is the angle used for projection.

After calibration the cameras must not be moved in their slots. A shift of a
millimetre shows up as colour sliding off edges.

Suggested placement, matching the placeholders in
`ros2_ws/src/lumirion_vlp16/config/rig_vlp16.yaml`:

- Mono camera above the lidar, looking along the vertical scan plane (head +Y).
- Mounted in **portrait**: the long 1456-pixel side is vertical, so the wider
  field of view covers the lidar's vertical fan, including up toward the zenith.
- Tilted **up 15–20°** so the top of the frame reaches the zenith. A level
  camera leaves a hole straight up.
- Thermal core beside the mono camera, same look direction, a few centimetres
  apart. Its pose relative to the mono camera comes from the stereo calibration.

The rig file ships with nominal poses marked `PLACEHOLDER`. Replace them before
trusting the colours. See [CALIBRATION_VLP16.md](CALIBRATION_VLP16.md).

## Lens field of view and trigger spacing

The mono module ships with a 2.8 mm M12 lens. The IMX296 pixel is 3.45 µm and
the active area is 1456 × 1088, so the field of view is about **84° × 68°**.
In portrait the azimuthal field of view is the short side, about **68°**.

Trigger spacing must be smaller than that field of view, with overlap so a
point near the edge of one frame is still inside the next:

```
spacing <= azimuth_FOV * (1 - overlap)
```

| Azimuth FOV | Overlap | Maximum spacing | Frames per turn |
|---|---|---|---|
| 68° (2.8 mm, portrait) | 25 % | 51° | 8 at 45° |
| 68° | 50 % | 34° | 12 at 30° |
| 68° | 55 % | 30° | 12 |

**Use 30°** (`t30`): 12 frames per revolution, about 38° of overlap between
neighbours. At the default scan speed of 2 rpm (12 °/s) that is one frame every
2.5 s, far above the sensor minimum interval (exposure + 20 ms).

If you fit a longer lens, recompute the field of view and shorten the spacing.
A 4 mm thermal lens on a 256 × 192 core with 12 µm pixels sees about 42° × 32°.
The thermal camera is not triggered; it free-runs, and the head speed limit of
15 °/s keeps its frames dense and unblurred. See [THERMAL_CVBS.md](THERMAL_CVBS.md).

The 2.8 mm lens has noticeable barrel distortion. The placeholder intrinsics
assume zero distortion. Calibrate before trusting colour near the image edges.

## Trigger pins

The camera trigger input is opto-isolated. Connector **J3**:

| J3 pin | Name | Meaning |
|---|---|---|
| 1 | TRIG+ / XTR | Trigger input, 3.3–5.0 V |
| 2 | TRIG− | Trigger return (external ground of the optocoupler) |

The sensor starts an exposure on the **falling** edge of the input. Exposure
time is the width of the **low** pulse plus 14.26 µs. The firmware therefore
drives pin 9 high for `exposure − 14 µs` (default exposure 2000 µs).

The on-board series resistor is 200 Ω. At 5 V the LED current is about
(5 − 1.2) / 200 ≈ 19 mA. An extra 150 Ω in series brings that to about 11 mA.
At 3.3 V the on-board resistor alone gives about 10 mA, which is enough.

### Recommended wiring (default firmware polarity `p1`)

Teensy pin 9 does not drive the optocoupler directly. An N-MOSFET pulls TRIG+
down for the duration of the exposure:

```
5 V ──── 150 Ω ──── TRIG+  (J3 pin 1)
                      │
                   drain
Teensy pin 9 ── 100 Ω ── gate of N-MOSFET (2N7000, BS170 or AO3400)
                   source ──── TRIG− (J3 pin 2) ──── supply ground
                   gate  ──── 10 kΩ ──── ground   (holds the MOSFET off at reset)
```

- Idle: pin 9 is low, the MOSFET is off, TRIG+ sits at 5 V, the input is high.
- Exposure: pin 9 goes high, the MOSFET pulls TRIG+ to TRIG−, the falling edge
  starts the exposure.
- End of pulse: TRIG+ returns to 5 V.

The optocoupler isolates the camera from the motor supply. TRIG− must share a
ground with the MOSFET source and the 5 V return. It does not have to be the
Pi ground, but tying the grounds together is fine and avoids a floating return.

A 3.3 V pull-up works the same way; drop the extra resistor or keep it.

### Direct GPIO (only with `p0`)

The vendor example drives TRIG+ from a 3.3 V GPIO and TRIG− from ground. That
needs the opposite polarity: the pin must idle **high** and pulse **low**.
Send `p0` after boot. Do not use this wiring with the default `p1`, or every
exposure will be inverted and the camera will free-run or never fire.

Do not put 5 V on Teensy pin 9.

## Put the sensor in trigger mode

In trigger mode the sensor delivers no frames until a pulse arrives. Start the
head controller trigger schedule, or a keepalive, before libcamera times out.

```bash
# Stop any camera stream first. CAM1 on the Pi 5 is I2C bus 4; CAM0 is bus 6.
sudo apt install -y i2c-tools
sudo tools/imx296_trigger_mode.sh on --bus 4
sudo tools/imx296_trigger_mode.sh status --bus 4
```

The script uses the kernel `trigger_mode` module parameter when
`/sys/module/imx296/parameters/trigger_mode` exists, so the driver re-applies
trigger mode every time the stream starts. Otherwise it writes the vendor
register sequence at address `0x1a`:

```
0x300A=1, 0x3000=1, 0x3000=0, 0x300B=1, 0x30AE=1, 0x300A=0
```

Run that sequence only while no stream is open. The vendor notes that a
running stream gives "device did not ACK" or the sensor keeps free-running.

To enable the kernel parameter on every boot, when the kernel has it:

```bash
sudo tools/imx296_trigger_mode.sh persist
```

If the kernel has no such parameter, run `on` after each boot, before the
camera node starts, and with the stream stopped.

Confirm the sensor is visible: `i2cdetect -y 4` should show `0x1a`.

## Bring-up order

1. Wire J3 as above. Leave the camera stream stopped.
2. Flash `firmware/vlp16-head` and open the serial port. Send `p1` if you built
   the MOSFET circuit (this is the power-on default).
3. Send `e2000` and `k500`. The keepalive keeps frames coming while the head is
   stopped, so you can check the image.
4. Enable trigger mode, then start the camera:
   `ros2 launch lumirion_vlp16 vlp16_scanner.launch.py thermal:=false`.
5. You should see `/camera_mono/image_raw` at about 2 Hz from the keepalive.
   Stop the keepalive and start an angle schedule:
   `k0`, then `t30`, then `r`.
6. `ros2 topic echo /rotating_platform/camera_trigger` should show one message
   per frame. `position` is the head angle in radians at mid-exposure.

The launch file starts `camera_ros` with auto-exposure off, because the
exposure is the trigger pulse. Gain is the `mono_gain` argument (default 4).
`use_node_time` is true because libcamera stamps frames with a monotonic clock;
the offline colorizer pairs each frame with the nearest trigger record
(tolerance 4 ms in the rig file) and uses the trigger angle, not the image stamp.

For the colour module, launch with `mono_format:=YUYV` (or `XRGB8888`) and set
`cameras.mono.kind: rgb` in the rig file. Grey from the mono module is stored
in the PLY as `red = green = blue`.

## Recording

`record:=true` writes an MCAP bag with the lidar packets, encoder, trigger
records and both camera streams. Process it with
`python3 tools/vlp16_bag_to_ply.py <bag> scan.ply`.
