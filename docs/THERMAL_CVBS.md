# Analog thermal camera (CVBS)

The low-cost thermal path is a **256 × 192 analog core with a 4 mm lens**,
composite video (CVBS, PAL 720 × 576 or NTSC 720 × 480), digitised by a USB
UVC grabber. The output is **relative heat**, not a calibrated temperature.
An optional two-point fit maps that heat to degrees Celsius, and it is only
as good as the core settings allow.

A radiometric USB camera (Topdon TC001, or a PureThermal / Lepton in Y16) is a
stretch goal. The notes at the end say what would change. They are not
implemented as a driver in this branch.

## What the analog path can and cannot do

- The core applies its own palette and automatic gain (AGC) and sends a picture.
  The grabber sees brightness, not sensor counts.
- Neighbouring frames can jump in brightness when the AGC follows the scene.
  The colorizer can harmonise frames (`agc_compensate`), but the result is
  still relative.
- Composite video is interlaced. A moving head smears the two fields.
- Many cores close a shutter every few tens of seconds for NUC (non-uniformity
  correction). Those frames are frozen or flat and must be dropped.
- On-screen text (logo, temperature readout, battery) is burned into the
  picture and must be masked, or it gets painted onto the point cloud.

## Core settings

Set these in the core's own menu (usually a button or a UART adapter) **before**
calibration, and leave them there:

| Setting | Value | Why |
|---|---|---|
| Palette | **White hot** | Brightness then rises with heat, which is what the pipeline assumes. `rig_vlp16.yaml` has `palette: white_hot`. Use `black_hot` or `ironbow` only if you also change that key. |
| AGC | Manual gain and level, if the menu has them | Locks the mapping from heat to brightness. If the core has only AGC, leave it on and enable `agc_compensate`. |
| OSD / logo / temperature readout | Off | Otherwise mask the pixels (see below). |
| DDE / sharpening | Low or off | Sharpening draws halos that look like edges in the projection. |
| Video standard | PAL or NTSC, matching the launch argument | `thermal_height` is 576 for PAL and 480 for NTSC. |
| NUC / shutter | Leave automatic | The pipeline drops repeated frames (`drop_frozen: true`). Do not cover the lens to force a NUC during a scan. |

After changing palette or gain, redo the two-point calibration. The fit is
stored in `thermal_two_point.yaml` and is valid only while those settings stay
put.

## Grabber

The launch file opens `/dev/thermal_cvbs`. Install the udev rule so a
MacroSilicon MS2109 (`534d:2109`) or MS2130 (`345f:2130`) stick gets that name:

```bash
sudo cp system/udev/99-lumirion-thermal.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

For another grabber, read `udevadm info -a /dev/videoN` and add a line with
its vendor and product id. `ATTR{index}=="0"` selects the capture node.

The node asks for YUYV and publishes `mono8` on `/thermal/image_raw`. Keep
`mono8` while the palette is white-hot or black-hot. A colour palette needs
`thermal_encoding:=rgb8`, which triples the bandwidth.

Uncompressed 720 × 576 mono at 25 fps is about 10 MB/s. That is acceptable for
a short scan on the Pi. For longer recordings, install
`ros-jazzy-image-transport-plugins`, republish a compressed stream, and launch
with `thermal_record_topic:=/thermal/image_raw/compressed`. The offline reader
decodes compressed images.

## Pipeline settings

In `rig_vlp16.yaml`, `cameras.thermal`:

- `deinterlace: field0` keeps one field. Use `field1` if that field is the
  sharp one on your grabber. `none` keeps both fields and is only reasonable
  when the head is stopped.
- `resize: [256, 192]` scales back to the core's native grid. Intrinsics are
  rescaled with it. Calibrate at the captured resolution.
- `masks` is a list of `[x, y, w, h]` rectangles in captured pixels, for any
  OSD you cannot turn off.
- `drop_frozen: true` skips frames that repeat during the shutter.
- `max_head_speed_deg_s: 15` drops thermal frames taken while the head turns
  faster than 15 °/s. Bolometer lag and interlace blur make faster frames
  useless. Scan thermal work at or below that speed (2 rpm is 12 °/s).
- `time_offset_s` is the capture latency of CVBS, the grabber and USB,
  typically 40–120 ms. Estimate it once (below) and write it back.

## Two-point calibration

The core is not radiometric. Two references of known temperature, seen in the
same frame, give a straight line from palette brightness to degrees Celsius.

1. Lock AGC (manual gain and level) if you can.
2. Put a room-temperature matte black card and a mug of hot water with matte
   black tape in view. Measure both with a contact thermometer.
3. Grab a frame and mark both regions:

```bash
python3 tools/thermal_two_point.py --image frame.png --palette white_hot \
    --roi1 40,60,20,20 --t1 21.5 --roi2 150,80,16,16 --t2 63.0 \
    -o thermal_two_point.yaml
```

Omit `--roi*` to drag the two boxes in a window. From a bag, add
`--bag <dir> --topic /thermal/image_raw --frames 25`.

4. Set `cameras.thermal.calibration` in the rig file to that YAML. The PLY then
   carries a `temperature` field in °C, next to the relative `thermal` field.

If AGC is still running, treat the temperatures as approximate and process the
scan with `--agc-compensate`.

## Time offset

Record a short motion: the head turning past a warm edge, or a hand moving in
front of a warm object. Then:

```bash
python3 tools/vlp16_bag_to_ply.py scan_dir scan.ply --estimate-thermal-offset
```

The tool searches ±250 ms for the offset that makes overlapping thermal frames
agree, prints it, and uses it for that run. Copy the printed value into
`cameras.thermal.time_offset_s`. A wrong offset paints the heat beside the
object instead of on it.

## Intrinsics and pose

A printed checkerboard is nearly invisible in thermal, because the squares are
the same temperature. Use a board that the core can see:

- a checkerboard warmed with a lamp or a hair dryer (black squares warm more), or
- aluminium foil on the black squares (foil reflects the colder room), or
- a plate with holes, with a warm background behind it.

The board must fill a large part of the 256 × 192 frame, so hold it close.
Details and commands: [CALIBRATION_VLP16.md](CALIBRATION_VLP16.md).

## Radiometric cameras (stretch)

These are **not** wired into the launch file. If you add one later:

- **TC001.** It usually delivers a double-height frame. The lower half is the
  temperature image in some drivers: `celsius = raw / 64 − 273.15`. An 8-bit
  preview has already been through the palette and is not radiometric. You
  need the raw Y16 mode, and you have to confirm that your unit actually
  exposes it.
- **Lepton on PureThermal.** Request the Y16 format. Raw counts are
  hundredths of a kelvin on radiometric Leptons (`celsius = raw / 100 − 273.15`)
  only when radiometry is enabled. A Y16 stream still needs its own intrinsics
  and a pose relative to the mono camera.

In both cases the colorizer can take a float image. The missing pieces are the
capture node, the rig entry, and a check on real hardware.
