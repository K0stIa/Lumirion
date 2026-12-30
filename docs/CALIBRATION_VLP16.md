# Calibration — VLP-16 head

Do the steps in this order. Each step writes a file the next step reads.
The rig description is `ros2_ws/src/lumirion_vlp16/config/rig_vlp16.yaml`.
Values marked `PLACEHOLDER` are nominal guesses for the printed head.

1. Intrinsics of the IMX296.
2. Intrinsics of the thermal core.
3. Lidar-to-mono pose (`T_lidar_cam`).
4. Thermal pose relative to the mono camera.
5. Time offsets: thermal capture latency, and a small lidar/encoder offset if a
   smear remains.

Keep the cameras and the lidar fixed after this. Moving a camera in its slot
invalidates the poses.

Tools need the Python packages in `requirements.txt` (`numpy`, `opencv-python`,
`pyyaml`, `mcap`, `mcap-ros2-support`).

## 1. IMX296 intrinsics

Use a checkerboard on a stiff plate. 15–25 views, board held still for each
shot, covering the corners of the frame as well as the centre. The global
shutter makes motion blur less of a problem, but a moving board still shifts
the corners.

`--square` is the measured square size in metres. The default 0.025 is only a
starting value: measure your board.

From a bag recorded with the camera running:

```bash
python3 tools/calibrate_camera.py intrinsics --bag calib_mono \
    --topic /camera_mono/image_raw --board 9x6 --square 0.025 \
    -o ros2_ws/src/lumirion_vlp16/config/camera_mono_imx296.yaml
```

From saved images, pass `--images 'calib_mono/*.png'` instead of `--bag`.
`--board` is inner corners, columns by rows. The tool prints the RMS
reprojection error. Around or under 0.5 px is a good result for this lens;
above 1 px, take more views and cover the corners again.

The placeholder file assumes a 2.8 mm lens, 3.45 µm pixels, and zero
distortion (`fx = fy ≈ 812`). The real lens has noticeable barrel distortion,
so the placeholder is not good enough near the edges.

Kalibr is an alternative if you prefer an Aprilgrid:
`kalibr_calibrate_cameras` with a `pinhole-radtan` model. The colorizer reads
the ROS `camera_info` YAML that `calibrate_camera.py` writes.

## 2. Thermal intrinsics

A normal printed checkerboard barely shows in thermal. Make the squares differ
in temperature:

- warm the board with a lamp or a hair dryer, or
- put aluminium foil on the black squares, or
- use a plate with holes in front of a warm background.

The core is 256 × 192, so the board has to be close and large in the frame.
Capture at the grabber resolution, then let the tool deinterlace and scale:

```bash
python3 tools/calibrate_camera.py intrinsics --images 'thermal_calib/*.png' \
    --board 7x5 --square 0.04 --deinterlace field0 --resize 256x192 \
    --upscale 3 --invert \
    -o ros2_ws/src/lumirion_vlp16/config/camera_thermal_cvbs.yaml
```

`--invert` flips the grey image. Corner detection does not need a particular
polarity, but the classic detector is happier when the contrast is the usual
way round. Drop the flag if the board is already found without it. Use the
same `--board` and `--square` as the physical target.

Core settings (palette, gain, OSD) are in [THERMAL_CVBS.md](THERMAL_CVBS.md).
Lock them before this capture.

## 3. Lidar to mono camera

Use [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration).
It matches lidar intensity and geometry to the image and does not need a
special target. The repository has a ROS 2 branch; check that the point cloud
type matches `/velodyne_points` (`XYZIRT` from `velodyne_pointcloud`).

Record several **static** poses in a room with texture and clear edges. Do not
spin the head during a pose. If the tool wants a dense cloud, let the VLP-16
accumulate while the head is still, or use one deskewed sweep from
`deskew_node` with the head stopped.

The result is `T_lidar_camera`. The rig file accepts it as a 7-vector:

```yaml
cameras:
  mono:
    T_lidar_cam: [x, y, z, qx, qy, qz, qw]
```

Delete the placeholder `T_head_cam` on the mono camera when you add
`T_lidar_cam`. If both keys are present, the loader uses `T_head_cam` and
ignores the calibration result.

Also measure, or at least check, `lidar.T_head_lidar`. The default rotation
`rpy_deg: [0, -90, 0]` is the VLP-16 on its side, spin axis horizontal, lidar
+X up the head axis. The translation is the optical centre relative to the
rotation axis and is a placeholder until you measure it. A wrong lever arm
shows up as a double wall that grows with range.

`head.invert_rotation` must be true if the merged cloud is mirrored, or if
straight walls bend into a spiral. That is a direction error, not a calibration
of the camera.

## 4. Thermal relative to the mono camera

Once the mono camera is tied to the lidar, tie the thermal core to the mono
camera with a stereo pair:

- a target both cameras see: a warmed checkerboard, or a board with holes lit
  so the holes read in both images;
- several poses, board held still, both streams recorded together.

```bash
python3 tools/calibrate_camera.py stereo --bag calib_pair \
    --topic-a /camera_mono/image_raw --topic-b /thermal/image_raw \
    --intrinsics-a ros2_ws/src/lumirion_vlp16/config/camera_mono_imx296.yaml \
    --intrinsics-b ros2_ws/src/lumirion_vlp16/config/camera_thermal_cvbs.yaml \
    --b-deinterlace field0 --b-resize 256x192 --b-upscale 3 \
    --board 7x5 --square 0.04
```

The tool prints a rig snippet: `cameras.thermal.reference: mono` and
`T_ref_cam`. Paste that in place of the placeholder
`{xyz: [0.035, 0.0, 0.0]}`.

If the thermal core cannot see the mono target, the holes still give edges in
the lidar cloud. That alignment is manual: project the cloud with the current
pose and adjust until the hole edges land on the thermal edges. Prefer the
stereo path when the target works.

## 5. Time offsets

All streams are stamped on the Pi. The remaining offsets are transport delays.

**Mono camera.** Triggered frames do not use a time offset. The colorizer
matches each image to a `/rotating_platform/camera_trigger` record within
`match_tol_s` (4 ms) and takes the head angle from that record. If the bag has
no trigger records, the rig falls back to the image stamp plus
`cameras.mono.time_offset_s`. Fix the trigger log rather than tuning that
fallback.

**Thermal camera.** Free-running, with a latency of tens of milliseconds:

```bash
python3 tools/vlp16_bag_to_ply.py <bag> /tmp/scan.ply --estimate-thermal-offset
```

Write the printed offset into `cameras.thermal.time_offset_s`. Check it on a
scan that turns past a warm edge: the heat should sit on the edge, not beside
it.

**Lidar versus encoder.** `lidar.time_offset_s` is added to point times before
the encoder lookup. Leave it at 0 first. If a small, consistent smear remains
on vertical edges after the geometry is right, try steps of about 1 ms within
±2 ms and keep the value that sharpens the edges. A smear that changes around
the turn is more often `invert_rotation`, the lever arm, or dropped encoder
samples.

A hardware PPS is not required for this prototype. The encoder bridge already
fits the Teensy clock to the Pi clock.

## Check the result

```bash
python3 tools/vlp16_bag_to_ply.py <bag> scan.ply --rig ros2_ws/src/lumirion_vlp16/config/rig_vlp16.yaml
python3 tools/view_scan.py scan.ply
```

In the viewer, `T` switches camera grey (or colour) and the thermal palette.
Edges in the image should land on edges in the cloud. Points no camera saw are
dark blue-grey in the camera view.
