# Lumirion

> [!NOTE]
> **Coming next: Lumirion Lite.** I'm working on a smaller, lower-cost scanner kit and would like your
> input on what goes in it and what it should cost. It's still in development and this isn't a preorder.
>
> **[Take the Lumirion Lite survey](https://tally.so/r/PR0EVe?source=github)**

**A DIY terrestrial laser scanner built around a Hesai Pandar 40P.**

Lumirion is a tripod-mounted 3D scanner you can build yourself. A Raspberry Pi 5 turns a Hesai
Pandar 40P lidar on a motorized head, records the lidar and the head angle together, and turns
them into a full-sphere point cloud of the space around it. You control it from a phone or laptop
over Wi-Fi.

This repository holds the whole project: the printed parts, the motor controller PCB, the parts
list, the build guide, the Teensy firmware, and the software that runs on the Pi.

<p align="center">
  <img src="hardware/docs/images/scanner-spinning.gif" alt="The scanner turning on its tripod" height="290">
  &nbsp;
  <img src="hardware/docs/images/cave-scan.jpg" alt="Point cloud of a cave passage, coloured by height" height="290">
</p>
<p align="center">
  <em>The scanner at work, and a cave passage it captured, coloured by height.</em><br>
  <a href="hardware/docs/images/scanner-spinning.mp4">Watch the clip</a>
</p>

| I want to… | Go to |
|---|---|
| Understand what it is and how it works | [Build guide](hardware/docs/BUILD_GUIDE.md) ([PDF](hardware/docs/Lumirion_Build_Guide.pdf)) |
| Buy the parts | [Bill of materials](hardware/bom/README.md) |
| Print the parts | [CAD](hardware/cad/README.md) |
| Order the PCB | [TeensyFOC carrier](hardware/electronics/teensy-foc/README.md) |
| Wire it | [Wiring and pinouts](hardware/docs/WIRING.md) |
| Flash the Teensy | [Firmware](firmware/teensy-foc/README.md) |
| Install the software | [Install guide](docs/INSTALL.md) |

**Build video:** every assembly step is shown on camera on the
[Subterranean Systems YouTube channel](https://youtube.com/@subterraneansystems).

---

## How it works

![How the scanner covers a full sphere](hardware/docs/images/how-it-works.svg)

The Pandar 40P is a spinning lidar with 40 laser channels. Here it is mounted on its side, so each
of its ten turns per second measures one vertical slice of the room. A gimbal motor turns the
whole head slowly on the base, sweeping that slice around the vertical axis until the scanner has
seen everything around it. A magnetic encoder on the motor reports the head angle the whole time.

The software records the lidar points and the encoder angle against the same clock. Afterwards,
each point is rotated back by the head angle at the instant it was measured (deskewing), which
produces one clean point cloud per tripod position.

## System overview

![Power and data diagram](hardware/docs/images/system-diagram.svg)

Everything rides in the rotating head and runs from one 12 V battery pack, so no cable crosses
the rotating joint. Only the base plate is fixed to the tripod.

| Part | Job |
|---|---|
| Hesai Pandar 40P | The lidar. Sends points to the Pi over Ethernet (UDP). |
| Raspberry Pi 5 + NVMe SSD | Runs the lidar driver, records scans, serves the web dashboard. |
| 4015 gimbal motor with magnetic encoder | Turns the head, direct drive, and measures its angle. |
| SimpleFOC Mini | Motor driver. |
| Teensy 4.0 on the TeensyFOC carrier | Runs the motor control loop and streams the head angle to the Pi. |
| Thrust bearing | Carries the weight of the head on the base. |
| Li-ion pack, switch, fuse, 12 V → 5 V converter | Power. |
| Three printed parts | Head top, head bottom and base. |

## Implementation

### Hardware

<img src="hardware/docs/images/scanner-photo.jpg" alt="The finished scanner on its tripod" width="230" align="right">

- **Mechanical.** A two-part printed head clamps the lidar on its side and holds the electronics,
  battery and motor. The motor's stator bolts into the head; its rotor bolts to the printed base
  through a thrust bearing, so the motor turns the head directly with no gearing. PETG, 15%
  infill. Files and interface dimensions: [hardware/cad/](hardware/cad/README.md).
- **Motor control.** A Teensy 4.0 drives the gimbal motor through a SimpleFOC Mini (three PWM
  lines plus enable) and reads the motor's AS5600 magnetic encoder over I2C. The TeensyFOC carrier
  is a two-layer, through-hole board that gives each of those links a keyed connector:
  [hardware/electronics/teensy-foc/](hardware/electronics/teensy-foc/README.md). The firmware
  runs closed-loop velocity control with SimpleFOC and sends the head angle to the Pi 200 times a
  second: [firmware/teensy-foc/](firmware/teensy-foc/README.md).
- **Power.** Battery → switch → 2.5 A fuse → 12 V rail for the lidar and motor driver, with a
  12 V → 5 V converter for the Pi: [hardware/docs/WIRING.md](hardware/docs/WIRING.md).

<br clear="right">

### Software

```
                    ┌─────────────────────┐
   Hesai Pandar 40P │   HesaiLidar_ROS_2.0  │  (third-party driver,
   (Ethernet/UDP) ──┤   driver node         │   not vendored — see
                    └──────────┬───────────┘   docs/DEPENDENCIES.md)
                               │ /velodyne_points, frame `velodyne`
   Teensy 4.0 ──serial──┐      │
   (motor + encoder,    │      │
    firmware/ in this   │      │
    repo)               ▼      ▼
                    ┌─────────────────────┐
                    │  ros2_ws/src/        │
                    │  encoder_bridge      │  encoder_node, point_cloud_reconstructor
                    │  hmi_bridge          │  sensor orchestration + rosbag2 recorder
                    └──────────┬───────────┘
                               │ in-process rclpy node, /hmi_bridge/cmd
                               ▼
                    ┌─────────────────────┐
                    │  hmi/app.py          │  Flask dashboard, binds 0.0.0.0:3000
                    │  hmi/portal.py       │  captive-portal landing page (field AP)
                    └─────────────────────┘
                               ▲
                     wifi (home network or
                     the rig's own field AP)
```

The Pi runs Ubuntu 24.04 and ROS2 Jazzy. Four pieces do the work:

- **Lidar driver.** Hesai's ROS2 driver publishes the point cloud on `/velodyne_points` (the topic
  and frame names are kept for compatibility; the sensor is a Pandar). It is configured to stamp
  every point with the Pi's own clock, so no PTP or GPS time source is needed.
- **`encoder_bridge`.** Reads the Teensy's serial stream (`timestamp, angle, rpm`) and publishes
  the head angle on `/rotating_platform/joint_state` (stamped, used for deskew),
  `/rotating_platform/angle` and `/rotating_platform/velocity`. It also passes motor start/stop
  commands back to the Teensy.
- **`hmi_bridge`.** The backend. It launches the sensors, owns the rosbag2 recorder, and takes
  commands on `/hmi_bridge/cmd`.
- **`hmi/`.** A Flask dashboard on port 3000: sensor status, motor start/stop, record / verify /
  save / discard, a recordings browser with previews, and shutdown. It does not record directly;
  it sends commands to `hmi_bridge` over ROS2.

Because the lidar points and the encoder samples are stamped by the same clock, lining them up is
a plain interpolation. That shared clock is what makes the deskew work.

**Networking.** The Pi uses two separate networks. `eth0` is a small static subnet
(`192.168.3.100/24`) just for the lidar. `wlan0` carries the dashboard: at boot the scanner joins
a known Wi-Fi network if one is in range, and otherwise starts its own access point with a captive
portal that leads to the dashboard. Details: [docs/HARDWARE_SETUP.md](docs/HARDWARE_SETUP.md).

**Processing.** Scans are saved as rosbag2 (`.mcap`) files on the SSD.
`tools/offline_deskew_pandar.py` reads a bag, interpolates the head angle at each point's
timestamp, rotates the point back about the lidar's Y axis, and writes the finished cloud. The
geometry and timing are written up in [docs/DESKEW_CONTEXT.md](docs/DESKEW_CONTEXT.md).

```bash
pip install mcap mcap-ros2-support numpy
python tools/offline_deskew_pandar.py <bag_dir_or_mcap> [output.npz]
```

## VLP-16 head, cameras and colorization

The sections above describe the Hesai Pandar 40P scanner. This section is the
Velodyne VLP-16 variant: the same rotating head, a VLP-16 lying on its side, an
InnoMaker IMX296 camera and a cheap analog thermal core. The finished cloud can
be shown as camera grey (or colour) or as a thermal palette.

The Pandar firmware, dashboard and Hesai driver are unchanged. Use this path
when the lidar is a VLP-16.

### English

**What you get.** The head turns the VLP-16 through a vertical scan plane.
Each lidar point is rotated back by the head angle at the instant it was
measured. A hardware trigger fires the mono camera every 30° of head angle, so
each frame has an exact angle. Offline, the deskewed points are projected into
those frames and into the thermal frames. The PLY stores grey (or colour) and
heat on every point. The viewer key `T` switches between them.

**Bill of materials** (in addition to the printed head, Teensy 4.0, SimpleFOC
Mini, AS5600 motor and Pi 5 from the main BOM):

| Part | Role |
|---|---|
| Velodyne VLP-16, about 830 g | Lidar. Factory address `192.168.1.201`, UDP port 2368. |
| 12 V supply sized for the VLP-16 | The lidar's own power input. Check the label on your unit. |
| InnoMaker CAM-IMX296Mono-GS, 2.8 mm lens | Primary camera, MIPI CSI-2 on the Pi 5. |
| CAM-IMX296Color-GS | Optional later. Same trigger wiring. |
| N-MOSFET (2N7000 or similar), 100 Ω, 150 Ω, 10 kΩ | Trigger driver from Teensy pin 9 to camera J3. |
| 256×192 analog thermal core, 4 mm lens, CVBS | Relative heat. White-hot palette. |
| USB CVBS grabber (MS2109 or MS2130) | Digitises the thermal video. |
| Checkerboard on a stiff plate | IMX296 intrinsics. |
| Heated or foil checkerboard, contact thermometer | Thermal intrinsics and the two-point fit. |

The belt-drive motor option (7 pole pairs, 5:1) is the `teensy40_belt5`
firmware build. The direct-drive 4015 is `teensy40`.

**Wiring.**

- Lidar Ethernet to the Pi. Give the Pi an address on `192.168.1.0/24`. The
  existing Hesai subnet `192.168.3.0/24` does not match the VLP-16 factory
  address.
- Teensy USB to the Pi (`/dev/ttyTeensy` with the existing udev rule).
- Motor, driver and AS5600 as on the TeensyFOC carrier: PWM 2/3/4, enable 5,
  I2C 18/19.
- Camera trigger: Teensy pin 9 → MOSFET → camera J3. Full circuit, polarity
  and the direct-GPIO alternative: [docs/IMX296_TRIGGER.md](docs/IMX296_TRIGGER.md).
- IMX296 ribbon to a Pi 5 CSI port. CAM1 is I2C bus 4, CAM0 is bus 6.
- Thermal CVBS to the USB grabber. The udev rule
  `system/udev/99-lumirion-thermal.rules` names it `/dev/thermal_cvbs`.
- Mount both cameras on the rotating head, portrait, tilted up 15–20°. A
  camera on the fixed base sees only one direction. Why, and the 30° trigger
  spacing: [docs/IMX296_TRIGGER.md](docs/IMX296_TRIGGER.md).

**Build and flash.**

```bash
cd firmware/vlp16-head
pio run
pio run -e teensy40 -t upload          # or teensy40_belt5
```

Commands, pins and the serial protocol: [firmware/vlp16-head/README.md](firmware/vlp16-head/README.md).

**Run.**

```bash
sudo apt install -y ros-jazzy-velodyne ros-jazzy-velodyne-driver \
  ros-jazzy-velodyne-pointcloud ros-jazzy-camera-ros ros-jazzy-v4l2-camera \
  ros-jazzy-rosbag2-storage-mcap i2c-tools
pip3 install -r requirements.txt

cd ros2_ws
colcon build --packages-select encoder_bridge lumirion_vlp16
source install/setup.bash

sudo tools/imx296_trigger_mode.sh on --bus 4
ros2 launch lumirion_vlp16 vlp16_scanner.launch.py record:=true
# then, in another terminal:
ros2 topic pub --once /motor_cmd std_msgs/String "{data: 'k500'}"
ros2 topic pub --once /motor_cmd std_msgs/String "{data: 't30'}"
ros2 topic pub --once /motor_cmd std_msgs/String "{data: 'r'}"
```

Live deskew publishes `/scan/deskewed` and a merged cloud on `/scan/sweep`.
Colorization runs offline, on the recorded bag:

```bash
python3 tools/vlp16_bag_to_ply.py ~/bags/scan_YYYYMMDD_HHMMSS scan.ply
python3 tools/view_scan.py scan.ply
```

`T` toggles grey/RGB and thermal. `I` shows lidar intensity. Without a
display, `--export prefix` writes coloured PLYs.

**Calibrate** before trusting the colours. Order and commands:
[docs/CALIBRATION_VLP16.md](docs/CALIBRATION_VLP16.md). Thermal core settings:
[docs/THERMAL_CVBS.md](docs/THERMAL_CVBS.md). The rig file still contains
placeholder poses and placeholder intrinsics until you replace them.

**Tests, no hardware:**

```bash
pytest
cd firmware/vlp16-head && pio test -e native && pio run
```

### Українська

**Що виходить.** Голова крутить VLP-16, покладений на бік, тож площина скану
вертикальна. Кожну точку лідара повертають назад на кут голови в момент
вимірювання. Апаратний тригер знімає монокамеру кожні 30° — у кожного кадру є
точний кут. Офлайн точки проєктуються в ці кадри і в теплові кадри. У PLY на
кожній точці є сірий (або колір) і тепло. Клавіша `T` у переглядачі перемикає
їх.

**Комплектація** додатково до друкованої голови, Teensy 4.0, SimpleFOC Mini,
мотора з AS5600 і Pi 5:

| Деталь | Навіщо |
|---|---|
| Velodyne VLP-16, близько 830 г | Лідар. Заводська адреса `192.168.1.201`, UDP 2368. |
| Живлення 12 В під VLP-16 | Окремий вхід лідара. Звірте з написом на вашому блоці. |
| InnoMaker CAM-IMX296Mono-GS, об'єктив 2.8 мм | Основна камера, MIPI CSI-2 на Pi 5. |
| CAM-IMX296Color-GS | За бажанням пізніше. Та сама схема тригера. |
| N-MOSFET (2N7000 тощо), 100 Ω, 150 Ω, 10 kΩ | Тригер з піна 9 Teensy на J3 камери. |
| Аналогове теплове ядро 256×192, об'єктив 4 мм, CVBS | Відносне тепло. Палітра white hot. |
| USB-захоплювач CVBS (MS2109 або MS2130) | Оцифровує теплове відео. |
| Шахівниця на жорсткій пластині | Внутрішні параметри IMX296. |
| Нагріта шахівниця або фольга, контактний термометр | Теплові внутрішні параметри і двоточкова підгонка. |

Прямий привід 4015 — збірка `teensy40`. Ремінь 5:1 — збірка `teensy40_belt5`.

**Підключення.**

- Ethernet лідара до Pi. Адреса Pi має бути в `192.168.1.0/24`. Підмережа
  Hesai `192.168.3.0/24` не збігається із заводською адресою VLP-16.
- USB Teensy до Pi (`/dev/ttyTeensy`, наявне правило udev).
- Мотор, драйвер і AS5600 як на платі TeensyFOC: ШІМ 2/3/4, enable 5, I2C 18/19.
- Тригер камери: пін 9 Teensy → MOSFET → J3 камери. Схема, полярність і
  варіант з прямим GPIO: [docs/IMX296_TRIGGER.md](docs/IMX296_TRIGGER.md).
- Шлейф IMX296 в порт CSI на Pi 5. CAM1 — шина I2C 4, CAM0 — шина 6.
- CVBS тепловізора в USB-захоплювач. Правило
  `system/udev/99-lumirion-thermal.rules` дає ім'я `/dev/thermal_cvbs`.
- Обидві камери стоять на голові, що обертається, портретно, з нахилом угору
  15–20°. Камера на нерухомій базі бачить лише один напрямок. Пояснення і крок
  тригера 30°: [docs/IMX296_TRIGGER.md](docs/IMX296_TRIGGER.md).

**Збірка і прошивка.**

```bash
cd firmware/vlp16-head
pio run
pio run -e teensy40 -t upload          # або teensy40_belt5
```

Команди, піни і протокол: [firmware/vlp16-head/README.md](firmware/vlp16-head/README.md).
Для ремінної версії після вмикання поставте голову на мітку і надішліть `z`.

**Запуск.**

```bash
sudo apt install -y ros-jazzy-velodyne ros-jazzy-velodyne-driver \
  ros-jazzy-velodyne-pointcloud ros-jazzy-camera-ros ros-jazzy-v4l2-camera \
  ros-jazzy-rosbag2-storage-mcap i2c-tools
pip3 install -r requirements.txt

cd ros2_ws
colcon build --packages-select encoder_bridge lumirion_vlp16
source install/setup.bash

sudo tools/imx296_trigger_mode.sh on --bus 4
ros2 launch lumirion_vlp16 vlp16_scanner.launch.py record:=true
```

Далі в іншому терміналі: `k500` (кадри, поки голова стоїть), потім `t30`,
потім `r` — ті самі `ros2 topic pub` на `/motor_cmd`, що в англійському блоці.

Живий deskew публікує `/scan/deskewed` і зведену хмару `/scan/sweep`.
Розфарбування робиться офлайн із записаного bag:

```bash
python3 tools/vlp16_bag_to_ply.py ~/bags/scan_YYYYMMDD_HHMMSS scan.ply
python3 tools/view_scan.py scan.ply
```

`T` перемикає сірий/RGB і теплову палітру. `I` показує інтенсивність лідара.
Без екрана `--export prefix` записує розфарбовані PLY.

**Калібрування** до того, як довіряти кольорам. Порядок:
[docs/CALIBRATION_VLP16.md](docs/CALIBRATION_VLP16.md). Налаштування теплового
ядра: [docs/THERMAL_CVBS.md](docs/THERMAL_CVBS.md). У файлі rig лишаються
номінальні пози і внутрішні параметри, доки ви їх не заміните своїми.

Спочатку внутрішні параметри IMX296 по шахівниці, потім тепловізор по нагрітій
або фольгованій мішені, потім `T_lidar_cam` через
koide3/direct_visual_lidar_calibration, потім тепловізор відносно монокамери,
потім зсув часу тепловізора (`--estimate-thermal-offset`).

### Attribution

This VLP-16 path uses ideas and, where noted in the sources, arrangements from
MIT-licensed projects. Their licenses stay with them:

- [tthom289/vlp16-spin-controller](https://github.com/tthom289/vlp16-spin-controller):
  VLP-16 on its side, rotation about the lidar X axis, and the 5:1 belt motor option.
- [K0stIa/deskewstudio](https://github.com/K0stIa/deskewstudio) and
  [K0stIa/pointcloud-reconstruction](https://github.com/K0stIa/pointcloud-reconstruction):
  encoder deskew and merging a rotating-head scan into one cloud.
- The handheld `colorize_thermal.py` notes supplied with this task: pair each
  point with a nearby camera frame, hide occluded points with a z-buffer, and
  keep colour and temperature on the same point.
- [INNO-MAKER/cam-imx296raw-trigger](https://github.com/INNO-MAKER/cam-imx296raw-trigger):
  IMX296 trigger registers, I2C bus numbers and the XTR exposure timing.

The software in this repository is MIT. Everything under `hardware/` stays
CC BY-NC-SA 4.0. See [License](#license).

## Repo layout

```
Lumirion/
├── README.md                    this file
├── LICENSE                      MIT (software)
├── requirements.txt             Python packages for the dashboard and the VLP-16 tools
│
├── hardware/                    everything you build (CC BY-NC-SA 4.0)
│   ├── README.md                hardware overview and quick start
│   ├── LICENSE                  CC BY-NC-SA 4.0
│   ├── docs/
│   │   ├── BUILD_GUIDE.md       what it is, how it works, what goes into it
│   │   ├── Lumirion_Build_Guide.pdf
│   │   ├── ASSEMBLY.md          build stages and pre-power checks
│   │   ├── WIRING.md            power distribution, connectors, Teensy pins
│   │   └── images/              renders and diagrams
│   ├── bom/                     parts list with links, plus CSV
│   ├── cad/
│   │   ├── step/                printed parts, STEP
│   │   └── stl/                 printed parts, STL
│   └── electronics/
│       └── teensy-foc/          KiCad project, gerbers, BOM, STEP
│
├── firmware/
│   ├── teensy-foc/              Teensy 4.0 motor and encoder firmware (PlatformIO)
│   └── vlp16-head/              Teensy firmware for the VLP-16 head and camera trigger
│
├── ros2_ws/
│   ├── src/
│   │   ├── hmi_bridge/          ROS2 pkg: sensor launch orchestration, rosbag2 recorder
│   │   ├── encoder_bridge/      ROS2 pkg: Teensy encoder bridge, point cloud reconstructor
│   │   └── lumirion_vlp16/      ROS2 pkg: VLP-16 deskew, sweep merge, camera rig
│   └── hesai_config/            Pandar 40P launch file, config, numbered bring-up scripts
│
├── hmi/                         Flask web dashboard + captive-portal landing page
├── tools/                       offline processing (deskew, VLP-16 colorize, calibration, viewer)
├── system/                      what the OS needs wired up
│   ├── systemd/                 services: dashboard, bridge, portal, Wi-Fi mode
│   ├── network/                 lidar netplan, captive-portal DNS
│   ├── sysctl.d/                UDP buffer and reverse-path tuning for the lidar
│   ├── udev/                    stable names for the Teensy and the thermal grabber
│   └── sbin/                    boot-time Wi-Fi mode selector
│
└── docs/                        software docs
    ├── INSTALL.md               bring-up on a bare Pi 5
    ├── HARDWARE_SETUP.md        networking and platform geometry
    ├── DEPENDENCIES.md          OS, ROS2 and pinned third-party versions
    ├── DESKEW_CONTEXT.md        deskew geometry, timestamps, algorithm
    ├── CALIBRATION_VLP16.md     IMX296, thermal, lidar-camera poses, time offsets
    ├── IMX296_TRIGGER.md        camera trigger wiring, mounting, 30° spacing
    └── THERMAL_CVBS.md          analog thermal core settings and limits
```

## Getting started

1. **Read** the [build guide](hardware/docs/BUILD_GUIDE.md).
2. **Order** the parts from the [BOM](hardware/bom/README.md) and the bare
   [TeensyFOC board](hardware/electronics/teensy-foc/README.md).
3. **Print** the head top, head bottom and base from [hardware/cad/stl/](hardware/cad/stl/).
4. **Assemble and wire** it, following the build video, [ASSEMBLY.md](hardware/docs/ASSEMBLY.md)
   and [WIRING.md](hardware/docs/WIRING.md).
5. **Flash the Teensy** with the firmware in [firmware/teensy-foc/](firmware/teensy-foc/README.md).
6. **Install the software** on the Pi with [docs/INSTALL.md](docs/INSTALL.md).
7. **Scan.** Open `http://<pi-address>:3000`, start the motor, record, then run the deskew tool
   on the saved bag.

## What's *not* in this repo

- **Third-party drivers** (Hesai lidar driver + SDK; the IMU driver, optional
  and not needed for static-TLS scanning) — linked, not vendored. See
  `docs/DEPENDENCIES.md` for exact pinned commits.
- **ROS2 / Ubuntu itself** — installed per upstream instructions, see `docs/DEPENDENCIES.md`.
- **Recorded bag data** — that's the rig's output, not the software.
- **Vendor CAD models** (lidar, Pi, motor) — only the printed parts are published.

## Support this project

If Lumirion is useful to you, you can [leave a tip on Ko-fi](https://ko-fi.com/subterraneansystems).
Tips go toward parts and prototypes.

## License

Two licenses, split by folder:

| What | License |
|---|---|
| Software — everything outside `hardware/` | MIT — see `LICENSE` |
| Hardware — everything in `hardware/` (CAD, PCB, BOM, build guide) | CC BY-NC-SA 4.0 — see `hardware/LICENSE` |

Third-party components under `docs/DEPENDENCIES.md` keep their own licenses.
