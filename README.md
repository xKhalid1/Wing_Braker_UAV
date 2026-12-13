# Wingbreaker — autonomous counter-UAV interceptor

<p align="center">
  <img src="docs/takeoff.gif" alt="Wingbreaker fixed-wing taking off in Gazebo" width="720">
</p>

<p align="center">
  <a href="https://docs.ros.org/en/humble/"><img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white"></a>
  <a href="https://px4.io/"><img alt="PX4 SITL" src="https://img.shields.io/badge/PX4-SITL-0084BF"></a>
  <a href="https://gazebosim.org/"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113"></a>
  <a href="LICENSE"><img alt="License: Apache-2.0" src="https://img.shields.io/badge/License-Apache_2.0-blue"></a>
</p>

A fixed-wing UAV that patrols an area, detects intruder drones with an onboard
YOLO model, holds a 100 m standoff orbit around the target, keeps it framed
with a 2-axis nose turret, and executes an interception after an approval gate.
Runs on ROS 2 Humble + PX4 SITL + Gazebo Harmonic.

**Status: the mission logic works, the perception does not.** Guidance, the
standoff orbit, turret aiming, target binding, and both approval paths are
exercised in SITL. The detector is not: at 15–60 m a 0.5 m drone is a 1–2 px
speck through the turret's 2.0 rad lens, so it locks onto scenery instead.
Everything downstream of perception is functional, and perception is the open
problem. Details and measurements in [sim/README.md](sim/README.md#limitation-target-perception).

The engagement stage is a simulated launcher; there is no weapon code here.
Autonomous counter-UAV flight is heavily regulated — flying an interceptor, or
interfering with another aircraft, is illegal in most jurisdictions without an
authorisation. Treat this as a study of perception, pursuit guidance, and
approval gating.

Fork of [Ziyadalshrani507/Wing_Braker_UAV](https://github.com/Ziyadalshrani507/Wing_Braker_UAV).
Since diverging: nose turret replacing the gimbal, standoff-orbit guidance,
single-target binding, night operations, an LLM approval node, QGC in the
browser, and the hardware BOM.

## What it does

1. **Patrol** — cycles GPS waypoints over the runway.
2. **Detect** — YOLO on the turret camera; the pixel box becomes a lat/lon/alt
   estimate, refined by the laser rangefinder when it has a fresh return.
3. **Lock** — the aircraft does not fly at the intruder. A fixed wing would
   overshoot, so it rendezvouses on a 100 m standoff circle and orbits, nose in,
   while the turret tracks.
4. **Decide** — approval by a human on the dashboard, by the LLM node, or
   automatically in `auto` mode.
5. **Engage and report** — simulated fire, then an `InterceptReport` with the
   target's coordinates to the dashboard, and back to patrol.

Two rules shape the guidance. Once locked, the mission never switches targets,
so a second drone cannot steal the turret. And no goal is ever sent to the
intruder's own position — every LOCK and DECISION goal is a rendezvous or
tangent point on the standoff circle.

## Demo

![Detection and tracking in the runway world](docs/detection.gif)

The turret and the orbit in this clip behave as intended. The detection box is
not reliably the intruder; see the status note above.

The bundled weights on a real quadcopter, from a static ground camera at close
range, daylight:

<p align="center">
  <img src="docs/real_detection.png" alt="YOLO detecting a quadcopter from a ground camera" width="480">
</p>

## Quick start

```bash
git clone https://github.com/xKhalid1/Wing_Braker_UAV.git ~/UAV_Project
cd ~/UAV_Project
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

ros2 launch wingbreaker_uav wingbreaker.launch.py headless:=false
```

Nothing else is installed yet on a fresh machine: [docs/INSTALL.md](docs/INSTALL.md)
covers Gazebo Harmonic, PX4 at `~/PX4-Autopilot`, the airframe and model copy
into the PX4 tree, and the Python dependencies. The launch fails without them.

Expect a Gazebo window with the aircraft on the runway, PX4 output about 10 s
later (the launch delays it so PX4 attaches to the running server), and the
dashboard at <http://localhost:8080> showing `PATROL`.

| Launch argument | Default | Effect |
|---|---|---|
| `intruder_mode` | `static` | `static` (parked target), `flying`, `none` |
| `approval_mode` | `human` | `human`, `llm`, `auto` |
| `run_llm` | `false` | start the approver node (with `approval_mode:=llm`) |
| `world` | `runway_world` | `runway_world`, `runway_world_night` |
| `night` | `false` | night vision in the detector and dashboard |
| `headless` | `true` | Gazebo without a window; `false` to watch |
| `with_qgc` | `false` | QGC in the browser via noVNC |
| `laser_enabled` | `true` | bridge the laser rangefinder |

No local install? The container carries ROS, Gazebo, PX4, and the Python
dependencies:

```bash
docker compose up --build     # then http://localhost:8080
```

Linux hosts only — Docker cannot give a container host networking on macOS, and
the GPU path through WSL2 is not reliable enough for the camera sensor. See
[docs/DOCKER.md](docs/DOCKER.md).

```bash
# parked target, watch the whole loop
ros2 launch wingbreaker_uav wingbreaker.launch.py intruder_mode:=static headless:=false

# LLM approval, mock policy by default, no API key needed
ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true

# night world, IR illuminator, CLAHE-enhanced inference
ros2 launch wingbreaker_uav wingbreaker.launch.py world:=runway_world_night night:=true

# no Gazebo at all: a Raspberry Pi serves camera frames and detections over HTTP
ros2 launch wingbreaker_uav pi_mode.launch.py pi_host:=192.168.1.42
```

## Hardware

| Component | Spec |
|---|---|
| Flight controller | Pixhawk 6C (FMUv6C: STM32H743, dual IMU, 16 PWM), running PX4 |
| GNSS + compass | Holybro module with its own compass, mast-mounted |
| Safety switch | Arm/disarm switch and buzzer on the IO coprocessor |
| Motors | 4× FlyCat i-Rotor 5010, 760 KV, 2–6S, 14–16 in props |
| ESCs | 4× Readytosky 40 A OPTO, BLHeli_S class — no BEC, so no 5 V from the ESC |
| Battery | 4S1P LiPo, 14.8 V, ≈5200 mAh (76.96 Wh) |
| Telemetry | Holybro SiK, 915 MHz, 500 mW, MAVLink |
| RC link | FlySky FS-iA6B, AFHDS 2A, 6 ch, SBUS — independent manual override |
| Nose turret | 2-axis co-aimed pod, yaw ±2.9 rad, pitch ±1.1 rad, 0.40 kg carriage |
| RGB camera | 1280×720 @ 30 Hz, HFOV 114.6°, the detector's input |
| Thermal camera | 640×512 @ 30 Hz, HFOV 1.4 rad, dashboard feed and night confirmation |
| Laser rangefinder | 3-ray fan, ±0.01 rad, 2–400 m @ 30 Hz, gated to 2–380 m in the detector |
| IR illuminator | Always-on spot light, 120 m range |
| Ground station | QGC on a laptop or tablet over the SiK link, or the in-browser tab |

The confirmed configuration is a multirotor testbed; the aircraft the software
targets is a fixed wing, and the simulation is the reference for its behaviour.
Full spec, sizing rationale, and the sim-to-real mapping:
[hardware/HARDWARE.md](hardware/HARDWARE.md).

## Configuration

Everything lives in [`wingbreaker_uav/config/uav.yaml`](wingbreaker_uav/config/uav.yaml);
no code edits for normal tuning.

| Key | Default | What it controls |
|---|---|---|
| `brain.standoff_radius_m` | `100` | target orbit radius — the keep-away distance |
| `brain.detection_conf_threshold` | `0.65` | confidence needed to enter LOCK |
| `brain.approval_mode` | `human` | `human`, `llm`, `auto` |
| `detector.model_path` | `yolo26n_DroneDetection.pt` | weights, loaded from the repo root |
| `detector.frame_stride` | `2` | run YOLO every Nth frame |
| `tracker_node.gz_model` | `zam_uav_v2_0` | must match PX4's spawned instance name |

Full parameter reference, including the LLM provider table:
[docs/CONFIGURATION.md](docs/CONFIGURATION.md).

**On the bundled weights:** trained on Roboflow on close-range daylight drone
photos (nano, single `drone` class), validated only against a real drone from a
static ground camera. Airborne detection at range and low light are outside
training conditions.

## Documentation

- [docs/INSTALL.md](docs/INSTALL.md) — environment setup and first run
- [docs/DOCKER.md](docs/DOCKER.md) — container image, host networking, GUI profile
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — nodes, state machine, every topic/service/action, guidance logic
- [docs/CONFIGURATION.md](docs/CONFIGURATION.md) — full parameter reference
- [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) — failure modes and fixes
- [hardware/HARDWARE.md](hardware/HARDWARE.md) — components, rationale, sim mapping
- [sim/README.md](sim/README.md) — models, worlds, sensor budget, perception limitation
- [docs/Wingbreaker_Technical_Briefing.pdf](docs/Wingbreaker_Technical_Briefing.pdf) — one-page briefing

## License and credits

Apache-2.0 — see [LICENSE](LICENSE).

The simulation airframe derives from the PX4 `zam_uav_v2` model; the intruder
quad derives from the PX4 X500 model, which carries its own license in
`sim/models/intruder_x500_base/LICENSE`. noVNC is vendored under `thirdparty/`
with upstream licenses intact.

Built by [xKhalid1](https://github.com/xKhalid1).
