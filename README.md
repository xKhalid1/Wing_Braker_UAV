# Wingbreaker — autonomous counter-UAV interceptor

<p align="center">
  <picture>
    <img src="docs/takeoff.gif" alt="Wingbreaker fixed-wing taking off in Gazebo" width="720">
  </picture>
</p>

<p align="center">
  <a href="https://docs.ros.org/en/humble/"><img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white"></a>
  <a href="https://px4.io/"><img alt="PX4 SITL" src="https://img.shields.io/badge/PX4-SITL-0084BF"></a>
  <a href="https://gazebosim.org/"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113"></a>
  <a href="https://www.python.org/"><img alt="Python 3.10" src="https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white"></a>
  <a href="LICENSE"><img alt="License: Apache-2.0" src="https://img.shields.io/badge/License-Apache_2.0-blue"></a>
</p>

An autonomous **fixed-wing** interceptor that patrols an area, spots intruder
drones with an onboard YOLO model, holds a safe standoff orbit around the
target, aims a 2-axis nose turret, and executes an interception **after an
approval gate** (human, LLM, or auto). Runs end-to-end in simulation on
**ROS 2 Humble + PX4 SITL + Gazebo Harmonic**, with a real-aircraft bill of
materials in [`hardware/HARDWARE.md`](hardware/HARDWARE.md).

> ### ⚠️ Research and simulation project
> The engagement stage is a **simulated launcher** — there is no weapon code
> here. Even so, autonomous counter-UAV systems are tightly regulated: flying
> an interceptor, jamming, or firing at another aircraft is illegal in most
> jurisdictions without an authorisation you almost certainly do not have.
> Use this repo to study perception, pursuit guidance, and approval gating;
> take anything beyond SITL through your local aviation authority, your
> institution's review board, and a lawyer. You are responsible for how you
> use it.

---

## Contents

- [What it does](#what-it-does)
- [Demo](#demo)
- [How it works](#how-it-works)
- [Repository layout](#repository-layout)
- [Packages and nodes](#packages-and-nodes)
- [Requirements](#requirements)
- [Install](#install)
- [Run](#run)
- [Configuration](#configuration)
- [Interfaces](#interfaces-topics-services-actions)
- [Detection model](#detection-model)
- [Night operations](#night-operations)
- [Hardware](#hardware)
- [Simulation assets](#simulation-assets)
- [Project status: verified vs. not](#project-status-verified-vs-not)
- [Troubleshooting](#troubleshooting)
- [Documentation](#documentation)
- [License and credits](#license-and-credits)

---

## What it does

A patrol → detect → lock → decide → engage loop, with the aircraft flying the
whole time:

1. **PATROL** — cycles GPS waypoints on the runway world.
2. **DETECT** — YOLO finds a drone in the turret camera and the detector turns
   the pixel box into a lat/lon/alt estimate (monocular, refined by the laser
   rangefinder when it has a fresh return).
3. **LOCK** — the brain *does not fly at the intruder*. A fixed wing would
   overshoot and collide, so it rendezvouses on a **100 m standoff circle** and
   orbits it, nose pointed in, while the turret tracks.
4. **DECISION** — approval gate: `human` (dashboard button or service call),
   `llm` (separate approver node), or `auto`.
5. **ENGAGE** — simulated fire, then an `InterceptReport` with the target's
   coordinates goes to the dashboard.
6. **REPORT → PATROL** — cooldown, resume waypoints.

Two design rules matter more than the rest of the code:

- **One target per lock.** Once locked, the mission never switches drones.
  Detections are only accepted inside a growing `associate_radius_m` gate, so
  the turret cannot snap to a second aircraft mid-engagement.
- **No goal is ever sent to the intruder's position.** Every LOCK/DECISION
  goal is a rendezvous or tangent point on the standoff circle.

## Demo

| Takeoff | Detection in flight |
|---|---|
| ![takeoff](docs/takeoff.gif) | ![detection](docs/detection.gif) |

Real-world detector sanity check — the bundled weights finding the quadcopter
from a ground camera at close range, daylight only:

<p align="center">
  <img src="docs/real_detection.png" alt="YOLO detecting a quadcopter on a real ground camera" width="520">
</p>

## How it works

![System architecture](docs/architecture.png)

![Mission flow](docs/mission_flow.png)

The perception → decision → execution split is deliberate: perception publishes
estimates, decision owns the state machine and the approval gate, and execution
owns MAVSDK and the (simulated) effectors. Only the brain talks to both sides.

```
camera (nose turret) --gz bridge--> /camera/image_raw
        |
        v
detector  (YOLO + laser range fusion)
        |  IntruderDetection (lat/lon/alt/confidence/range/bearing)
        v
brain     PATROL -> LOCK (rendezvous + standoff orbit) -> DECISION -> ENGAGE -> REPORT -> PATROL
        |             |
        |             |-- approval_mode: human -> /request_interception (dashboard / CLI)
        |             |-- approval_mode: llm   -> intercept_llm (separate node, mock policy default)
        v             v
engagement_node (simulated launcher) -> InterceptReport -> web_dashboard :8080
```

`rqt_graph` should look like this (hide parameter services for readability):

```
                 /detections          /safe_to_fly  /battery_level
   [detector] ────────────────▶ [brain] ◀────────────────────── [safety_node]
       ▲                           │  │
       │                           │  └── /fly_to_gps (action) ──▶ [flight_node]── MAVSDK ──▶ PX4 SITL :14540
       │ /vehicle_status           │                                     │
       │  (from flight_node)       ├── /fire (srv) ──▶ [engagement_node] │
       │                           │                                     │
       └───────────────────── [web_dashboard] ◀── /mission_state ─────┘│
              ▲                    ▲      /intercept_reports            │
              │                    └── /request_interception (srv) ◀────┘
     /camera/image_raw                (Approve button / intercept_llm / CLI)
       (gz bridge ◀─ turret camera)
```

## Repository layout

```
.
├── wingbreaker_interfaces/     ROS 2 msgs, action, service (single source of truth)
├── wingbreaker_uav/            the stack: nodes, config, launch, scripts
│   ├── wingbreaker_uav/        brain, detector, tracker, flight, safety, engagement, LLM approver, dashboard
│   ├── config/                 uav.yaml (SITL) and pi_mode.yaml (Pi camera mode)
│   ├── launch/                 wingbreaker.launch.py, pi_mode.launch.py, qgc_novnc.launch.py
│   └── scripts/                intruder_sim.py, novnc_bridge.py
├── sim/                        Gazebo models, worlds, PX4 airframe (+ sim/README.md)
├── hardware/HARDWARE.md        real-aircraft BOM and build checklist
├── docs/                       diagrams, demo media, technical briefing PDF
├── thirdparty/                 vendored noVNC (QGC-in-browser)
└── yolo26n_DroneDetection.pt   bundled detector weights
```

## Packages and nodes

| Package | Contents |
|---|---|
| `wingbreaker_interfaces` | `FlyToGPS.action`, `IntruderDetection`, `VehicleStatus`, `MissionState`, `InterceptReport`, `RequestInterception.srv` |
| `wingbreaker_uav` | all nodes below + launch files, configs, scripts |

| Node | Role |
|---|---|
| `brain` | mission supervisor and state machine; the only approval gate |
| `detector` | YOLO inference, pixel → GPS estimate, laser/turret fusion |
| `tracker_node` | aims the nose turret at the locked target; publishes aim feedback |
| `flight_node` | MAVSDK gateway: telemetry out, `FlyToGPS` action in |
| `safety_node` | battery watchdog → `/safe_to_fly` |
| `engagement_node` | simulated launcher; `authorize` + `fire` services |
| `intercept_llm` | LLM approver (mock / Ollama / OpenAI-compatible / Anthropic) |
| `web_dashboard` | local dashboard and approval UI on port 8080 |
| `pi_bridge` | Raspberry Pi camera mode: MJPEG + JSON detections → ROS topics |
| `wait_for_topic` | launch helper that gates nodes on a topic appearing |
| `novnc_bridge.py` | QGC in the browser via xvfb + x11vnc + noVNC |
| `intruder_sim.py` | spawns and moves the scripted intruder drone |

## Requirements

- **Ubuntu 22.04** (ROS 2 Humble target)
- **ROS 2 Humble** desktop
- **PX4-Autopilot** checkout built with Gazebo support (see
  [`sim/README.md`](sim/README.md) for the copy-first rule before touching the
  PX4 tree)
- **Gazebo Harmonic** (`gz sim`)
- **Python 3.10** with `mavsdk`, `ultralytics`, `opencv-python`, `numpy`,
  `cv_bridge`
- Optional: NVIDIA GPU for real-time inference (a T4 runs the detector at
  15 inf/s with `frame_stride: 2`)
- Optional, QGC-in-browser only: `xvfb`, `x11vnc`, `websockify`

Night mode needs nothing extra — it is a world file plus a detector flag.

## Install

```bash
git clone https://github.com/xKhalid1/Wing_Braker_UAV.git ~/UAV_Project
cd ~/UAV_Project

source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y   # if you have rosdep set up
pip install mavsdk ultralytics        # detector + vehicle gateway (if missing)

colcon build
source install/setup.bash
```

The launch file expects the PX4 checkout and its Gazebo model tree to be in the
usual places; paths and the copy-first procedure are documented in
[`sim/README.md`](sim/README.md).

## Run

```bash
# full stack: gz world + PX4 + camera bridge + all nodes + intruder drone
ros2 launch wingbreaker_uav wingbreaker.launch.py

# dashboard
#   http://localhost:8080   mission state, telemetry, camera, detections,
#                           intercept reports, Approve button, QGC tab
```

| Launch argument | Default | Values / effect |
|---|---|---|
| `intruder_mode` | `static` | `static` (parked target), `flying`, `none` |
| `approval_mode` | `human` | `human`, `llm`, `auto` |
| `run_llm` | `false` | start the `intercept_llm` node (with `approval_mode:=llm`) |
| `with_qgc` | `false` | start the noVNC QGC bridge and light up the dashboard tab |
| `world` | `runway_world` | `runway_world`, `runway_world_night` |
| `night` | `false` | hint that flips detector/dashboard night vision |
| `headless` | `true` | run Gazebo without rendering until you need it (saves GPU) |
| `laser_enabled` | `true` | bridge the forward laser rangefinder |

Common runs:

```bash
# parked target, watch the full loop
ros2 launch wingbreaker_uav wingbreaker.launch.py intruder_mode:=static

# let the LLM approve (mock policy by default, no API key needed)
ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true

# night world with the IR illuminator and CLAHE-enhanced detection
ros2 launch wingbreaker_uav wingbreaker.launch.py world:=runway_world_night night:=true

# QGC in the browser, standalone or with the stack
ros2 launch wingbreaker_uav qgc_novnc.launch.py    # http://localhost:6080/vnc.html
ros2 launch wingbreaker_uav wingbreaker.launch.py with_qgc:=true

# no Gazebo at all: Raspberry Pi serves camera + detections over HTTP
ros2 launch wingbreaker_uav pi_mode.launch.py pi_host:=192.168.1.42
```

## Configuration

Everything lives in [`wingbreaker_uav/config/uav.yaml`](wingbreaker_uav/config/uav.yaml);
no code edits are needed for normal tuning. The values that change behaviour
most:

| Key | Default | What it controls |
|---|---|---|
| `brain.waypoints`, `brain.patrol_alt` | Zurich area, 65 m | patrol route (replace with your area) |
| `brain.detection_conf_threshold` | `0.65` | confidence needed to enter LOCK |
| `brain.detection_debounce` | `3` | consecutive frames above threshold before locking |
| `brain.standoff_radius_m` | `100` | target orbit radius — the safety distance |
| `brain.associate_radius_m` / `assoc_growth_mps` | `60` / `5` | target-binding gate after lock |
| `brain.target_lost_s` | `8` | dropouts longer than this abort the lock |
| `detector.model_path` | `yolo26n_DroneDetection.pt` | weights file |
| `detector.target_classes` | `["drone"]` | class names to accept |
| `detector.frame_stride` | `2` | run YOLO every Nth frame |
| `detector.night_mode` | `true` | CLAHE/gamma enhancement on inference frames |
| `tracker_node.max_yaw_rad` | `2.0` | turret side-look limit while orbiting |

Full parameter reference: [docs/CONFIGURATION.md](docs/CONFIGURATION.md).

## Interfaces (topics, services, actions)

| Kind | Name | Type | Producer → consumer |
|---|---|---|---|
| topic | `/camera/image_raw` | `sensor_msgs/Image` | gz bridge → detector, dashboard |
| topic | `/thermal/image_raw` | `sensor_msgs/Image` | gz bridge → dashboard |
| topic | `/laser/scan` | `sensor_msgs/LaserScan` | gz bridge → detector |
| topic | `/detections` | `IntruderDetection` | detector → brain, tracker, dashboard, LLM |
| topic | `/locked_target` | `IntruderDetection` | brain → tracker (the only target authority) |
| topic | `/mission_state` | `MissionState` | brain → dashboard, tracker, LLM |
| topic | `/vehicle_status` | `VehicleStatus` | flight_node → everyone |
| topic | `/intercept_reports` | `InterceptReport` | brain → dashboard |
| topic | `/safe_to_fly`, `/battery_level` | `Bool`, `Float32` | safety_node → brain |
| topic | `/tracker/turret_yaw`, `/tracker/turret_pitch` | `Float64` | tracker → gz turret joints |
| action | `/fly_to_gps` | `FlyToGPS` | brain → flight_node |
| service | `/request_interception` | `RequestInterception` | dashboard / LLM / CLI → brain |
| service | `/fire`, `/authorize` | `Trigger` | brain → engagement_node |

Message fields and the state machine are documented in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Detection model

`detector` reads `model_path` from `config/uav.yaml`. The repo ships
`yolo26n_DroneDetection.pt` (nano, single `drone` class) and runs it live
(`use_simulated: false`). Swapping in your own weights:

1. Drop the `.pt` into the repo root.
2. Set `detector.model_path` to that filename.
3. Set `detector.target_classes` to your class names, and
   `detector.use_simulated: false` if it is not already.

**Provenance of the bundled weights:** trained on Roboflow on close-range
daylight drone photos, validated only against a real drone from a static
ground camera. Airborne detection at range and night operation are outside its
training conditions — that, not the pipeline, is the current binding
constraint (see [status](#project-status-verified-vs-not)).

## Night operations

- World: `runway_world_night` (moonlight 0.12, dark sky, shadows off).
- Onboard IR illuminator, always on, 120 m range.
- `detector.night_mode: true` applies CLAHE + gamma to inference frames only
  (the dashboard feed stays untouched).
- Dashboard camera panel → **Thermal** toggle shows the live 320×256 FLIR feed.

## Hardware

The real-aircraft BOM, confirmed parts, and build checklist are in
[`hardware/HARDWARE.md`](hardware/HARDWARE.md): Pixhawk 6C, FlyCat i-Rotor
5010-760KV motors, 40 A OPTO ESCs, 4S LiPo, SiK 915 MHz telemetry, FlySky
receiver, plus the still-open rows (airframe, pitot, companion computer,
sensor payload).

Note the honest caveat in that file: the *bench* hardware was validated on a
**quadcopter**, while the project itself targets a **fixed-wing** airframe.

## Simulation assets

In [`sim/`](sim/) — see [`sim/README.md`](sim/README.md) for the
copy-first rule and the sensor budget:

- `models/zam_uav_v2` — Reaper-style fixed wing with IMU, baro, mag, GPS,
  airspeed, and the 2-axis nose turret (RGB 1280×720, FLIR 640×512, 3-ray laser
  rangefinder, IR illuminator).
- `models/intruder_x500` — quad intruder moved kinematically.
- `airframes/4031_gz_zam_uav_v2` — PX4 airframe recipe.
- `worlds/runway_world.sdf`, `runway_world_night.sdf` — day and night.

## Project status: verified vs. not

Stated plainly, because half of a simulation project's value is knowing which
half works.

| Area | Status |
|---|---|
| PX4 SITL + Gazebo + camera bridge + all nodes running | ✅ verified |
| Turret aiming, 2-axis travel, laser/IR publishing | ✅ verified |
| Standoff-orbit rendezvous and tangent waypoint streaming | ✅ verified |
| Target binding, dropout hold, target-lost recovery | ✅ verified |
| Human and LLM approval gates, report publishing | ✅ verified |
| Dashboard, camera/thermal feeds, QGC tab | ✅ verified |
| **Detector picking the intruder out of the sky** | ❌ **not verified** |
| Real-aircraft flight | ❌ not attempted |

**Known limitation (target perception).** In the sim the detector locks onto
scenery rather than the intruder. At 15–60 m the 0.5 m drone is a 1–2 px speck
through the 2.0 rad lens, the aircraft's own nose and prop enter the top of
frame at high turret pitch, and the laser never centre-gates, so `range_m`
falls back to `assume_range_m`. Everything downstream of perception works;
perception is the open problem. Documented in detail in
[`sim/README.md`](sim/README.md) and on the dashboard's status panel.

Paths out: fly the intruder closer/larger, mask own-structure or clamp up
pitch, add a thermal-confirmation gate, add monocular size ranging, or retrain
on airborne-at-range imagery.

## Troubleshooting

Quick fixes for the common failures (no Gazebo window, PX4 never attaches,
camera topic silent, turret not moving, dashboard 8080 busy, LLM timeouts) are
in [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).

## Documentation

| Document | What is in it |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | nodes, state machine, every topic/service/action, message fields |
| [docs/CONFIGURATION.md](docs/CONFIGURATION.md) | full parameter reference for `uav.yaml` and `pi_mode.yaml` |
| [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | failure modes and fixes |
| [hardware/HARDWARE.md](hardware/HARDWARE.md) | real-aircraft BOM and build checklist |
| [sim/README.md](sim/README.md) | sim assets, copy-first rule, sensor budget |
| [docs/Wingbreaker_Technical_Briefing.pdf](docs/Wingbreaker_Technical_Briefing.pdf) | one-page technical briefing |

## License and credits

**License:** Apache-2.0 — see [LICENSE](LICENSE).

**Upstream:** this repo is a fork of
[Ziyadalshrani507/Wing_Braker_UAV](https://github.com/Ziyadalshrani507/Wing_Braker_UAV)
and has since diverged: nose turret replacing the gimbal, standoff orbit,
target binding, night ops, LLM approver, QGC-in-browser, and the hardware BOM.
The simulation airframe is derived from the PX4 `zam_uav_v2` model; the
intruder quad is derived from the PX4 X500 model, which carries its own
license in `sim/models/intruder_x500_base/LICENSE`. noVNC is vendored under
`thirdparty/` with its upstream licenses intact.

**Author:** [xKhalid1](https://github.com/xKhalid1)
