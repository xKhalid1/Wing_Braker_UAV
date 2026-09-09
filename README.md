# UAV Project - Drone Detector & Interceptor

Autonomous fixed-wing UAV that patrols an area, detects intruder drones with a
YOLO camera model, chases and locks onto them, and executes interception after
an approval step (human or LLM). Built on ROS 2 Humble + PX4 SITL + Gazebo.
---

## Architecture

```
camera (zam_uav_v2 gimbal) --gzbridge--> /camera/image_raw
        |
        v
detector  (YOLO, model_path from config; simulated mode until trained .pt lands)
        |  IntruderDetection (lat/lon/alt/confidence)
        v
brain     PATROL -> LOCK/CHASE (fly + orbit) -> DECISION -> ENGAGE -> REPORT -> PATROL
        |             |
        |             |-- approval_mode: human -> /request_interception (dashboard/CLI)
        |             |-- approval_mode: llm   -> intercept_llm.py (separate node, mock default)
        v             v
engagement_node (simulated missile launcher) -> InterceptReport -> web_dashboard :8080
```

## Packages

| Package | Contents |
|---|---|
| `wingbreaker_interfaces` | `FlyToGPS.action`, `IntruderDetection`, `VehicleStatus`, `MissionState`, `InterceptReport` msgs, `RequestInterception.srv` |
| `wingbreaker_uav` | brain, flight_node, safety_node, engagement_node, detector, intercept_llm, web_dashboard, wait_for_topic + scripts (`novnc_bridge.py`, `intruder_sim.py`) |

## Quick start

```bash
cd ~/UAV_Project
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# full stack: PX4 + Gazebo + camera bridge + all nodes + intruder drone
ros2 launch wingbreaker_uav wingbreaker.launch.py

# options
ros2 launch wingbreaker_uav wingbreaker.launch.py intruder_mode:=static   # parked target
ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true

# optional: QGC in browser via noVNC (needs xvfb + x11vnc installed)
ros2 launch wingbreaker_uav qgc_novnc.launch.py
# then open http://localhost:6080/vnc.html or use the QGC tab on the dashboard

# ...or start it together with the stack (dashboard QGC tab lights up):
ros2 launch wingbreaker_uav wingbreaker.launch.py with_qgc:=true

# LLM approver (mock default; local Ollama needs no key):
ros2 launch wingbreaker_uav wingbreaker.launch.py approval_mode:=llm run_llm:=true
# providers via config: mock | ollama | openai (any OpenAI-compatible API)
#   | anthropic. Errors fall back to the mock safety policy so the mission
#   never deadlocks.
#
# OpenAI-compatible endpoints (provider=openai + openai_base_url + api_key_env):
# | Who | openai_base_url | model example | key var |
# |---|---|---|---|
# | OpenAI | https://api.openai.com/v1 | gpt-4o-mini | OPENAI_API_KEY |
# | DeepSeek 🇨🇳 | https://api.deepseek.com | deepseek-chat | DEEPSEEK_API_KEY |
# | Alibaba Qwen 🇨🇳 | https://dashscope.aliyuncs.com/compatible-mode/v1 | qwen-plus | DASHSCOPE_API_KEY |
# | Zhipu GLM 🇨🇳 | https://open.bigmodel.cn/api/paas/v4 | glm-4 | ZHIPU_API_KEY |
# | Moonshot/Kimi 🇨🇳 | https://api.moonshot.cn/v1 | moonshot-v1-8k | MOONSHOT_API_KEY |
# | OpenRouter (many) | https://openrouter.ai/api/v1 | e.g. deepseek/deepseek-chat | OPENROUTER_API_KEY |
# | Groq / Together / Mistral | their /v1 URL | mixtral-8x7b etc. | their key var |
# | Ollama local | http://localhost:11434/v1 | llama3.1:8b | any non-empty var |
# | vLLM / LM Studio self-host | http://host:port/v1 | your model id | any non-empty var |
# (Base URLs change; confirm in each provider's docs. Harnesses like opencode
#  or OpenChamber are agent frameworks, NOT model APIs — they work if/when put
#  behind an OpenAI-compatible gateway such as LiteLLM proxy, OpenRouter, or
#  Ollama; there is no direct "opencode provider" to wire.)

# night ops (real FLIR + IR illuminator + CLAHE-enhanced detection + moonlight):
#   1. set detector night_mode: true in config/uav.yaml (or pass at runtime)
#   2. ros2 launch wingbreaker_uav wingbreaker.launch.py world:=runway_world_night
#   3. dashboard camera panel -> "Thermal" toggle = live 320x256 FLIR feed
```

## New in REMASTERED

- **Pause + face + laser lock**: on intruder detection the brain cancels the
  patrol goal (mission paused), yaws the nose onto the bearing
  (`FlyToGPS.yaw_deg`), and keeps facing it while orbiting in DECISION.
  The nose 1-beam laser (2–400 m @ 10 Hz, see `sim/README.md`) feeds the
  detector: GPS + altitude are computed from the *measured* slant range
  (`IntruderDetection.range_m/bearing_deg/laser_locked`, shown on the
  dashboard). The `tracker_node` aims the gimbal yaw/pitch at the target.
- **Night vision**: `runway_world_night` (moonlight) + onboard IR spotlight
  + `detector night_mode` CLAHE/gamma enhancement (inference frames only).
- **QGC tab**: `with_qgc:=true` launches the noVNC bridge with the stack;
  the dashboard auto-shows the QGC tab when `:6080` answers.
- **Sim stays smooth**: laser is 1x1 CPU (not GPU), one extra light, no new
  plugins; `headless:=true` (default) for tuning. Original model SDF kept at
  `sim/models/zam_uav_v2/model.sdf.orig`; `~/PX4-Autopilot` untouched.

Dashboard: **http://localhost:8080** - mission state, telemetry, camera feed,
detections, intercept reports, Approve button (human mode), QGC tab (when
novnc_bridge is running).

## Node graph (what `rqt_graph` should look like)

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
       (gz bridge ◀─ gimbal camera)
```

Tips for a readable `ros2 run rqt_graph`: hide parameter services (Nodes ▸
Hide: Services), group by node, and you should see exactly the edges above -
one publisher per arrow source, no orphans (engagement_node shows as an
isolated circle because it only exposes services).

## Detection model

`detector` reads `model_path` from `config/uav.yaml`. It ships with the stock
`yolov8n.pt` placeholder and `use_simulated: true` so the full pipeline runs
before your trained weights exist. To go live:

1. Copy your trained drone-detection `.pt` into this folder.
2. In `config/uav.yaml` set `detector.model_path` to its filename,
   `target_classes: ["drone"]` (adjust to your class name),
   `use_simulated: false`.

## Interception flow

1. Detector publishes an intruder above `detection_conf_threshold`.
2. Brain abandons patrol, flies to the target (LOCK), orbits it.
3. Approval:
   - `human`: click **Approve** on the dashboard or call the service from CLI
   - `llm`: the separate `intercept_llm` node decides (mock policy by default;
     wire a real provider in `_ask_llm`)
   - `auto`: engage immediately
4. Engagement fires (simulated), brain publishes `InterceptReport`
   (detected / intercepted flags, location, lat, lon, alt) shown on the
   dashboard.

## Sim assets (`sim/`)

- `models/zam_uav_v2` - Reaper-style fixed-wing (IMU, baro, mag, GPS,
  airspeed plugin, gimbal camera; lidar removed)
- `models/intruder_drone` - static-flagged quad target moved kinematically
- `airframes/4031_gz_zam_uav_v2` - PX4 airframe (installed into PX4 ROMFS)

## System dependencies (optional, QGC-in-browser only)

```bash
sudo apt install xvfb x11vnc          # not needed for the core sim
pip install --user websockify         # already done if ~/.local/bin/websockify exists
# noVNC app is vendored at thirdparty/noVNC
```

## Author

**xKhalid1**
