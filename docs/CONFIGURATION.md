# Configuration reference

All runtime behaviour is set in ROS parameters. Two files ship with the repo:

- [`wingbreaker_uav/config/uav.yaml`](../wingbreaker_uav/config/uav.yaml) — the
  SITL stack (PX4 + Gazebo + turret camera).
- [`wingbreaker_uav/config/pi_mode.yaml`](../wingbreaker_uav/config/pi_mode.yaml)
  — the Raspberry Pi camera mode (no Gazebo, no detector).

Change a value, rebuild is not required, just relaunch. Values passed on the
launch command line override the file (`approval_mode:=llm`).

- [brain](#brain)
- [detector](#detector)
- [tracker_node](#tracker_node)
- [flight_node](#flight_node)
- [safety_node](#safety_node)
- [intercept_llm](#intercept_llm)
- [web_dashboard](#web_dashboard)
- [pi_bridge](#pi_bridge)
- [Tuning recipes](#tuning-recipes)

## brain

Mission supervisor. Most of the safety-relevant numbers live here.

| Parameter | Default | Meaning |
|---|---|---|
| `waypoints` | 4 corners around the runway (Zurich) | flat `[lat0, lon0, lat1, lon1, …]`; replace with your patrol area |
| `patrol_alt` | `65.0` m | altitude used for patrol, rendezvous, and orbit |
| `detection_conf_threshold` | `0.65` | confidence needed to start LOCK; the bundled weights score the intruder 0.5–0.8, so 0.85 would make LOCK unreachable |
| `detection_debounce` | `3` | consecutive frames above threshold before locking |
| `orbit_radius_m` | `25.0` | radius of the *patrol* orbit around the runway only |
| `orbit_points` | `12` | waypoints per standoff orbit |
| `standoff_radius_m` | `100.0` | target orbit radius — the keep-away distance |
| `orbit_step_s` | `4.0` | one orbit waypoint streamed per this period |
| `lock_timeout_s` | `25.0` | rendezvous must finish in this time or the mission starts orbiting from where it is |
| `associate_radius_m` | `60.0` | a detection must be within this of the bound target to update it |
| `assoc_growth_mps` | `5.0` | the gate grows this fast since the last accepted update (re-acquire a mover) |
| `associate_min_conf` | `0.4` | weak detections never update the target |
| `target_lost_s` | `8.0` | no consistent detection for this long → report `target lost`, resume patrol |
| `target_alpha` | `0.4` | EMA smoothing on accepted target updates |
| `decision_timeout_s` | `30.0` | approval must arrive within this or the mission aborts |
| `cooldown_s` | `10.0` | pause in REPORT before patrol resumes |
| `approval_mode` | `human` | `human` / `llm` / `auto` |

> `waypoints` is a flat list because ROS 2 parameters cannot hold nested arrays.

## detector

YOLO inference and the pixel → GPS estimate.

| Parameter | Default | Meaning |
|---|---|---|
| `camera_topic` | `/camera/image_raw` | image input |
| `model_path` | `yolo26n_DroneDetection.pt` | weights, relative to the repo root |
| `confidence_threshold` | `0.35` | per-box threshold before publish |
| `target_classes` | `["drone"]` | class names to accept |
| `use_simulated` | `false` | `true` publishes synthetic detections (pipeline testing without weights) |
| `sim_interval_s` | `20.0` | synthetic detection period when `use_simulated` |
| `sim_base_lat`, `sim_base_lon` | `47.39770`, `8.54560` | synthetic detection origin |
| `assume_range_m` | `60.0` | fallback range when the laser has no fresh lock |
| `hfov_deg`, `vfov_deg` | `114.6`, `82.4` | camera FOV, used for bearing and monocular range |
| `laser_topic` | `/laser/scan` | rangefinder input |
| `laser_timeout_s` | `1.5` | older laser data is ignored |
| `laser_min_m` | `2.0` | ignore closer returns (own airframe) |
| `laser_max_use_m` | `380.0` | reject near-sensor-limit returns as no-hit |
| `laser_center_tol` | `0.03` | beam must be this close to centre (rad) to be used |
| `turret_yaw_topic`, `turret_pitch_topic` | `/tracker/turret_yaw`, `/tracker/turret_pitch` | aim feedback for the bearing fold-in |
| `turret_timeout_s` | `2.0` | stale aim feedback falls back to heading |
| `night_mode` | `true` | CLAHE + gamma on inference frames only |
| `night_clahe_clip` | `2.5` | CLAHE clip limit |
| `frame_stride` | `2` | run YOLO every Nth frame (15 inf/s at 30 Hz on a T4) |

## tracker_node

Turret aiming. Two parameters here are the usual causes of "the turret does not
move".

| Parameter | Default | Meaning |
|---|---|---|
| `gz_model` | `zam_uav_v2_0` | **must** match the PX4-spawned instance name (`<model>_<instance>`) |
| `track_timeout_s` | `8.0` | hold last aim through dropouts, then re-centre |
| `max_yaw_rad` | `2.0` | side-look limit while orbiting |
| `max_pitch_rad` | `0.6` | up/down limit |
| `image_height_px` | `720.0` | used with `vfov_deg` for elevation |
| `vfov_deg` | `82.4` | vertical FOV |
| `min_confidence` | `0.50` | weaker boxes are ignored (night noise whips the turret) |
| `yaw_deadband_deg` | `1.0` | tighter centring so the co-axial laser can range the target |
| `lerp` | `0.12` | follow rate per update (lower = calmer) |

## flight_node

| Parameter | Default | Meaning |
|---|---|---|
| `system_address` | `udpin://0.0.0.0:14540` | PX4 MAVSDK endpoint |
| `status_rate_hz` | `5.0` | `/vehicle_status` publish rate |
| `arrival_radius_m` | `30.0` | waypoint acceptance radius; must stay well below `standoff_radius_m` |

## safety_node

| Parameter | Default | Meaning |
|---|---|---|
| `system_address` | `udpin://0.0.0.0:14541` | second MAVSDK connection |
| `low_threshold` | `20.0` % | battery level below which `safe_to_fly` goes false |

## intercept_llm

| Parameter | Default | Meaning |
|---|---|---|
| `provider` | `mock` | `mock` / `ollama` / `openai` / `anthropic` |
| `model` | `gpt-4o-mini` | provider-specific model id |
| `api_key_env` | `OPENAI_API_KEY` | env var holding the key |
| `openai_base_url` | `https://api.openai.com/v1` | any OpenAI-compatible endpoint |
| `ollama_url` | `http://localhost:11434` | local Ollama |
| `confidence_threshold` | `0.85` | the LLM sees detections at or above this |
| `decision_delay_s` | `2.0` | deliberation delay before asking |
| `llm_timeout_s` | `20.0` | request timeout |
| `fallback_to_mock` | `true` | errors use the mock safety policy instead of deadlocking |

Any OpenAI-compatible host works through `openai_base_url`:

| Provider | `openai_base_url` | Key var |
|---|---|---|
| OpenAI | `https://api.openai.com/v1` | `OPENAI_API_KEY` |
| DeepSeek | `https://api.deepseek.com` | `DEEPSEEK_API_KEY` |
| Alibaba Qwen | `https://dashscope.aliyuncs.com/compatible-mode/v1` | `DASHSCOPE_API_KEY` |
| Zhipu GLM | `https://open.bigmodel.cn/api/paas/v4` | `ZHIPU_API_KEY` |
| Moonshot / Kimi | `https://api.moonshot.cn/v1` | `MOONSHOT_API_KEY` |
| OpenRouter | `https://openrouter.ai/api/v1` | `OPENROUTER_API_KEY` |
| Ollama (local) | `http://localhost:11434/v1` | any non-empty value |
| vLLM / LM Studio | `http://host:port/v1` | any non-empty value |

Base URLs change — confirm against each provider's docs. `openai_base_url`
must point at a model API; coding-agent harnesses are reachable only through an
OpenAI-compatible gateway (LiteLLM, OpenRouter, Ollama).

## web_dashboard

| Parameter | Default | Meaning |
|---|---|---|
| `port` | `8080` | HTTP port for the UI and MJPEG stream |
| `camera_topic` | `/camera/image_raw` | feed shown in the camera panel |

## pi_bridge

Used with `pi_mode.launch.py` instead of the detector.

| Parameter | Default | Meaning |
|---|---|---|
| `pi_host`, `pi_port` | `192.168.1.100`, `5000` | where the Pi serves `/stream` and `/detections` |
| `camera_topic` | `/camera/image_raw` | republished frame topic |
| `detections_topic` | `detections` | republished detections topic |
| `vehicle_status_topic` | `vehicle_status` | status source for GPS folding |
| `poll_hz` | `5.0` | detection poll rate |
| `target_classes` | `["drone"]` | accepted class names |
| `hfov_deg` | `114.6` | Pi camera HFOV |
| `assume_range_m` | `60.0` | range fallback (no laser on the Pi path) |
| `stream_reconnect_delay_s` | `2.0` | MJPEG reconnect backoff |

## Tuning recipes

**The turret never points at the target.** Confirm `tracker_node.gz_model`
matches the live Gazebo model name:

```bash
gz model --list        # or: gz topic -l | grep command/turret
```

**The mission locks too eagerly / late.** Move
`brain.detection_conf_threshold` in 0.05 steps and keep
`detector.confidence_threshold` below it. Raise `detection_debounce` to 4–5 if
scenery flickers into LOCK.

**The orbit looks like a chord across the target.** Raise `orbit_points` to
16–20 and lower `orbit_step_s`, at the cost of more waypoint traffic.

**Weak GPU.** Keep `frame_stride: 3` or 4, run `headless:=true`, and leave
`laser_enabled:=true` (it is one CPU ray, not a GPU cost).

**Approval feels slow.** `decision_timeout_s` is the abort window, not a delay;
`intercept_llm.decision_delay_s` is the deliberation pause.
