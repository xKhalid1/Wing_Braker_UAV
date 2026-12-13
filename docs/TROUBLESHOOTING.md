# Troubleshooting

Ordered by how often each one bites. Most failures here are launch sequencing,
not code.

## Nothing appears on screen

`headless` defaults to `true`, so Gazebo runs without a window.

```bash
ros2 launch wingbreaker_uav wingbreaker.launch.py headless:=false
```

Headless is the right default for tuning and for weak GPUs; the dashboard
camera feed still works either way.

## PX4 never attaches / no `/vehicle_status`

- PX4 is started **10 s after** the Gazebo server on purpose
  (`TimerAction(period=10.0)`), so a slow world load can still lose the race.
  Wait for the `px4` banner before concluding it failed.
- The launch file expects a built PX4 checkout and runs
  `./build/px4_sitl_default/bin/px4` from it. If that path is wrong, nothing
  starts — fix the `PX4_DIR` constant at the top of
  [`wingbreaker.launch.py`](../wingbreaker_uav/launch/wingbreaker.launch.py).
- `PX4_SYS_AUTOSTART=4031`, `PX4_SIM_MODEL=gz_zam_uav_v2`. The airframe recipe
  is in `sim/airframes/`.
- Check the link: `ros2 topic hz /vehicle_status` should show `status_rate_hz`.

## Application nodes start but never move (no camera frames)

All nodes except the bridges and `wait_for_camera` are gated on
`/camera/image_raw` for up to 180 s. If the gz model name is not
`zam_uav_v2_0`, the camera topic resolves to a dead name.

```bash
ros2 topic list | grep camera
gz model --list
```

The PX4 spawn is named `<model>_<instance>`, so the first vehicle is
`zam_uav_v2_0`, not `zam_uav_v2`.

Also confirm `ros_gz_bridge` is installed: on Ubuntu it is the
`ros-humble-ros-gz` package.

## The turret does not move

1. `tracker_node.gz_model` must equal the live instance name. A mismatch means
   commands go to a topic no joint controller is listening on.
2. The joint controllers live in `sim/models/zam_uav_v2/model.sdf`. If you
   restored the original model (`model.sdf.orig`), the turret links and the
   `command/turret_yaw|pitch` topics do not exist.
3. The turret only aims while the mission is LOCK/DECISION/ENGAGE with a bound
   target. In PATROL it holds centre.

```bash
ros2 topic echo /tracker/turret_yaw
ros2 topic echo /model/zam_uav_v2_0/command/turret_yaw
```

## The detector locks onto buildings, not the drone

Expected. This is the documented limitation, not a configuration error — at
15–60 m the intruder is a 1–2 px speck. See
[Project status](../README.md#project-status-verified-vs-not) and
[`sim/README.md`](../sim/README.md). To get a demo, move the intruder closer or
inside the patrol circle, clamp up-pitch so the nose exits the frame, or add a
thermal gate.

If no detections appear **at all**:

```bash
ros2 topic hz /camera/image_raw        # is the feed alive?
ros2 topic echo /detections --once     # is anything published?
```

`use_simulated: true` proves the rest of the pipeline while you debug weights.

## The dashboard will not load

- Port 8080 already in use: change `web_dashboard.port` and reopen the URL.
- It binds locally; access it from the sim machine or tunnel the port, do not
  expect it on the LAN by default.
- A blank mission panel means no `/mission_state` yet — the brain is still in
  IDLE/CONNECTING.

## The QGC tab stays dark

`with_qgc:=true` (or `qgc_novnc.launch.py` alone) needs:

```bash
sudo apt install xvfb x11vnc
pip install --user websockify
```

The dashboard enables the tab only when port `:6080` answers. Check
`~/.uav_project_novnc/logs/` for the per-process logs the bridge writes.

## LLM approval never arrives

- `approval_mode:=llm` **and** `run_llm:=true`, or nothing subscribes.
- With `provider: mock` there is no network call and no key needed — use it to
  verify the path before wiring a real provider.
- For a real provider, check `api_key_env` is exported in the *same* shell that
  launched ROS, and that `openai_base_url` matches the provider.
- On timeout the mission falls back to the mock policy rather than hanging. If
  you see the engagement proceed anyway, that is the fallback, not a bug.

## Build and dependency failures

| Symptom | Fix |
|---|---|
| `ModuleNotFoundError: mavsdk` | `pip install mavsdk` |
| `ModuleNotFoundError: ultralytics` | `pip install ultralytics` |
| `cv_bridge` import fails | `sudo apt install ros-humble-cv-bridge` (do not pip install it inside a ROS env) |
| `Package 'wingbreaker_uav' not found` | `source install/setup.bash` after `colcon build` |
| Interfaces missing after a pull | `rm -rf build install log && colcon build` — message changes need a clean build |

## The world looks wrong or the aircraft spawns off the runway

`PX4_GZ_MODEL_POSE=37,18,6.5` places the aircraft over the runway centre. If
you swap worlds, that pose is stale — and so are the patrol waypoints in
`uav.yaml`, which are Zurich coordinates. Update both together.

## Sim is slow / stutters

- `headless:=true` (default) removes the GUI cost.
- `detector.frame_stride: 2` already halves inference; push to 3–4.
- The laser is deliberately 1 CPU ray, not a GPU lidar — leave
  `laser_enabled:=true`.
- Night world disables shadows for the same reason; keep it that way.
