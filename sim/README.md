# Sim assets — copy-first rule + sensor budget

## Golden rule (user guideline)

- NEVER edit or delete anything outside `~/UAV_PROJECT_REMASTERED` — with ONE
  explicit exception (see below): the drone model inside `~/PX4-Autopilot`,
  editable only after making a copy first.
- Why the exception was needed (verified 2026-09-06, read-only inspection of
  `ROMFS/.../px4-rc.gzsim`): the px4 binary re-sources its own
  `rootfs/gz_env.sh` at boot (resetting `PX4_GZ_WORLDS` to the PX4 tree) and
  spawns the drone via `file://${PX4_GZ_MODELS}/<model>/model.sdf` — NOT via
  `GZ_SIM_RESOURCE_PATH`. So a PX4-side model copy is the only way the
  laser/IR reaches the PX4-spawned vehicle.
- Permitted PX4 edit (copy-first, done 2026-09-06):
  backup `Tools/simulation/gz/models/zam_uav_v2/model.sdf.pre_remastered_backup`
  (byte-identical to the pre-edit file, which itself matched our
  `model.sdf.orig`), then installed our `sim/models/zam_uav_v2/model.sdf`
  over it. Verified in-sync via `diff`. NOTHING else in PX4 was touched
  (worlds/airframes/gimbal includes only read).
- Worlds need NO PX4 writes: `wingbreaker.launch.py` pre-starts its own
  `gz sim` server on this checkout's `sim/worlds` (day + night, with PX4's
  server config referenced env-only for the sensors system); px4 sees
  "gazebo already running" and attaches (verified live: night world +
  model spawn + laser scan publishing).

## What changed in `zam_uav_v2` (REMASTERED only)

- `laser_link`: nose-mounted forward rangefinder, 3-ray micro-fan (±0.01 rad)
  @ 10 Hz, range 2–400 m, topic `laser/scan`, `visualize=false`.
  Uses `gpu_lidar` + `<ray>` — the exact pattern from PX4's own `lidar_2d_v2`
  model. (Plain `type="lidar"` SDF silently creates NO topic in gz-sim8, and
  a zero-width scan never initializes — both verified live 2026-09-06:
  scan topic up, center beam reading 30.2 m.) Cost ≈ 3 rays/tick —
  negligible vs the 1280x720@30 Hz camera already rendering.
- Pointer beam: static red emissive cylinder visual (no collision, no plugin)
  mounted on the gimbal link beside the lens — it visibly sweeps with the
  tracker, and the brain additionally yaws the nose onto the intruder.
- `ir_illuminator`: ONE spot light (range 120 m, 0.7 rad cone) for night ops.
  Always on like real IR hardware; invisible by day, decisive at night with
  `detector.night_mode` (CLAHE + gamma, inference frames only).
- `thermal` (FLIR): real `thermal_camera` sensor on the gimbal link beside
  the RGB lens + laser — true scene-heat imagery, not a colormap trick.
  Boson-class 320x256 @10 Hz, `visualize=false`: authentic resolution and
  cheap (1/9th the RGB pixels). Bridged to `/thermal/image_raw`, dashboard
  "Thermal" toggle. Detection still runs on RGB (thermal YOLO needs
  thermal-trained weights).
- Untouched for perf: IMU/baro/mag/GPS rates, 30 Hz camera, physics step.

## Worlds

- `runway_world.sdf` — day (unchanged).
- `runway_world_night.sdf` — moonlight 0.12 + dark sky/ambient, shadows OFF.
  Launch: `world:=runway_world_night` (+ `detector night_mode:=true` via config).

## Airframe

- `airframes/4031_gz_zam_uav_v2` — copied PX4 airframe recipe (read from PX4,
  stored here). Install into PX4 ROMFS only via the documented copy step;
  never hand-edit the PX4 tree.
