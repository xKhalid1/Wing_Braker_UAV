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

- **Single nose turret** (`turret_yaw_link` -> `turret_payload`), replacing the
  stock cgo3 gimbal AND the old nose-fixed `laser_link`. All four payloads are
  co-aimed on one 2-axis mount:
  - yaw: revolute about +Z, travel ±2.9 rad (wide enough for a standoff/pylon
    orbit; the retired gimbal clamped at ~1.2 rad), `command/turret_yaw`
  - pitch: revolute about +Y (±1.1 rad, positive = nose-down),
    `command/turret_pitch`
  - driven by two `gz-sim-joint-position-controller-system` plugins (same
    pattern as the servo joints). `cmd_max/min` bound PID output, not the
    target, so the full travel is usable.
  - the pod hangs below the prop disc / gear skid where the retired gimbal
    camera sat; sensors sit 5.5 cm ahead of the pod origin so the pod visual
    stays inside the 0.05 m near clip.
- Payloads on `turret_payload` (all `visualize=false`):
  - RGB `camera` 1280x720 @30, HFOV 2.0 rad -> `/camera/image_raw`
  - `thermal` (FLIR) `thermal_camera` 640x512 @30 -> `/thermal/image_raw`
  - `laser` rangefinder `gpu_lidar` 3-ray ±0.01 rad @30 -> `/laser/scan`
  - `ir_illuminator` spot light (range 120 m, 0.7 rad cone), always on
- No visual pointer beam: co-aimed with the camera it would sit in its own
  view; the dashboard draws lock state instead.
- Untouched: IMU/baro/mag/GPS rates, physics step, servos/motor.
- Tracker commands the turret and publishes its aimed angles on
  `/tracker/turret_yaw|pitch`; the detector folds them into the pixel->GPS
  estimate (boresight = `heading - turret_yaw`).

### Known limitation (verified 2026-09-10, day + night)
The detector locks onto scenery, not the drone. Verified in BOTH worlds: the
0.5 m intruder is a 1-2 px speck at 15-60 m through the 2.0 rad lens, the
aircraft's own nose/prop enters the top of frame at high turret pitch, boxes
of 100+ px imply ~12 m objects (masts/buildings), and the laser never
centre-gates so range falls back to `assume_range_m`. The turret +
standoff-orbit mechanics are verified; for a real demo move the intruder
closer/larger (or inside the patrol circle), mask own-structure / limit
up-pitch, add a thermal-confirmation gate, and/or monocular size ranging.

## Worlds

- `runway_world.sdf` — day (unchanged).
- `runway_world_night.sdf` — moonlight 0.12 + dark sky/ambient, shadows OFF.
  Launch: `world:=runway_world_night` (+ `detector night_mode:=true` via config).

## Airframe

- `airframes/4031_gz_zam_uav_v2` — copied PX4 airframe recipe (read from PX4,
  stored here). Install into PX4 ROMFS only via the documented copy step;
  never hand-edit the PX4 tree.
