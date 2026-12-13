# Simulation assets

Gazebo models, worlds, and the PX4 airframe used by `wingbreaker.launch.py`.

- [Interceptor model](#interceptor-model)
- [Installing the model into PX4](#installing-the-model-into-px4)
- [Intruder models](#intruder-models)
- [Worlds](#worlds)
- [Airframe](#airframe)
- [Limitation: target perception](#limitation-target-perception)

## Interceptor model

`models/zam_uav_v2/` is a Reaper-style fixed wing carrying one 2-axis nose
turret. Body, IMU, barometer, magnetometer, GPS, airspeed, servos, and motor
are as stock PX4; the turret and its payloads are the project's addition.

### Why worlds need no PX4 writes

`wingbreaker.launch.py` starts its own `gz sim` server on `sim/worlds` before
PX4, and PX4 finds Gazebo already running and attaches to it. World files are
therefore read straight from this checkout.

### Why the model does have to be installed

At startup the px4 binary re-sources its own `rootfs/gz_env.sh`, which resets
`PX4_GZ_WORLDS` to the PX4 tree, and spawns the vehicle from
`file://${PX4_GZ_MODELS}/<model>/model.sdf` rather than through
`GZ_SIM_RESOURCE_PATH`. A model sitting only in this repo is never loaded, so
`models/zam_uav_v2/model.sdf` is copied into the PX4 tree.

### The turret

One mount, `turret_yaw_link` → `turret_payload`, replacing the stock gimbal:

| Axis | Joint | Travel | Command |
|---|---|---|---|
| yaw | revolute about +Z | ±2.9 rad | `command/turret_yaw` |
| pitch | revolute about +Y | ±1.1 rad (positive = nose-down) | `command/turret_pitch` |

Both axes use `gz-sim-joint-position-controller-system`, the same plugin the
servo surface joints use. `cmd_max`/`cmd_min` bound the PID output rather than
the target, so the full travel is available.

The wide yaw is what makes a fixed-wing pylon turn possible: the aircraft holds
a standoff circle while the turret side-looks at the target. The pod hangs
below the propeller disc and the gear skid, and the sensors sit 5.5 cm ahead of
the pod origin so the pod visual stays outside the 0.05 m near clip.

### Payloads

All four are co-aimed on `turret_payload` and publish as Gazebo sensors
(`visualize=false`):

| Sensor | Type | Output | Detail |
|---|---|---|---|
| `camera` | RGB | `/camera/image_raw` | 1280×720 @ 30 Hz, HFOV 2.0 rad |
| `thermal` | thermal | `/thermal/image_raw` | 640×512 @ 30 Hz, HFOV 1.4 rad |
| `laser` | `gpu_lidar` | `/laser/scan` | 3 rays, ±0.01 rad divergence, 30 Hz |
| `ir_illuminator` | spot light | — | 120 m range, 0.7 rad cone, always on |

There is no visual pointer beam: co-aimed with the camera it would sit in its
own view, so the dashboard draws lock state instead.

`tracker_node` commands both joints and publishes the angles it actually
achieved on `/tracker/turret_yaw` and `/tracker/turret_pitch`. The detector
folds those into its pixel-to-GPS estimate using
`boresight = heading − turret_yaw`.

## Installing the model into PX4

Copy the stock model aside, then install this one in its place:

```bash
PX4=~/PX4-Autopilot                                   # the launch file's PX4_DIR
M=$PX4/Tools/simulation/gz/models/zam_uav_v2

cp "$M/model.sdf" "$M/model.sdf.stock"                # keep the original
cp sim/models/zam_uav_v2/model.sdf "$M/model.sdf"     # install the turret model
```

`sim/models/zam_uav_v2/model.sdf.orig` is the reference copy of the stock model
for diffing after a PX4 update. Nothing else in the PX4 tree is modified;
worlds, airframes, and gimbal includes are read only.

## Intruder models

- `models/intruder_x500/` — the quad the mission tracks. Static-flagged and
  moved kinematically by `intruder_sim.py` (`static` parks it, `flying` orbits
  it), so it carries no flight dynamics.
- `models/intruder_x500_base/` — the upstream X500 model and meshes it derives
  from, with its original license in `LICENSE`.

## Worlds

| World | Conditions | Launch |
|---|---|---|
| `runway_world.sdf` | daylight | default |
| `runway_world_night.sdf` | moonlight 0.12, dark sky and ambient, shadows off | `world:=runway_world_night` |

Night also needs `detector.night_mode: true` for CLAHE-enhanced inference, and
unlocks the dashboard's Thermal view. Shadows are off in the night world
because the moonlight is a directional light and shadow maps cost frame time
for little visual return.

Both worlds place the airframe over the runway at `PX4_GZ_MODEL_POSE=37,18,6.5`
and scatter the intruder on a 40 m ring around the same point. The patrol
waypoints in `config/uav.yaml` are Zurich coordinates and must be replaced with
your area when you change worlds.

## Airframe

`airframes/4031_gz_zam_uav_v2` is the PX4 airframe recipe, kept here as a copy.
The launch file selects it with `PX4_SYS_AUTOSTART=4031`, so it has to exist in
the PX4 airframe directory before launch:

```bash
cp sim/airframes/4031_gz_zam_uav_v2 \
   ~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/
```

## Limitation: target perception

The detector locks onto scenery rather than the intruder. The 0.5 m drone is a
1–2 px speck at 15–60 m through the 2.0 rad lens, the aircraft's own nose and
propeller enter the top of frame at high turret pitch, and boxes of 100+ px
correspond to ~12 m objects such as masts and buildings. The laser never
centre-gates, so `range_m` falls back to `assume_range_m`.

Turret aiming and standoff-orbit guidance are functional and independent of
this. Target perception is the open problem, and it is the reason the
simulation has not produced a real interception demo.
