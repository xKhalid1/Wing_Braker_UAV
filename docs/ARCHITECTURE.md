# Architecture

How the interceptor is put together: who owns what, what crosses the wire, and
why the mission behaves the way it does.

- [Design principles](#design-principles)
- [Node responsibilities](#node-responsibilities)
- [Mission state machine](#mission-state-machine)
- [Launch topology](#launch-topology)
- [Interface reference](#interface-reference)
- [Guidance: standoff orbit and target binding](#guidance-standoff-orbit-and-target-binding)
- [Turret and sensor geometry](#turret-and-sensor-geometry)
- [Approval gates](#approval-gates)
- [Data flow of one interception](#data-flow-of-one-interception)

## Design principles

1. **Perception never commands the vehicle.** The detector publishes
   estimates; only the brain decides where to fly.
2. **The brain is the only approval gate.** The dashboard, the LLM node, and
   the CLI all go through the same `/request_interception` service, so there is
   exactly one place where engagement can be authorised or refused.
3. **Never fly at the target.** A fixed wing cannot stop. Every LOCK/DECISION
   goal is a rendezvous or tangent point on a circle around the intruder, and
   arrival yaw is set so the aircraft enters the orbit tangentially.
4. **One target per lock.** After LOCK the mission binds to one drone. The
   tracker follows `/locked_target`, not raw detections, so a second drone
   cannot steal the turret.
5. **The mission must not deadlock.** LLM errors fall back to the mock safety
   policy; rendezvous and decision stages have timeouts; a lost target resumes
   patrol.

## Node responsibilities

| Node | Owns | Talks to |
|---|---|---|
| `brain` | mission state, standoff geometry, approval gate, report | `fly_to_gps` action, `/fire` service, everything below |
| `detector` | inference, pixel→GPS conversion, laser/turret fusion | camera, `/laser/scan`, `/vehicle_status`, tracker aim |
| `tracker_node` | turret aim, aim feedback, laser gating | `/detections`, `/locked_target`, `/mission_state`, gz turret joints |
| `flight_node` | MAVSDK connection, telemetry, waypoint execution | PX4 SITL on `:14540` |
| `safety_node` | battery watchdog | PX4 SITL on `:14541` |
| `engagement_node` | `authorize` and `fire` services (simulated effect) | brain |
| `intercept_llm` | LLM approval decision | `/mission_state`, `/detections`, `/request_interception` |
| `web_dashboard` | operator UI, camera/thermal MJPEG, SSE state stream, approve button | all of the above |
| `pi_bridge` | Pi camera mode: HTTP MJPEG + JSON → ROS | Pi, `web_dashboard`, `brain` |
| `wait_for_topic` | launch sequencing | any topic |
| `novnc_bridge.py` | QGC in a browser via xvfb/x11vnc/noVNC | dashboard QGC tab |

Two detail choices worth knowing:

- `flight_node` and `safety_node` use **separate** MAVSDK connections
  (`udpin://0.0.0.0:14540` and `:14541`) so a stalled telemetry stream cannot
  block the safety watchdog.
- `engagement_node` exposes `authorize` for future interlock work, but `fire`
  currently does not require it — approval is enforced upstream by the brain.

## Mission state machine

Defined in `wingbreaker_interfaces/msg/MissionState.msg` and driven by
`brain.py`:

```
IDLE ─▶ CONNECTING ─▶ PATROL ─▶ LOCK ─▶ DECISION ─▶ ENGAGE ─▶ REPORT ─┐
                        ▲        │         │(denied/timeout)           │
                        └────────┴─────────┴───────────────────────────┘
```

| State | Value | Meaning | Exits when |
|---|---|---|---|
| `IDLE` | 0 | waiting for the vehicle | vehicle connects |
| `CONNECTING` | 1 | MAVSDK handshake | connected, or stays here on failure |
| `PATROL` | 2 | cycling waypoints | detection ≥ threshold for `detection_debounce` frames |
| `LOCK` | 3 | rendezvous on the standoff circle | arrival, or `lock_timeout_s` (accepts current position) |
| `DECISION` | 4 | orbiting at standoff, waiting for approval | approved → ENGAGE; denied/timeout → REPORT |
| `ENGAGE` | 5 | `/fire` called on the engagement node | service returns |
| `REPORT` | 6 | publishing `InterceptReport`, cooldown | `cooldown_s` elapsed |
| `ERROR` | 255 | fault | operator restarts |

The mission also drops out of LOCK/DECISION if the target is lost for
`target_lost_s`.

## Launch topology

`wingbreaker.launch.py` starts, in order:

1. its own `gz sim` server on `sim/worlds` (day or night) — PX4 then finds
   Gazebo already running and attaches;
2. PX4 SITL with the `4031_gz_zam_uav_v2` airframe;
3. the intruder via `intruder_sim.py` (`static`, `flying`, or `none`);
4. optionally the noVNC QGC bridge (`with_qgc:=true`);
5. the camera bridge (`/camera/image_raw`), guarded by `wait_for_topic`;
6. `detector`, `tracker_node`, `flight_node`, `safety_node`,
   `engagement_node`, `brain`, `web_dashboard`;
7. optionally `intercept_llm` (`run_llm:=true`).

`pi_mode.launch.py` replaces steps 1–2 and the detector with `pi_bridge`, which
pulls MJPEG frames and JSON detections from a Raspberry Pi over HTTP and
republishes them as the standard topics — dashboard and brain work unchanged.

## Interface reference

### Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | gz bridge / `pi_bridge` | detector, dashboard |
| `/thermal/image_raw` | `sensor_msgs/Image` | gz bridge | dashboard |
| `/laser/scan` | `sensor_msgs/LaserScan` | gz bridge | detector |
| `/laser/active` | `std_msgs/Bool` | tracker | — |
| `/detections` | `IntruderDetection` | detector | brain, tracker, dashboard, LLM |
| `/locked_target` | `IntruderDetection` | brain | tracker |
| `/mission_state` | `MissionState` | brain | dashboard, tracker, LLM |
| `/intercept_reports` | `InterceptReport` | brain | dashboard |
| `/vehicle_status` | `VehicleStatus` | flight_node | detector, brain, tracker, dashboard, LLM, pi_bridge |
| `/safe_to_fly` | `std_msgs/Bool` | safety_node | brain |
| `/battery_level` | `std_msgs/Float32` | safety_node | dashboard |
| `/tracker/turret_yaw`, `/tracker/turret_pitch` | `std_msgs/Float64` | tracker | detector (fusion) |
| `/tracker/bearing` | `std_msgs/Float32` | tracker | — |
| `/model/{gz_model}/command/turret_yaw`, `.../turret_pitch` | `std_msgs/Float64` | tracker | Gazebo joint controllers |

### Services

| Service | Type | Server | Client |
|---|---|---|---|
| `/request_interception` | `RequestInterception` | brain | dashboard, `intercept_llm`, CLI |
| `/fire` | `std_srvs/Trigger` | engagement_node | brain |
| `/authorize` | `std_srvs/Trigger` | engagement_node | — (reserved) |

### Action

| Action | Type | Server | Client |
|---|---|---|---|
| `/fly_to_gps` | `FlyToGPS` | flight_node | brain |

### Messages

`IntruderDetection`

| Field | Notes |
|---|---|
| `latitude`, `longitude`, `altitude` | estimate, laser-refined when locked |
| `confidence` | YOLO score 0..1 |
| `threat_level` | `LOW` / `MEDIUM` / `HIGH` |
| `roi` | pixel box in the camera image |
| `range_m` | laser slant range; `-1` when no lock |
| `bearing_deg` | nose-relative bearing; `-1` when unknown |
| `laser_locked` | true when `range_m` is a fresh measurement |
| `night_mode` | true when this frame was enhanced |

`MissionState`: `state` (uint8, see above) + `detail` (free text).

`InterceptReport`: `detected`, `intercepted`, target `latitude_deg` /
`longitude_deg` / `altitude_m`, `detection_confidence`, `approved_by`
(`human` / `llm` / `none` / `auto`), `message`.

`VehicleStatus`: `connected`, `armed`, `airborne`, lat/lon,
`relative_altitude_m`, `ground_speed_m_s`, `heading_deg`, `battery_percent`
(`-1` unknown), `num_satellites`, `gps_fix_type`.

`FlyToGPS.action`: goal `latitude`, `longitude`, `altitude`, `yaw_deg`
(NaN = keep current) → result `success`, `message`; feedback
`distance_remaining`.

`RequestInterception.srv`: request `approve`, `approver`, `mode`
(`"auto"` switches the brain to auto-approval); response `success`, `message`.

## Guidance: standoff orbit and target binding

**Rendezvous.** Given own position and target `T`, the brain computes the
bearing `T→own`, places the rendezvous point at `standoff_radius_m` (100 m) on
that bearing, and sets arrival yaw to the tangent so the aircraft crosses the
circle tangentially rather than turning into it.

**Orbit.** `orbit_points` (12) points are generated on the circle. The mission
enters at the point nearest the current position — entering at index 0 could
fly a chord straight through the intruder. One waypoint is streamed every
`orbit_step_s` (4 s), because a fixed-wing L1 controller cannot converge on a
tight arrival radius.

**Rendezvous timeout.** If LOCK has not completed within `lock_timeout_s`
(25 s), the current position is accepted as on-station and the orbit starts.
Without this, a loiter that never satisfies `arrival_radius_m` would hang the
mission.

**Target binding.** A detection updates the bound target only if it lies within
`associate_radius_m` (60 m, growing `assoc_growth_mps` = 5 m/s since the last
accepted update, so a mover can be re-acquired after a dropout) and clears
`associate_min_conf` (0.4). Accepted updates are EMA-smoothed
(`target_alpha` 0.4). Everything else is logged and ignored. The brain
republishes the bound target on `/locked_target`, which is what the tracker
follows.

**Loss handling.** A 1–2 s dropout holds aim and orbit. `target_lost_s` (8 s)
of no consistent detection ends the engagement with a `target lost` report and
a return to patrol.

## Turret and sensor geometry

- One 2-axis nose turret (`turret_yaw_link` → `turret_payload`), yaw ±2.9 rad
  and pitch ±1.1 rad, driven by Gazebo joint-position controllers.
- Four co-aimed payloads: RGB 1280×720 @ 30 Hz (HFOV 2.0 rad), FLIR 640×512,
  3-ray laser rangefinder (2–400 m, 30 Hz), IR illuminator (120 m, 0.7 rad).
- Boresight convention: **`boresight = heading − turret_yaw`**. The detector
  folds the tracker's aim into its pixel→GPS conversion and applies the laser
  only near the image centre (`laser_center_tol` 0.03 rad).
- The wide yaw is what makes a fixed-wing pylon turn possible: the aircraft
  circles at standoff while the turret side-looks up to ~90–115°.

Physical details are in [`sim/README.md`](../sim/README.md).

## Approval gates

| Mode | Behaviour | Failure handling |
|---|---|---|
| `human` | waits for `/request_interception` (`approve=true`) from the dashboard or CLI | `decision_timeout_s` (30 s) → denied, report, cooldown |
| `llm` | `intercept_llm` subscribes to state/detections and calls the same service | request errors, timeouts, or unparseable answers fall back to the mock safety policy (`fallback_to_mock: true`) |
| `auto` | engages immediately after rendezvous | none needed; use only in sim |

The LLM approver never talks to the flight controller. It only returns an
approval decision, and it is only started when you pass `run_llm:=true`.

## Data flow of one interception

```
t+0.0   detector publishes IntruderDetection(conf 0.71, range_m -1)
t+0.1   brain: 3rd consecutive hit over threshold -> cancel patrol goal
        state PATROL -> LOCK ("intruder detected")
t+0.2   brain streams FlyToGPS to the standoff rendezvous, tangent yaw
t+8.4   flight_node reports success -> state LOCK -> DECISION
        orbit starts at nearest circle point; tracker aims turret
t+9.0   dashboard shows Approve; operator clicks
t+9.1   /request_interception(approve=true, approver="human")
t+9.2   state DECISION -> ENGAGE; brain calls /fire
t+9.3   engagement_node returns "Intruder engaged" (simulated)
t+9.4   state REPORT; InterceptReport(detected=true, intercepted=true) published
t+19.4  cooldown ends -> state PATROL, waypoint cycling resumes
```

Timings are illustrative; the sim runs faster than real time on a decent GPU.
