# Hardware

What the aircraft is made of, which part constrains what, and where the
simulation stands in for it.

The confirmed configuration below is a multirotor testbed. The aircraft the
software targets is a fixed wing, and the simulation is the reference for its
behaviour: `sim/models/zam_uav_v2` is the airframe and
`sim/airframes/4031_gz_zam_uav_v2` is the PX4 configuration that flies it. Each
table notes the simulated element that mirrors the part.

## Flight control

| Part | Key spec | What it constrains |
|---|---|---|
| **Pixhawk 6C** (Holybro, FMUv6C) | STM32H743 @ 480 MHz (2 MB flash / 1 MB RAM), STM32F103 IO coprocessor, dual IMU (ICM-42688-P + BMI055), IST8310 compass, MS5611 baro, 16 PWM out, 3 serial, 2 GPS ports, 2 CAN, ships with PX4 | The single autopilot for the stack. Dual IMUs and a separate IO chip are what a fixed wing on one board needs, and 16 PWM covers every control channel the aircraft uses. Mirrors the `imu_sensor`, `air_pressure_sensor` and `magnetometer_sensor` elements of the model. |
| **GNSS + compass module** | Holybro module from the 6C kit, with its own magnetometer | Position source for patrol, the rendezvous, and the 100 m standoff orbit. The external compass goes on a mast away from battery and ESC wiring, which is why the harness is longer than the board. Mirrors `navsat_sensor`. |
| **Safety switch + buzzer** | Supplied with the 6C kit | Arming feedback and the last-resort disarm. Both wire to the IO coprocessor rather than the main FMU, so they keep working if the FMU side stops responding. |

## Propulsion and power

| Part | Key spec | What it constrains |
|---|---|---|
| **4× FlyCat i-Rotor 5010** | 760 KV, 50×10 mm stator, 4 mm shaft, ~80–90 g, 2–6S, built for 14–16 in props | ≈11.2 kRPM unloaded on 4S, a sane band for 14 in props on a heavy multirotor. The simulated aircraft uses one nose tractor motor of this class (`rotor_puller_joint`, `gz-sim-multicopter-motor-model-system`), so its thrust model is one motor's, not four. |
| **4× Readytosky 40 A ESC** | 40 A continuous, 2–6S, BLHeli_S-class firmware, DShot-capable, **OPTO** | Right-sized for the 5010 on 4S. OPTO is the spec that shapes the wiring: with no BEC, no 5 V comes out of an ESC, so the avionics rail is fed separately and the ESCs carry only motor current. |
| **4S1P LiPo** | 14.8 V, 76.96 Wh, ≈5200 mAh | Inside the 2–6S window of both motor and ESC. Capacity is the endurance limit: `safety_node` ends the mission at 20 % remaining (`low_threshold`), so usable capacity is about four fifths of the sticker. |

## Links

| Part | Key spec | What it constrains |
|---|---|---|
| **Holybro SiK telemetry** | 915 MHz, 500 mW, MAVLink over serial | Long-range command and telemetry, and the ground station's transport. Mirrors the UDP MAVLink path (`flight_node.system_address`, `udpin://0.0.0.0:14540`) and the in-browser QGC bridge. 915 MHz is the ISM band for the Americas; the 433 MHz variant of the same radio covers regions that reserve that band. |
| **FlySky FS-iA6B receiver** | AFHDS 2A, 6 channels, SBUS/iBUS and PPM | The manual override path, independent of the telemetry link. Six channels leaves a flight-mode switch and an override switch on a fixed wing. |
| **Ground station** | QGC on a laptop or tablet over the SiK link, or the dashboard's QGC tab | Mission upload, parameter review, manual override. The same QGC build already drives the simulation over MAVSDK, so the software path does not change between sim and field. |

## Payload

The nose turret is the part the mission depends on: it has to hold a target
while the aircraft flies a 100 m standoff orbit (`brain.standoff_radius_m`),
which is why its yaw travel is far past a normal gimbal's. All four payloads
are co-aimed on one two-axis mount, so they share one boresight and one set of
pointing errors.

| Element | Key spec | What it constrains |
|---|---|---|
| **2-axis turret** | `turret_yaw_link` → `turret_payload`, yaw ±2.9 rad, pitch ±1.1 rad, 5 N·m effort, 4 rad/s, 0.40 kg carriage | The wide yaw is the design point: the aircraft flies a pylon turn and the pod keeps looking across most of a hemisphere. `tracker_node.max_yaw_rad` is set to 2.0 rad, inside the mechanical limit. |
| **RGB camera** | 1280×720 @ 30 Hz, HFOV 2.0 rad (114.6°), `/camera/image_raw` | The detector's only input. A wide lens keeps the target in frame through a turn and costs angular resolution: a 0.5 m drone is well under 10 px across at standoff, which is why detection at range is the open problem rather than the pipeline. `detector.hfov_deg` must match this number or pixel-to-bearing is wrong. |
| **Thermal camera** | 640×512 @ 30 Hz, HFOV 1.4 rad, `/thermal/image_raw` | Night feed to the dashboard, and the natural confirmation channel for the RGB detector. Narrower than the RGB lens, so its pointing error differs by a few degrees at the frame edge. |
| **Laser rangefinder** | 3-ray fan, ±0.01 rad, 2–400 m @ 30 Hz, `/laser/scan` | Turns a detection into a range instead of a guess. `detector` rejects returns under 2 m (own nose) and over 380 m (sensor-limit noise) and falls back to `assume_range_m: 60` when the return is older than 1.5 s or outside the 0.03 rad centre gate. |
| **IR illuminator** | Spot light, 120 m range, always on | Makes the night world usable. Its 120 m reach brackets the 100 m standoff with almost no margin, so standoff distance and night image quality are coupled. |

## Simulation mapping

| Real element | Simulated by |
|---|---|
| Pixhawk 6C | PX4 SITL + `4031_gz_zam_uav_v2` airframe |
| GNSS, IMU, baro, mag | `navsat_sensor`, `imu_sensor`, `air_pressure_sensor`, `magnetometer_sensor` in `zam_uav_v2` |
| Telemetry + QGC | `flight_node` over MAVSDK (`:14540`), noVNC QGC bridge |
| Nose turret | `turret_yaw_link` / `turret_payload` joints, `tracker_node` |
| Camera, thermal, laser, IR | the four `turret_payload` sensors |
| Intruder | `intruder_x500`, moved by `intruder_sim.py` |
