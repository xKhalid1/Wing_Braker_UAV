# Hardware — interceptor build

Real-aircraft bill of materials for this project. `known` = on the bench.
`todo` = fill in (ask / measure / photograph the part). Keep this file as the
single source of truth for hardware; the sim mirrors it where noted.

> **Testbed vs target:** this hardware was bench/flight-tested on a
> **quadcopter**, but the project itself is a **fixed-wing interceptor**
> (that's what the sim flies). Propulsion numbers (motor/ESC/battery) carry
> over; the fixed-wing target additionally needs an airframe with control
> surfaces + servos and a pitot tube — rows 4, 11, 12 below.

## Confirmed parts

| # | Part | Spec | Notes |
|---|------|------|-------|
| 1 | Motors ×4 (quad testbed) | **FlyCat i-Rotor 5010, 760KV** (50×10 mm stator, 4 mm shaft, ~80–90 g, 2–6S LiPo, 14–16″ props) | On 4S (14.8 V) ≈ 11.2 kRPM unloaded — sane for 14″ props on a heavy quad. |
| 2 | Flight controller | **Pixhawk 6C** (Holybro, FMUv6C): STM32H743 (Cortex-M7 480 MHz, 2 MB flash / 1 MB RAM), IO STM32F103, dual IMU (ICM-42688-P + BMI055), IST8310 compass, MS5611 baro, 16× PWM, 3× serial, 2× GPS ports, 2× CAN. Ships with PX4. | This is the board the SITL stack (`4031_gz_zam_uav_v2` airframe) stands in for. |
| 3 | ESCs ×4 | **Readytosky 40 A, 2–6S LiPo, OPTO** | Right-sized for 5010-760KV on 4S. **OPTO = no BEC**: these do NOT supply 5 V, so the Pixhawk + receiver need a separate 5 V BEC / power module (row 7). BLHeli_S class — use DShot, verify in configurator. |
| 4 | Battery ×? | **4S1P LiPo, 14.8 V, 76.96 Wh (≈5200 mAh)** | Matches motor/ESC (4S in the 2–6S range). Confirm C-rating on the sticker. |
| 5 | Telemetry radio | **Holybro SiK, 915 MHz, 500 mW** | Long-range link for the QGC tab (mirrors the noVNC/QGC path in sim). Check local 915 MHz legality. |
| 6 | RC receiver | **FlySky FS-iA6B** (AFHDS 2A, 6ch, SBUS/iBUS + PPM) | Paired with the white FlySky transmitter (likely **FS-i6** — confirm model on its back label). Manual override path. |
| 7 | GPS + compass | Bundled with the Pixhawk 6C kit | Holybro 6C kits ship a Holybro GPS (often M10) — confirm the module marking. Mount on a mast, away from power wiring. |

## Still open

| # | Part | What to provide |
|---|------|-----------------|
| 8 | Propellers (size, pitch, CW/CCW ×4) | Measure diameter; expect 14–16″ for this motor on 4S. |

## Full build checklist

| # | Part | Status | Notes / sim link |
|---|------|--------|------------------|
| 4 | Airframe | quad testbed (fixed-wing target: 3D-printed, V-tail, sectioned for 350×320 mm bed, matte black — per upstream design; type/wingspan/MTOW TBD) | Upstream README references a `hardware/` dir with printable STLs + assembly notes, but that folder was never pushed — recover it if you have it. |
| 5 | Propellers (size, pitch, CW/CCW, count) | todo | Motor class suggests 14–16″. |
| 6 | Battery | known — row 4 above | Still need the C-rating off the sticker. |
| 7 | PDB / power module (voltage + current sensing) | todo — **required: OPTO ESCs give no 5 V** | Needed for battery failsafes (`safety_node` thresholds mirror this). |
| 8 | GPS + compass module | known — row 7 above (confirm it's the M10) | Which GPS port on the 6C; mount away from power wiring. |
| 9 | Telemetry radio | known — row 5 above |  |
| 10 | RC receiver / RC link | known — row 6 above |  |
| 11 | Servos + linkages | N/A on quad; fixed-wing per upstream: 2× aileron, 2–4× flap, 2× ruddervator (models TBD) | Upstream control surfaces are separate hinged parts, one servo each. |
| 12 | Airspeed sensor / pitot tube | N/A on quad; required for fixed-wing |  |
| 13 | Companion computer (vision + ROS) | todo | Jetson or Pi class — runs detector/tracker/brain (mirrors the sim nodes). |
| 14 | Payload = sim turret, real parts: RGB camera, thermal camera, laser rangefinder, IR illuminator, 2-axis gimbal | Upstream nose bay fits a 19×19 mm FPV camera (flush lens seat, inserted from inside). Thermal/laser/IR/gimbal models TBD — one row per sensor. |
| 15 | Buzzer + safety switch, SD cards, wiring/connectors, spares (props, arms) | todo | |
| 16 | Ground station (QGC laptop/tablet) | known (in use with SITL) | Already exercised via the noVNC bridge. |

## How to fill the TODOs

Fastest path: photograph each part's label (motor bell, ESC heatshrink, battery sticker, GPS module, telemetry radio) and drop the model numbers here. For anything unmarked, measure: prop diameter, battery voltage + capacity, wire gauge, connector types.
