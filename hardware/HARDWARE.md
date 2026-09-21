# Hardware — interceptor build

Real-aircraft bill of materials for this project. `known` = on the bench.
`todo` = fill in (ask / measure / photograph the part). Keep this file as the
single source of truth for hardware; the sim mirrors it where noted.

## Confirmed parts

| # | Part | Spec | Notes |
|---|------|------|-------|
| 1 | Motors ×? | **FlyCat i-Rotor 5010, 760KV** (50×10 mm stator, 4 mm shaft, ~80–90 g, 2–6S LiPo, 14–16″ props; listings rate the class at ESC 20–40 A) | Your unit says 760KV; public listings for the same housing are 750KV — same class. Check your thrust table if you have one. |
| 2 | Flight controller | **Pixhawk 6C** (Holybro, FMUv6C): STM32H743 (Cortex-M7 480 MHz, 2 MB flash / 1 MB RAM), IO STM32F103, dual IMU (ICM-42688-P + BMI055), IST8310 compass, MS5611 baro, 16× PWM, 3× serial, 2× GPS ports, 2× CAN. Ships with PX4. | This is the board the SITL stack (`4031_gz_zam_uav_v2` airframe) stands in for. |

## Unknown — identify next

| # | Part | What to provide |
|---|------|-----------------|
| 3 | ESCs ×? | Brand/model + amp rating (photo of the label works). Expectation for this motor on 6S: **30–40 A** BLHeli_32/AM32 with DShot + telemetry. Confirm against your prop + battery combo. |

## Full build checklist

| # | Part | Status | Notes / sim link |
|---|------|--------|------------------|
| 4 | Airframe (type, wingspan, MTOW) | todo | Sim flies a Reaper-class fixed-wing puller. Is the real bird fixed-wing, VTOL quadplane, or multirotor? This decides motor count, servos, pitot. |
| 5 | Propellers (size, pitch, CW/CCW, count) | todo | Motor class suggests 14–16″. |
| 6 | Battery (chemistry, S-count, mAh, C-rating, × count) | todo | S-count must match motor/ESC ratings. |
| 7 | PDB / power module (voltage + current sensing) | todo | Needed for battery failsafes (`safety_node` thresholds mirror this). |
| 8 | GPS + compass module (e.g. M9N/M10) | todo | Which GPS port on the 6C; mount away from power wiring. |
| 9 | Telemetry radio (SiK/RFD, band) | todo | For QGC link (mirrors the noVNC/QGC tab in sim). |
| 10 | RC receiver / RC link (ELRS, Crossfire, SBUS?) | todo | Manual override path. |
| 11 | Servos + linkages (elevon/elevator/rudder/flaps) | todo | Count depends on airframe; sim servo mapping lives in the PX4 airframe file. |
| 12 | Airspeed sensor / pitot tube | todo | Required if fixed-wing/VTOL; skip if pure multirotor. |
| 13 | Companion computer (vision + ROS) | todo | Jetson or Pi class — runs detector/tracker/brain (mirrors the sim nodes). |
| 14 | Payload = sim turret, real parts: RGB camera, thermal camera, laser rangefinder, IR illuminator, 2-axis gimbal | todo | One row per sensor with model names; the sim turret (`turret_payload`) is the reference layout. |
| 15 | Buzzer + safety switch, SD cards, wiring/connectors, spares (props, arms) | todo | |
| 16 | Ground station (QGC laptop/tablet) | known (in use with SITL) | Already exercised via the noVNC bridge. |

## How to fill the TODOs

Fastest path: photograph each part's label (motor bell, ESC heatshrink, battery sticker, GPS module, telemetry radio) and drop the model numbers here. For anything unmarked, measure: prop diameter, battery voltage + capacity, wire gauge, connector types.
