# Running in a container

The image carries ROS 2 Humble, Gazebo Harmonic, PX4 SITL, and the Python
dependencies, so a machine without any of them can run the simulation.

```bash
docker compose up --build      # first build ~15-20 min, then seconds
```

Then open <http://localhost:8080>. Gazebo itself runs headless; the simulation
is driven from the dashboard.

- [Requirements](#requirements)
- [What the image contains](#what-the-image-contains)
- [The Gazebo window](#the-gazebo-window)
- [Pulling instead of building](#pulling-instead-of-building)
- [Why host networking](#why-host-networking)
- [Troubleshooting](#troubleshooting)

## Requirements

- **A Linux host.** Docker Desktop on macOS cannot provide host networking at
  all, and on Windows the GPU path through WSL2 is not reliable enough for a
  30 Hz camera sensor.
- Docker with the compose plugin.
- For the Gazebo window (optional): an X server and a GPU with `/dev/dri`.
- Disk: the image is 8–12 GB, mostly PyTorch and the PX4 build.

## What the image contains

| Layer | Contents |
|---|---|
| Base | `ros:humble-ros-base-jammy` (Ubuntu 22.04) |
| Simulator | `gz-harmonic` from the OSRF repository |
| Bridge | `ros-humble-ros-gzharmonic` — the non-default pairing; Humble's default `ros_gz` is built for Fortress |
| Autopilot | PX4 at `PX4_REF` (default `main`), built with `make px4_sitl_default` |
| Python | `mavsdk`, `ultralytics` |
| Workspace | this repository, `colcon build --symlink-install` |

The entrypoint installs the turret model and the `4031` airframe into the PX4
tree on start, idempotently, because PX4 loads the model from
`file://${PX4_GZ_MODELS}`. Keeping that at runtime rather than build time means
a fresh clone of this repo always wins over a stale image.

Pin the PX4 version for a reproducible image:

```bash
docker compose build --build-arg PX4_REF=v1.15.0
```

## The Gazebo window

On a Linux desktop with a GPU:

```bash
xhost +local:docker
docker compose --profile gui up
```

Headless is the default because it is the only mode that works without a
display server, and the dashboard already shows the camera and thermal feeds.

## Pulling instead of building

CI builds the image on every push to `main` and publishes it to the GitHub
Container Registry:

```bash
docker pull ghcr.io/xkhalid1/wing-braker-uav:latest
docker compose up
```

## Why host networking

ROS 2 discovery is multicast, and the default Docker bridge network does not
forward it, so two containers (or a container and a host node) see nothing of
each other. `network_mode: host` also gives MAVSDK its UDP ports 14540/14541
and exposes the dashboard on 8080 without publishing rules.

The cost: the container shares the host's network stack, so two simulations
cannot run at once on one machine, and `ROS_DOMAIN_ID` is the way to separate
them.

## Troubleshooting

**`ros2 topic list` is empty inside the container.** Host networking is not
active — check that `network_mode: host` survived any compose override.

**The dashboard loads but no camera frames arrive.** The bridge pairing is the
usual cause: confirm `ros-humble-ros-gzharmonic` is installed and that
`ros-humble-ros-gz` is not.

**PX4 never attaches.** The launch starts the Gazebo server first and PX4 ten
seconds later; a cold first run on a slow disk can take longer. If
`gz sim --version` reports anything but 8.x, the image picked up the wrong
Gazebo.

**Everything is slow.** Confirm the container has the GPU (`/dev/dri` for the
GUI profile). Headless rendering still uses the GPU; without it, Gazebo falls
back to software rendering and the camera sensor cannot keep 30 Hz.

**Two sessions collide.** Set `ROS_DOMAIN_ID` to different values.
