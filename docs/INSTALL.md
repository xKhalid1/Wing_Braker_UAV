# Install

Setting up the full simulation from a clean Ubuntu 22.04 machine. Budget a few
GB for PX4, Gazebo, and the PyTorch dependency behind `ultralytics`.

- [1. ROS 2 Humble](#1-ros-2-humble)
- [2. Gazebo Harmonic](#2-gazebo-harmonic)
- [3. `ros_gz_bridge`](#3-ros_gz_bridge)
- [4. PX4-Autopilot](#4-px4-autopilot)
- [5. Install the airframe and model](#5-install-the-airframe-and-model)
- [6. Python dependencies](#6-python-dependencies)
- [7. Build the workspace](#7-build-the-workspace)
- [8. First run](#8-first-run)

## 1. ROS 2 Humble

```bash
sudo apt install ros-humble-desktop python3-colcon-common-extensions \
                 ros-humble-cv-bridge
source /opt/ros/humble/setup.bash
```

`cv_bridge` comes from apt. Do not `pip install` it inside a ROS environment —
the two copies disagree about the ABI and the import fails at runtime.

## 2. Gazebo Harmonic

Harmonic is not in the Ubuntu 22.04 repositories. Add the OSRF repository
first, then install the simulator:

```bash
sudo apt install curl lsb-release gnupg
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
     -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install gz-harmonic
```

Check it before going further:

```bash
gz sim --version     # expect 8.x
```

## 3. `ros_gz_bridge`

Humble officially pairs with Fortress, so the default `ros-humble-ros-gz`
package is the wrong bridge for Harmonic. Open Robotics publishes the
non-default pairing as a binary, which is what this install needs:

```bash
sudo apt install ros-humble-ros-gzharmonic
```

It conflicts with `ros-humble-ros-gz`, so remove that one first if a previous
attempt installed it. No source build is required. If the camera topic stays
silent in step 8, this package is the first thing to check.

## 4. PX4-Autopilot

The launch file runs `./build/px4_sitl_default/bin/px4` from
`PX4_DIR = ~/PX4-Autopilot`, set as a constant at the top of
`wingbreaker_uav/launch/wingbreaker.launch.py`. Clone to that path or edit the
constant.

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive ~/PX4-Autopilot
cd ~/PX4-Autopilot
make px4_sitl          # builds build/px4_sitl_default/bin/px4 and starts SITL
```

Interrupt it once SITL has started; the launch file runs PX4 itself. PX4
release branches differ in their Gazebo integration, so if the build fails
here, check out a release tag that pairs with Harmonic rather than `main`.

## 5. Install the airframe and model

Two copies into the PX4 tree. The airframe recipe is selected by
`PX4_SYS_AUTOSTART=4031`; the model has to sit inside PX4 because the px4
binary loads it from `file://${PX4_GZ_MODELS}` and resets
`GZ_SIM_WORLDS`/`PX4_GZ_WORLDS` at boot. Worlds are read from this checkout and
need nothing here.

```bash
cp sim/airframes/4031_gz_zam_uav_v2 \
   ~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/

M=~/PX4-Autopilot/Tools/simulation/gz/models/zam_uav_v2
cp "$M/model.sdf" "$M/model.sdf.stock"
cp sim/models/zam_uav_v2/model.sdf "$M/model.sdf"
```

Keep the `.stock` copy: the turret joints exist only in the model installed
here, and a PX4 update that overwrites it silently removes the turret.

## 6. Python dependencies

```bash
sudo apt install python3-opencv
pip install mavsdk ultralytics
```

`ultralytics` pulls PyTorch, which is the bulk of the download. The bundled
`yolo26n_DroneDetection.pt` is loaded by `detector` from the repository root.

## 7. Build the workspace

```bash
cd ~/UAV_Project
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Message changes need a clean rebuild: `rm -rf build install log && colcon build`.

## 8. First run

```bash
ros2 launch wingbreaker_uav wingbreaker.launch.py headless:=false
```

Expect, in order:

1. a Gazebo window with the runway and the aircraft on it;
2. PX4 output starting about 10 s later — the launch delays it so Gazebo is up
   first and PX4 attaches to the running server;
3. `/camera/image_raw` producing frames, which unblocks the gated nodes;
4. the dashboard live on <http://localhost:8080> showing `PATROL`.

Health checks:

```bash
ros2 topic hz /vehicle_status      # ~5 Hz
ros2 topic hz /camera/image_raw    # ~30 Hz
gz model --list                    # zam_uav_v2_0 should be present
```

If the aircraft flies the patrol but the turret never moves, `gz model --list`
and `tracker_node.gz_model` have diverged; see
[TROUBLESHOOTING.md](TROUBLESHOOTING.md).
