# syntax=docker/dockerfile:1
#
# Wingbreaker simulation image: ROS 2 Humble + Gazebo Harmonic + PX4 SITL.
#
# Ubuntu 22.04 base because PX4 and Humble target jammy. Harmonic pairs
# officially with Jazzy, so the bridge is the non-default
# ros-humble-ros-gzharmonic package rather than ros-humble-ros-gz.
#
# The PX4 build is the slow layer (~10-20 min) and is cached unless PX4_REF
# changes. Build the image once, then start/stop it per session.

FROM ros:humble-ros-base-jammy

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive \
    PX4_DIR=/root/PX4-Autopilot \
    GZ_SIM_RESOURCE_PATH=/ws/sim/models

# ---------------------------------------------------------------- base tools
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build pkg-config gperf \
      curl gnupg lsb-release ca-certificates \
      git python3-dev python3-pip python3-numpy python3-jinja2 \
      python3-kconfiglib python3-serial python3-yaml python3-empy python3-packaging \
      libxml2-utils libssl-dev \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------- Gazebo + ROS bridge
# gz-harmonic from the OSRF repository, then the matching non-default bridge.
RUN curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      gz-harmonic \
      libgz-sim8-dev libgz-transport13-dev libgz-msgs10-dev \
      libgz-plugin2-dev libgz-rendering8-dev libsdformat14-dev \
      ros-humble-ros-gzharmonic \
      ros-humble-cv-bridge \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------------ PX4 SITL
# px4_sitl_default builds the binary the launch file runs; it does not start it.
ARG PX4_REF=main
RUN git clone --recursive --depth 1 --branch "${PX4_REF}" \
      https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}" \
 && cd "${PX4_DIR}" && make px4_sitl_default

# --------------------------------------------------------- python dependencies
RUN pip3 install --no-cache-dir mavsdk ultralytics

# -------------------------------------------------------------------- workspace
# Source is copied after PX4 so day-to-day code edits do not rebuild PX4.
WORKDIR /ws
COPY . /ws
RUN source /opt/ros/humble/setup.bash \
 && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# 8080 dashboard, 6080 noVNC QGC. Gazebo GUI is opt-in via the compose profile.
EXPOSE 8080 6080

ENTRYPOINT ["/entrypoint.sh"]
CMD ["headless:=true"]
