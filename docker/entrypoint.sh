#!/usr/bin/env bash
# Container entrypoint: make the PX4 tree match this checkout, then launch.
set -euo pipefail

source /opt/ros/humble/setup.bash
if [ -f /ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /ws/install/setup.bash
fi

PX4_DIR="${PX4_DIR:-/root/PX4-Autopilot}"
MODEL_DIR="$PX4_DIR/Tools/simulation/gz/models/zam_uav_v2"
AIRFRAME_DIR="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes"

# The px4 binary loads its model from file://${PX4_GZ_MODELS} and resets
# PX4_GZ_WORLDS at boot, so the turret model has to live inside the PX4 tree.
# Idempotent: only copies when the installed file differs from this checkout.
if [ -d "$MODEL_DIR" ]; then
  if [ ! -f "$MODEL_DIR/model.sdf.stock" ]; then
    cp "$MODEL_DIR/model.sdf" "$MODEL_DIR/model.sdf.stock"
  fi
  if ! cmp -s /ws/sim/models/zam_uav_v2/model.sdf "$MODEL_DIR/model.sdf"; then
    cp /ws/sim/models/zam_uav_v2/model.sdf "$MODEL_DIR/model.sdf"
    echo "[entrypoint] installed turret model into PX4"
  fi
else
  echo "[entrypoint] WARNING: $MODEL_DIR not found; PX4_REF may not ship this model"
fi

# PX4_SYS_AUTOSTART=4031 selects this recipe, so it must exist before launch.
if [ -d "$AIRFRAME_DIR" ]; then
  cp -n /ws/sim/airframes/4031_gz_zam_uav_v2 "$AIRFRAME_DIR/" || true
fi

exec ros2 launch wingbreaker_uav wingbreaker.launch.py "$@"
