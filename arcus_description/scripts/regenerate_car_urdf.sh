#!/bin/bash
# Regenerate urdf/car.urdf and meshes/car/ from the sim's MuJoCo car (roboracer_sim models/vehicle.xml),
# after the car model changes in arcus-simulation. Runs the exporter in the sim's Docker image.
#
#   ./scripts/regenerate_car_urdf.sh [path/to/arcus-simulation]
set -euo pipefail

PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
SIM_DIR="$(cd "${1:-$PKG_DIR/../../arcus-simulation}" && pwd)"
IMAGE="${ARCUS_SIM_IMAGE:-sim_ws-arcus}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

docker run --rm --entrypoint bash \
  -v "$SIM_DIR/sim_ws/src:/sim_ws/src" \
  -v sim_ws_uv_python:/root/.local/share/uv -v sim_ws_uv_cache:/root/.cache/uv \
  -v "$TMP:/out" "$IMAGE" -c "
    cd /sim_ws/src/roboracer_sim && MUJOCO_GL=egl PYTHONPATH=/sim_ws/src/roboracer_bridge \
      /root/.local/bin/uv run --frozen python /sim_ws/src/roboracer_bridge/roboracer_bridge/urdf_export.py \
      --out-dir /out --mesh-uri package://arcus_description/meshes/car
    chown -R $(id -u):$(id -g) /out"

rm -f "$PKG_DIR"/meshes/car/*.stl
cp "$TMP"/meshes/*.stl "$PKG_DIR/meshes/car/"
{
  echo '<?xml version="1.0"?>'
  echo '<!-- GENERATED from the sim MuJoCo model (roboracer_sim models/vehicle.xml) by'
  echo '     arcus-simulation urdf_export.py. Do not edit: run scripts/regenerate_car_urdf.sh. -->'
  tail -n +2 "$TMP/car.urdf"
} > "$PKG_DIR/urdf/car.urdf"
echo "Updated $PKG_DIR/urdf/car.urdf and $(ls "$PKG_DIR"/meshes/car | wc -l) meshes."
echo "If a sensor moved in vehicle.xml, update its mount in urdf/arcus.urdf.xacro too."
