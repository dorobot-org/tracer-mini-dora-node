#!/bin/bash
# tools/sim_garage_carto.sh [--core DIR] -- generate the simulated garage (sites/sim_garage_carto) with Dora Nav's
# conformance tools (nav modules P3): carto2d's map built in the simulator, then the L1-loc dataset of the same lap.
#   1. make_sim_map.py -> /home/nvidia/nvme/tracer_slam/maps/sim_garage_carto (versions/<UTC>, current)
#   2. make_dataset.py -> $NAV_DATASETS/tracer_mini_2d_sim_garage.navrec (dora-nav-cartographer's replay: dataset)
# Both drive the lap below (clearance >= 0.6 m) and end on the start heading, 4.4 deg. A dora coordinator must be up
# and the core's sim2d built. Packages: this one, $NAV_LIDAR2D and $NAV_CARTO (default: the checkouts next to this
# one). Work directories: $SIM_GARAGE_WORK (default $TMPDIR/sim_garage_carto). The first failing step stops it; its
# exit code is this script's.
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
CORE=${DORA_NAV_CORE:-}
while [ $# -gt 0 ]; do
  case "$1" in
    --core) CORE=${2:-}; shift 2 || shift ;;
    *) echo "usage: $0 [--core DIR]" >&2; exit 2 ;;
  esac
done
[ -n "$CORE" ] && [ -f "$CORE/tools/conformance/make_sim_map.py" ] || {
  echo "sim_garage_carto: --core DIR (or DORA_NAV_CORE) must name a Dora Nav core with make_sim_map.py (nav modules P3)" >&2
  exit 2; }
[ -n "${NAV_DATASETS:-}" ] || { echo "sim_garage_carto: set NAV_DATASETS to the datasets directory" >&2; exit 2; }
L2D=${NAV_LIDAR2D:-$(dirname "$HERE")/dora-nav-lidar2d}
CARTO=${NAV_CARTO:-$(dirname "$HERE")/dora-nav-cartographer}
WORK=${SIM_GARAGE_WORK:-${TMPDIR:-/tmp}/sim_garage_carto}
WPS="1.0,-0.3;3.0,-0.3;3.1,1.45;0.5,1.45;0.0,0.5;-0.06,0.015"
COMMON=(--robot agilex_tracer_mini_2d --site sim_garage_carto --package "$HERE" --package "$L2D" --package "$CARTO"
        --waypoints "$WPS" --final-yaw-deg 4.4)
mkdir -p "$NAV_DATASETS" "$WORK"
python3 "$CORE/tools/conformance/make_sim_map.py" "${COMMON[@]}" --workspace "$WORK/map" \
  --out /home/nvidia/nvme/tracer_slam/maps/sim_garage_carto || exit $?
python3 "$CORE/tools/conformance/make_dataset.py" "${COMMON[@]}" --workspace "$WORK/dataset" \
  --out "$NAV_DATASETS/tracer_mini_2d_sim_garage.navrec" --seconds 180 || exit $?
