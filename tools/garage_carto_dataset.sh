#!/bin/bash
# tools/garage_carto_dataset.sh [--core DIR] -- record tracer_garage_carto's L1-loc dataset (Dora Nav nav modules P4):
# make_dataset.py drives agilex_tracer_mini_2d in the simulator on the real garage (the world is the grid of carto2d's
# map bundle, see sites/tracer_garage_carto/site.yaml) and records the lap into
# $NAV_DATASETS/tracer_mini_2d_garage_carto.navrec, the file the site's replay: names. It builds no map: the site uses
# the A2M8 map made on the car. The lap keeps >= 0.67 m from occupied or unknown cells of that grid (the footprint's
# farthest corner is 0.37 m out) and ends on the start pose and its 4.4 deg heading. A dora coordinator must be up and
# the core's sim2d built. Packages: this one, $NAV_LIDAR2D and $NAV_CARTO (default: the checkouts next to this one).
# Work directory: $GARAGE_CARTO_WORK (default $TMPDIR/garage_carto_dataset). Exit code: make_dataset.py's.
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
CORE=${DORA_NAV_CORE:-}
while [ $# -gt 0 ]; do
  case "$1" in
    --core) CORE=${2:-}; shift 2 || shift ;;
    *) echo "usage: $0 [--core DIR]" >&2; exit 2 ;;
  esac
done
[ -n "$CORE" ] && [ -f "$CORE/tools/conformance/make_dataset.py" ] || {
  echo "garage_carto_dataset: --core DIR (or DORA_NAV_CORE) must name a Dora Nav core with make_dataset.py (nav modules P4)" >&2
  exit 2; }
[ -n "${NAV_DATASETS:-}" ] || { echo "garage_carto_dataset: set NAV_DATASETS to the datasets directory" >&2; exit 2; }
L2D=${NAV_LIDAR2D:-$(dirname "$HERE")/dora-nav-lidar2d}
CARTO=${NAV_CARTO:-$(dirname "$HERE")/dora-nav-cartographer}
WORK=${GARAGE_CARTO_WORK:-${TMPDIR:-/tmp}/garage_carto_dataset}
WPS="1.0,0.0;3.0,0.0;3.1,1.45;0.5,1.45;0.0,0.5;-0.06,0.015"
mkdir -p "$NAV_DATASETS" "$WORK"
exec python3 "$CORE/tools/conformance/make_dataset.py" --robot agilex_tracer_mini_2d --site tracer_garage_carto \
  --package "$HERE" --package "$L2D" --package "$CARTO" --waypoints "$WPS" --final-yaw-deg 4.4 \
  --workspace "$WORK" --out "$NAV_DATASETS/tracer_mini_2d_garage_carto.navrec" --seconds 180
