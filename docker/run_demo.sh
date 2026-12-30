#!/usr/bin/env bash
# Demo of the replication: authors' offline node on the sample bag, comparison methods, evaluation.
# DATA_DIR and RESULT_DIR can be set; the defaults are the mounted folders of the image.
set -eo pipefail
DATA_DIR="${DATA_DIR:-/data}"
RESULT_DIR="${RESULT_DIR:-/results}"
HERE="$(cd "$(dirname "$0")" && pwd)"
NAME=2024-08-23-11-05-41_0_clipped
BAG="$DATA_DIR/$NAME.mcap"
SHA256=b56423a3fe5da3b3e9af26e598f5349fb9b81f6742c9e0fead43c9cef44755f4
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

if ! echo "$SHA256  $BAG" | sha256sum --check --status 2>/dev/null; then
    echo "[demo] downloading the sample bag (780 MB)"
    curl --fail --silent --show-error --location --retry 5 --continue-at - --output "$BAG" \
        "https://www.ipb.uni-bonn.de/html/projects/kinematic-icp/$NAME.mcap"
    echo "$SHA256  $BAG" | sha256sum --check --quiet
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /ws/install/setup.bash

run_node() { # <tag> <topic> <use_2d_lidar>
    mkdir -p "$WORK/$1"
    timeout 900 ros2 launch kinematic_icp offline_node.launch.py lidar_topic:="$2" use_2d_lidar:="$3" \
        bag_filename:="$BAG" output_dir:="$WORK/$1" >"$RESULT_DIR/node_$1.log" 2>&1
    cp "$WORK/$1/${NAME}_kinematic_icp_poses_tum.txt" "$RESULT_DIR/node_$1.txt"
    echo "[demo] authors' offline node, $1: $(wc -l <"$RESULT_DIR/node_$1.txt") poses"
}
run_node 3d_a /lidar_points false
run_node 3d_b /lidar_points false
run_node 2d /front_scan true

python3 "$HERE/export_bag.py" "$BAG" "$WORK"
cp "$WORK/wheel.txt" "$RESULT_DIR/"
for beta in adaptive none 0.01 0.1 1 10 100; do
    line="$(compare_odometry "$WORK/scans.bin" kinematic "$beta" "$RESULT_DIR/kinematic_$beta.txt")"
    echo "$line"
    if [ "$beta" = adaptive ]; then
        echo "$line" | sed 's/.*scans, \([0-9.]*\) ms.*/\1/' >"$RESULT_DIR/time_adaptive.txt"
    fi
done
for method in kiss wo3d wo2d; do
    compare_odometry "$WORK/scans.bin" "$method" - "$RESULT_DIR/$method.txt"
done

python3 "$HERE/make_reference.py" "$WORK" "$RESULT_DIR/node_3d_a.txt"
cp "$WORK/reference.txt" "$WORK/closure.txt" "$RESULT_DIR/"
python3 "$HERE/evaluate.py" "$RESULT_DIR"
