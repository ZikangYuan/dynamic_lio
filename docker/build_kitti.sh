#!/usr/bin/env bash
# Compile kitti_windows.cpp with the sources of the node. usage: build_kitti.sh <output folder>
#
# kitti_windows: unchanged sources. kitti_windows_paper: ground angle of 5 degrees, see build_variants.sh.
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
NODE=$HERE/../sr_lio
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
PACKAGES="roscpp pcl_ros pcl_conversions eigen_conversions tf nav_msgs sensor_msgs opencv4 eigen3"
# shellcheck disable=SC2207
FLAGS=(-std=c++17 -O3 -w -fno-access-control -I"$NODE/include" -I"$NODE/thirdLibrary/tessil-src/include"
  -I/usr/include/pcl-1.10 $(pkg-config --cflags $PACKAGES))
for name in lioOptimization optimize cloudMap state eskfEstimator utility parameters; do
  # The main() of the node gets another name, so that it can be linked.
  g++ "${FLAGS[@]}" -Dmain=node_main -c "$NODE/src/$name.cpp" -o "$WORK/$name.o"
done
g++ "${FLAGS[@]}" -c "$HERE/kitti_windows.cpp" -o "$WORK/kitti_windows.o"

link() {  # <cloudProcessing.cpp> <output file>
  g++ "${FLAGS[@]}" -c "$1" -o "$WORK/cloud.o"
  # shellcheck disable=SC2046
  g++ "$WORK"/*.o -o "$2" $(pkg-config --libs $PACKAGES) \
    -lpcl_common -lpcl_io -lpcl_filters -lpcl_kdtree -lceres -lglog -lboost_system -lpthread
}
link "$NODE/src/cloudProcessing.cpp" "$1/kitti_windows"
sed 's/abs(angle - sensor_mount_angle) <= 1)/abs(angle - sensor_mount_angle) <= 5)/' \
  "$NODE/src/cloudProcessing.cpp" > "$WORK/cloudProcessing.cpp"
grep -q 'sensor_mount_angle) <= 5)' "$WORK/cloudProcessing.cpp"
link "$WORK/cloudProcessing.cpp" "$1/kitti_windows_paper"
