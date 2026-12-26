#!/usr/bin/env bash
# Build three changed nodes from a copy of the package, for comparison. usage: build_variants.sh <output folder>
#
# lio_deskew: buildFrame() computes a motion-compensated copy of the sweep (`frame`), but the released code
#   then makes the frame from the original sweep (`const_frame`), so the compensation is lost. Here the copy
#   is used.
# lio_paper: lio_deskew, and two points of a column are ground if the angle between them is at most 5 degrees,
#   the value in the paper (section IV-A), instead of 1 degree.
# lio_deskew_keep: lio_deskew, and dynamic points stay in the maps ("w/o Removing Dynamic Points", Table VIII).
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
mkdir "$WORK/src"
cp -r "$HERE/../sr_lio" "$WORK/src/"
SOURCE=$WORK/src/sr_lio/src
cd "$WORK"

build() {
  catkin_make -j2
  cp devel/lib/sr_lio/lio_optimization "$1"
}

sed -i 's/new cloudFrame(const_frame, cur_state)/new cloudFrame(frame, cur_state)/' "$SOURCE/lioOptimization.cpp"
grep -q 'new cloudFrame(frame, cur_state)' "$SOURCE/lioOptimization.cpp"
build "$1/lio_deskew"

cp "$SOURCE/cloudProcessing.cpp" "$WORK/cloudProcessing.cpp"
sed -i 's/abs(angle - sensor_mount_angle) <= 1)/abs(angle - sensor_mount_angle) <= 5)/' "$SOURCE/cloudProcessing.cpp"
grep -q 'sensor_mount_angle) <= 5)' "$SOURCE/cloudProcessing.cpp"
build "$1/lio_paper"
cp "$WORK/cloudProcessing.cpp" "$SOURCE/cloudProcessing.cpp"

# The only such condition is in addPointsToMap(); the others are a comment and an assert.
sed -i 's/^\( *\)if (point\.is_dynamic == false)/\1if (true)/' "$SOURCE/lioOptimization.cpp"
[[ $(grep -c '^ *if (true)$' "$SOURCE/lioOptimization.cpp") == 1 ]]
build "$1/lio_deskew_keep"
