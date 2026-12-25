# Dynamic-LIO (IROS 2025) on ROS Noetic, headless demo on public sequences of the paper.
#
#   docker build -t dynlio:demo .
#   python3 docker/fetch_data.py <data>        # 5.9 GB: three UTBM sequences
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out \
#       dynlio:demo
#
# Options (-e): SEQUENCES="utbm_1 utbm_2 utbm_3" (or "kitti", 2 GB more: fetch_data.py <data> kitti); NODE=lio_deskew, lio_paper or lio_deskew_keep uses a changed
# node (docker/build_variants.sh); LOOP=1 also runs the loop closure node (SC-PGO); RINGS=1: see docker/run_demo.sh.
# No GPU is needed. <out>/<sequence>/ gets the trajectory and the logs.
FROM ros:noetic-ros-core-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# GTSAM 4.0.3, the version of the README, comes from the package archive of its authors.
# The CMake files of libgtsam-dev also ask for the "unstable" library.
COPY docker/gtsam.asc /etc/apt/trusted.gpg.d/gtsam.asc
RUN echo "deb http://ppa.launchpad.net/borglab/gtsam-release-4.0/ubuntu focal main" \
      > /etc/apt/sources.list.d/gtsam.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake libceres-dev libeigen3-dev libgtsam-dev libgtsam-unstable-dev \
      libopencv-dev libpcl-dev \
      python3-numpy python3-scipy \
      ros-noetic-cv-bridge ros-noetic-eigen-conversions ros-noetic-geometry-msgs \
      ros-noetic-image-transport ros-noetic-nav-msgs ros-noetic-pcl-conversions ros-noetic-pcl-ros \
      ros-noetic-rosbag ros-noetic-sensor-msgs ros-noetic-tf ros-noetic-velodyne-pointcloud \
 && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/dynamic_lio
RUN source /opt/ros/noetic/setup.bash \
 && cd /catkin_ws \
 && catkin_make -j2 \
 && bash src/dynamic_lio/docker/build_kitti.sh /catkin_ws/devel/lib/sr_lio \
 && bash src/dynamic_lio/docker/build_variants.sh /catkin_ws/devel/lib/sr_lio \
 && rm -rf /catkin_ws/build \
 && useradd --create-home demo

ENV DATA_DIR=/data OUT_DIR=/out HOME=/home/demo
RUN mkdir -p /out && chmod 777 /out /home/demo
USER demo
CMD ["bash", "/catkin_ws/src/dynamic_lio/docker/run_demo.sh"]
