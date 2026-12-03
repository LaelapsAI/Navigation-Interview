# ROS 2 Humble workspace for the ground-segmentation / traversability exercise.
#   docker build -t ground-seg .                          tools only (target `tools`); mount the bag (compose does)
#   docker build --target with-data -t ground-seg:data .  the bag baked in (needs ./data/ground_seg_20261202_130740)
FROM ros:humble-ros-base-jammy AS base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-rviz2 \
      ros-humble-rqt-image-view \
      ros-humble-foxglove-bridge \
      ros-humble-rosbag2-storage-default-plugins \
      ros-humble-rosbag2-compression-zstd \
      ros-humble-tf2-ros \
      ros-humble-tf2-tools \
      ros-humble-tf2-sensor-msgs \
      ros-humble-tf2-geometry-msgs \
      ros-humble-pcl-ros \
      ros-humble-pcl-conversions \
      ros-humble-grid-map \
      ros-humble-cv-bridge \
      ros-humble-image-transport \
      ros-humble-sensor-msgs-py \
      python3-pip python3-colcon-common-extensions python3-rosdep \
      libpcl-dev libeigen3-dev \
      build-essential git nano less \
    && rm -rf /var/lib/apt/lists/*

# numpy<2: Humble's cv_bridge and sensor_msgs_py are built against numpy 1.x.
RUN pip3 install --no-cache-dir "numpy<2" scipy matplotlib scikit-learn \
      "opencv-python-headless<4.11" open3d

ENV WS=/ws
WORKDIR /ws
COPY ws/src /ws/src
COPY tools /ws/tools
COPY rviz /ws/rviz
COPY scripts /ws/scripts
COPY TASK.md README.md /ws/
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install \
 && echo 'source /opt/ros/humble/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc \
 && echo 'export PATH=/ws/scripts:$PATH' >> /root/.bashrc

ENV BAG=/data/ground_seg_20261202_130740
CMD ["bash"]

FROM base AS with-data
COPY data/ground_seg_20261202_130740 /data/ground_seg_20261202_130740

# Last stage = what a plain `docker build` produces: no data.
FROM base AS tools
