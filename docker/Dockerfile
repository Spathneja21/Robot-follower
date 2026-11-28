# Gazebo Classic (not the Ignition Fortress that desktop-full ships): the SFM actor
# plugin and gazebo_ros2_control both target Classic.
FROM osrf/ros:humble-desktop-full

# xvfb: camera sensors need an X server even when running headless
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-gazebo-ros-pkgs \
      ros-humble-gazebo-ros2-control \
      ros-humble-diff-drive-controller \
      ros-humble-joint-state-broadcaster \
      ros-humble-slam-toolbox \
      xvfb xauth \
    && rm -rf /var/lib/apt/lists/*

COPY env.sh /env.sh
RUN echo 'source /env.sh' >> /etc/bash.bashrc

WORKDIR /followmap_ws
ENTRYPOINT ["/bin/bash", "-c", "source /env.sh && exec \"$@\"", "--"]
CMD ["bash"]
