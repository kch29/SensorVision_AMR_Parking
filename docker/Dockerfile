# AMR Parking development environment: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.
# The project itself is not copied in. docker/run.sh mounts it at /opt/amr-parking.
FROM ros:jazzy-ros-base

# Gazebo comes from the ROS repository (ros-jazzy-ros-gz-sim), so the simulator, its Python
# bindings and the ROS bridge are built together. Do not add the gz-harmonic package as well:
# that would install a second Gazebo.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-sim \
      ros-jazzy-ros-gz-bridge \
      ros-jazzy-rviz2 \
      ros-jazzy-slam-toolbox \
      ros-jazzy-nav2-amcl \
      ros-jazzy-nav2-map-server \
      ros-jazzy-nav2-lifecycle-manager \
      python3-tk \
      python3-numpy \
      libgl1-mesa-dri \
      libegl-mesa0 \
      libglx-mesa0 \
      fonts-dejavu-core \
      procps \
 && rm -rf /var/lib/apt/lists/*

# Same user id as the host, so files written to the shared folder do not end up owned by root.
ARG UID=1000
ARG GID=1000
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && groupadd -o -g "$GID" dev \
 && useradd -o -m -u "$UID" -g "$GID" -s /bin/bash dev \
 && echo 'source /opt/ros/jazzy/setup.bash' >> /home/dev/.bashrc

# CPU rendering, as in the original container. Works the same on every machine.
ENV LIBGL_ALWAYS_SOFTWARE=1 \
    QT_QPA_PLATFORM=xcb

USER dev
WORKDIR /opt/amr-parking
CMD ["sleep", "infinity"]
