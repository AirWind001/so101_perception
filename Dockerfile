FROM ros:jazzy-ros-base

ARG BUILD_SIM=ON
SHELL ["/bin/bash", "-c"]
WORKDIR /opt/pick_place_ws

# The standard ROS image provides an Ubuntu 24.04 user space on JetPack 6.
# Build on the Jetson to select the ARM64 image automatically.
RUN set -e && \
    packages=(ros-jazzy-robot-state-publisher ros-jazzy-yaml-cpp-vendor \
              ros-jazzy-sensor-msgs ros-jazzy-ros2launch python3-colcon-common-extensions) && \
    if [[ "$BUILD_SIM" == "ON" ]]; then \
      packages+=(ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor \
                 ros-jazzy-gz-tools-vendor ros-jazzy-ros-gz-bridge libqt5svg5); \
    fi && \
    apt-get update && \
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${packages[@]}" && \
    apt-get clean

COPY src/ ./src/
COPY docker/entrypoint.sh /usr/local/bin/pick-place
RUN source /opt/ros/jazzy/setup.bash && \
    MAKEFLAGS="-j1 -l1" colcon build --executor sequential \
      --cmake-args -DBUILD_SIM="${BUILD_SIM}" -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

ENTRYPOINT ["/bin/bash", "/usr/local/bin/pick-place"]
CMD ["ros2", "launch", "so101_pick_place", "real.launch.py", "mode:=check", "calibration:=/calibration.json"]
