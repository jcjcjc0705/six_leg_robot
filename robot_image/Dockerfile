# six_leg robot image: reads and writes every sensor and motor of six_leg, nothing else.
#   ros_jazzy_base_image -> ros2_control_image -> six_leg (this)
# Build context is the repository root (docker-compose.yml), so robot/ is the one copy of the URDF.
ARG BASE_IMAGE=ghcr.io/jcjcjc0705/ros2_control_image:latest
FROM ${BASE_IMAGE}

ENV ROBOT_WS=/opt/robot_ws
# YDLIDAR T-mini Plus (hardware/sensors/ydlidar_tmini_plus): Jazzy has no apt packages, so the SDK
# (installed to /usr/local) and the ROS 2 driver (built with the workspace) come from source, at the
# commits tested here (2026-11-27). Before the COPYs, so changing the hardware folders doesn't rebuild them.
# One change to the driver: its "Failed to get scan data", logged every 50 ms while the scan is stopped
# (devices: d), at most every 5 s; the grep fails the build if a new commit moved that line.
ARG YDLIDAR_SDK_COMMIT=e008f32ed7477c6351b49e2215f8fc5a797b8959
ARG YDLIDAR_ROS2_COMMIT=fea86b66ab0ecc67c20901eec7f6071528109b18
RUN git clone -q https://github.com/YDLIDAR/YDLidar-SDK.git /tmp/ydlidar-sdk && \
    git -C /tmp/ydlidar-sdk checkout -q ${YDLIDAR_SDK_COMMIT} && \
    cmake -S /tmp/ydlidar-sdk -B /tmp/ydlidar-sdk/build -DCMAKE_BUILD_TYPE=Release > /dev/null && \
    cmake --build /tmp/ydlidar-sdk/build -j"$(nproc)" > /dev/null && \
    cmake --install /tmp/ydlidar-sdk/build > /dev/null && ldconfig && rm -rf /tmp/ydlidar-sdk && \
    git clone -q https://github.com/YDLIDAR/ydlidar_ros2_driver.git ${ROBOT_WS}/src/ydlidar_ros2_driver && \
    git -C ${ROBOT_WS}/src/ydlidar_ros2_driver checkout -q ${YDLIDAR_ROS2_COMMIT} && \
    rm -rf ${ROBOT_WS}/src/ydlidar_ros2_driver/.git && \
    sed -i 's|RCLCPP_ERROR(node->get_logger(), "\[YDLIDAR\] Failed to get scan data");|RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "[YDLIDAR] Failed to get scan data (scan stopped, or no answer; at most every 5 s)");|' \
        ${ROBOT_WS}/src/ydlidar_ros2_driver/src/ydlidar_ros2_driver_node.cpp && \
    grep -q 'Failed to get scan data (scan stopped' ${ROBOT_WS}/src/ydlidar_ros2_driver/src/ydlidar_ros2_driver_node.cpp
# RealSense D455 (hardware/sensors/realsense_d455): Intel's ROS 2 driver and librealsense, and the image
# transports (compressed images for Foxglove over Wi-Fi), from the ROS apt repository. Their
# package.xml lists them too, for rosdep; installed here so this large layer (OpenCV) stays cached.
RUN apt-get update && \
    apt-get install -y --no-install-recommends ros-jazzy-realsense2-camera ros-jazzy-image-transport-plugins && \
    rm -rf /var/lib/apt/lists/*
COPY robot_image/hardware ${ROBOT_WS}/src/hardware
COPY robot ${ROBOT_WS}/src/six_leg_description
COPY robot_image/six_leg_bringup ${ROBOT_WS}/src/six_leg_bringup
# Source the underlay first, so rosdep sees hw_transport, mit_controller, ... as installed.
RUN source ${ROS_UNDERLAY}/setup.bash && \
    apt-get update && \
    rosdep install --from-paths ${ROBOT_WS}/src --ignore-src -y && \
    rm -rf /var/lib/apt/lists/* && \
    cd ${ROBOT_WS} && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    rm -rf build log
ENV ROS_UNDERLAY=${ROBOT_WS}/install
# The Isaac Sim backend's motor model node runs the motor model packages (model.onnx). 1.31.1 keeps
# the system numpy (1.26).
RUN pip3 install --no-cache-dir onnxruntime==1.31.1
