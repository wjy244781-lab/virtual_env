FROM ros:humble-ros-base-jammy

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake libeigen3-dev libassimp-dev libyaml-cpp-dev libgtest-dev \
    qtbase5-dev libqt5opengl5-dev libvtk9-dev libvtk9-qt-dev libopenmpi-dev \
    libglew-dev libegl-dev libegl-mesa0 libgl1-mesa-dri fonts-dejavu-core \
    python3-yaml ros-humble-rclcpp ros-humble-rclpy ros-humble-geometry-msgs \
    ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/virtual_env
COPY CMakeLists.txt main.cpp run.sh ./
COPY configs/ configs/
COPY examples/ examples/
COPY include/ include/
COPY scenes/ scenes/
COPY scripts/ scripts/
COPY src/ src/
COPY tests/ tests/

ARG BUILD_JOBS=2
# Check auto-loading, then build all test targets in the same Humble build tree.
RUN bash ./run.sh --ros2 --help \
    && test -x build-ros2-humble/virtual_env \
    && source /opt/ros/humble/setup.bash \
    && cmake -S . -B build-ros2-humble -DVE_TEST_EGL=ON \
    && cmake --build build-ros2-humble --parallel "${BUILD_JOBS}" \
    && ctest --test-dir build-ros2-humble --output-on-failure

CMD ["./build-ros2-humble/virtual_env", "--ros2", "--headless"]
