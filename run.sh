#!/usr/bin/env bash
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

load_ros2() {
    # Preserve a sourced ROS 2 installation, including custom workspace overlays.
    if [[ "${ROS_VERSION:-}" == 2 && -n "${ROS_DISTRO:-}" && -n "${AMENT_PREFIX_PATH:-}" ]]; then
        return
    fi
    if [[ -n "${ROS_VERSION:-}" && "$ROS_VERSION" != 2 ]]; then
        echo '请在没有加载 ROS 1 的新终端中启动仿真器。' >&2
        return 1
    fi
    local distro
    local -a candidates
    if [[ -n "${ROS_DISTRO:-}" ]]; then
        candidates=("$ROS_DISTRO")
    elif [[ -r /etc/os-release && "$(. /etc/os-release && echo "${VERSION_ID:-}")" == 22.04 ]]; then
        candidates=(humble jazzy)
    else
        candidates=(jazzy humble)
    fi
    for distro in "${candidates[@]}"; do
        if [[ -r "/opt/ros/$distro/setup.bash" ]]; then
            set +u
            source "/opt/ros/$distro/setup.bash"
            set -u
            break
        fi
    done
    if [[ "${ROS_VERSION:-}" != 2 || -z "${ROS_DISTRO:-}" ]]; then
        echo '未加载 ROS 2。请先执行 source /opt/ros/humble/setup.bash（22.04）或 source /opt/ros/jazzy/setup.bash（24.04）。' >&2
        return 1
    fi
}

build="$project/build"
options=(-DVE_ROS2=OFF)
for arg in "$@"; do
    if [[ "$arg" == --ros2 ]]; then
        load_ros2
        # Keep the existing Jazzy build path and isolate other distros' CMake caches.
        build="$project/build-ros2"
        if [[ "$ROS_DISTRO" != jazzy ]]; then
            build+="-$ROS_DISTRO"
        fi
        echo "VirtualEnv · ROS 2 $ROS_DISTRO · $build"
        options=(-DVE_ROS2=ON "-DPython3_EXECUTABLE=${ROS_PYTHON_EXECUTABLE:-/usr/bin/python3}")
        break
    fi
done
cmake -S "$project" -B "$build" -DCMAKE_BUILD_TYPE=Release -DVE_GUI=ON "${options[@]}"
cmake --build "$build" --target virtual_env --parallel "${BUILD_JOBS:-4}"
exec "$build/virtual_env" "$@"
