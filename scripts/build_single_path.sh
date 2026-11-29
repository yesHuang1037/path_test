#!/usr/bin/env bash
# 从任意工作目录构建单次路径发布包；产物与原工程 build/ 隔离。
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd -- "$script_dir/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '未找到 ROS2 Humble：/opt/ros/humble/setup.bash' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
cd -- "$repo_dir"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
exec colcon --log-base "$repo_dir/log/single_path" build \
    --base-paths "$repo_dir/ros2/single_path_publisher" \
    --build-base "$repo_dir/build-ros2" \
    --install-base "$repo_dir/install-ros2" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
