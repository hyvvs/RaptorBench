#!/usr/bin/env bash
# Build the existing PX4 bridge in a fresh workspace without starting any nodes.
set -eo pipefail
usage() {
    printf '%s\n' 'Usage: bash app/build_bridge.sh [--install-deps] NEW_WORKSPACE' \
        'Needs Linux, ROS 2 Humble, git, C++17, CMake, colcon and initialized rosdep.' \
        'Default checks dependencies. --install-deps also invokes rosdep update and install.'
}
install_deps=0
case "${1-}" in
    --help|-h) usage; exit 0 ;;
    --install-deps) install_deps=1; shift ;;
esac
if [[ $# != 1 || -z "$1" || "$1" == -* ]]; then usage >&2; exit 2; fi
if [[ -e "$1" || -L "$1" ]]; then
    echo 'Choose a new workspace path. Existing paths are left untouched.' >&2
    exit 2
fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo 'ROS 2 Humble setup is missing.' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
for cmd in git cmake c++ rosdep colcon; do
    command -v "$cmd" >/dev/null || { echo "Missing build program $cmd" >&2; exit 1; }
done
mkdir -- "$1"
cd -- "$1"
work="$(pwd -P)"
mkdir src
fetch_revision() {
    local package="$1" origin="$2" revision="$3"
    git init --quiet "src/$package"
    git -C "src/$package" remote add origin "$origin"
    git -C "src/$package" fetch --no-tags --depth=1 origin "$revision"
    git -C "src/$package" checkout --detach FETCH_HEAD
    [[ "$(git -C "src/$package" rev-parse HEAD)" == "$revision" ]]
}
fetch_revision px4_msgs https://github.com/PX4/px4_msgs.git 86d8239e962f6939e05c3737784f60c02fa884db
fetch_revision px4-ros2-interface-lib https://github.com/Auterion/px4-ros2-interface-lib.git b6d52ad120f68fbe82c9039f85e52c2a8d868083
ln -s "$root/ros2/raptor_px4" src/raptor_px4
deps=(--from-paths src/px4_msgs src/px4-ros2-interface-lib/px4_ros2_cpp src/raptor_px4 --ignore-src)
if [[ "$install_deps" == 1 ]]; then
    rosdep update
    rosdep install "${deps[@]}"
fi
rosdep check "${deps[@]}"
colcon build --packages-up-to raptor_px4 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select raptor_px4 --return-code-on-test-failure
colcon test-result --verbose
test -x install/raptor_px4/lib/raptor_px4/raptor_px4_bridge
printf 'Bridge built. To use the workspace, run\nsource %q\n' "$work/install/setup.bash"
