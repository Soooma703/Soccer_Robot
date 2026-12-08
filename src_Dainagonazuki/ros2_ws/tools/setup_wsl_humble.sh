#!/usr/bin/env bash
# Install ROS 2 Humble and the build tools for musashi ros2_ws on WSL2 Ubuntu 22.04.
# Run once as:  sudo bash setup_wsl_humble.sh
# (sudo asks for the password one time; the whole script runs as root.)
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "Run with: sudo bash $0" >&2
  exit 1
fi
TARGET_USER="${SUDO_USER:-soooma}"
. /etc/os-release
if [ "${VERSION_CODENAME}" != "jammy" ]; then
  echo "This script is for Ubuntu 22.04 (jammy). Found: ${VERSION_CODENAME}" >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive
echo "== [1/5] base packages"
apt-get update
apt-get install -y locales software-properties-common curl gnupg lsb-release
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
add-apt-repository -y universe

echo "== [2/5] ROS 2 apt source"
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.jammy_all.deb"
dpkg -i /tmp/ros2-apt-source.deb
apt-get update
apt-get upgrade -y

echo "== [3/5] ROS 2 Humble desktop + dev tools"
apt-get install -y \
  ros-humble-desktop ros-dev-tools \
  python3-colcon-common-extensions python3-rosdep \
  build-essential cmake git \
  libopencv-dev ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
  ros-humble-rmw-fastrtps-cpp ros-humble-launch-testing-ament-cmake \
  ros-humble-ament-cmake-gtest

echo "== [4/5] rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
sudo -u "${TARGET_USER}" -H rosdep update

echo "== [5/5] ~/.bashrc"
BASHRC="/home/${TARGET_USER}/.bashrc"
grep -q 'musashi ros2 env' "${BASHRC}" || cat >> "${BASHRC}" <<'EOF'
# >>> musashi ros2 env >>>
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
[ -f ~/musashi_ws/install/setup.bash ] && source ~/musashi_ws/install/setup.bash
# <<< musashi ros2 env <<<
EOF
chown "${TARGET_USER}:${TARGET_USER}" "${BASHRC}"

echo "== done: $(. /opt/ros/humble/setup.bash && ros2 --help >/dev/null && echo 'ros2 OK')"
