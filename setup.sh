#!/usr/bin/env bash
# Mini ROS Lab Course Kit setup (run once, inside Ubuntu 24.04 on WSL2):
#
#     cd ~/miniros_course && bash setup.sh
#
# Safe to run again: it only adds what is missing and rebuilds the workspace.
#   1. checks ROS 2 Jazzy (installed in lesson 03)
#   2. installs missing apt packages (asks for your password only if needed)
#   3. creates ~/.ros/fastdds_wsl.xml (WSL2 network fix) if missing
#   4. builds ros2_ws (miniROS robot, APLab field, Gazebo)
#   5. adds a "miniros_course" block to ~/.bashrc: sim, sim_lite, use_sim, use_robot N
set -eo pipefail

KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP=/opt/ros/jazzy/setup.bash
BEGIN='# >>> miniros_course >>>'
END='# <<< miniros_course <<<'

ok()   { printf '  \033[32m[OK]\033[0m %s\n' "$*"; }
info() { printf '  \033[36m[..]\033[0m %s\n' "$*"; }
fail() { printf '  \033[31m[!!]\033[0m %s\n' "$*"; exit 1; }

echo "== Mini ROS Lab Course Kit: $KIT"

# ---- 1. ROS 2 Jazzy ----------------------------------------------------------
[ -f "$ROS_SETUP" ] || fail "ROS 2 Jazzy not found ($ROS_SETUP). Do lesson 03 first."
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || fail "Ubuntu 24.04 required (this is $PRETTY_NAME)."
ok "Ubuntu $VERSION_ID + ROS 2 Jazzy"

# ---- 2. apt packages ---------------------------------------------------------
PKGS=(ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro
      ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard
      ros-jazzy-compressed-image-transport ros-jazzy-tf2-ros
      ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup
      python3-colcon-common-extensions python3-serial python3-yaml python3-pytest)
MISSING=()
for p in "${PKGS[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || MISSING+=("$p")
done
if [ ${#MISSING[@]} -gt 0 ]; then
  info "installing: ${MISSING[*]}"
  info "(sudo asks for YOUR Ubuntu password; nothing shows while you type)"
  sudo apt-get update
  sudo apt-get install -y "${MISSING[@]}"
fi
ok "apt packages"

# ---- 3. Fast DDS profile for WSL2 -------------------------------------------
mkdir -p "$HOME/.ros"
if [ -f "$HOME/.ros/fastdds_wsl.xml" ] && grep -q receiveBufferSize "$HOME/.ros/fastdds_wsl.xml"; then
  ok "~/.ros/fastdds_wsl.xml already there (kept)"
elif [ -f "$HOME/.ros/fastdds_wsl.xml" ]; then
  # older version without the larger receive buffer: Nav2 nodes could not find each other
  cp "$HOME/.ros/fastdds_wsl.xml" "$HOME/.ros/fastdds_wsl.xml.bak"
  cp "$KIT/config/fastdds_wsl.xml" "$HOME/.ros/fastdds_wsl.xml"
  ok "updated ~/.ros/fastdds_wsl.xml (old one: fastdds_wsl.xml.bak); close all terminals to use it"
else
  cp "$KIT/config/fastdds_wsl.xml" "$HOME/.ros/fastdds_wsl.xml"
  ok "created ~/.ros/fastdds_wsl.xml"
fi

# ---- 4. build ros2_ws ---------------------------------------------------------
info "building ros2_ws (1-3 minutes the first time)..."
. "$ROS_SETUP"
( cd "$KIT/ros2_ws" && colcon build --symlink-install --event-handlers console_cohesion- \
    > "$KIT/ros2_ws/build.log" 2>&1 ) \
  || { tail -20 "$KIT/ros2_ws/build.log"; fail "build failed, full log: $KIT/ros2_ws/build.log"; }
ok "ros2_ws built"

# ---- 5. ~/.bashrc block -------------------------------------------------------
touch "$HOME/.bashrc"
# drop an older block, then append the current one
sed -i "/^$BEGIN\$/,/^$END\$/d" "$HOME/.bashrc"
cat >> "$HOME/.bashrc" <<EOF
$BEGIN
# Added by $KIT/setup.sh. Run setup.sh again to update; delete this block to remove.
source /opt/ros/jazzy/setup.bash
[ -f "$KIT/ros2_ws/install/setup.bash" ] && source "$KIT/ros2_ws/install/setup.bash"
export FASTRTPS_DEFAULT_PROFILES_FILE=\${FASTRTPS_DEFAULT_PROFILES_FILE:-\$HOME/.ros/fastdds_wsl.xml}
# WSL2: start the ros2 daemon first, otherwise "ros2 topic list" can hang
declare -F ros2 >/dev/null || ros2() { [ "\$1" != daemon ] && command ros2 daemon start >/dev/null 2>&1; command ros2 "\$@"; }
# every new tab starts on the simulation (domain 0, this computer only)
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
use_sim() { export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; echo "this tab -> simulation (domain 0)"; }
use_robot() {
  case "\$1" in ''|*[!0-9]*) echo "usage: use_robot N   (N = robot number, e.g. use_robot 4)"; return 1;; esac
  export ROS_DOMAIN_ID="\$1" ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  echo "this tab -> real robot miniROS\$1 (domain \$1). use_sim to go back."
}
alias sim='ros2 launch miniros_gazebo sim.launch.py rviz:=true'
alias sim_lite='ros2 launch miniros_gazebo sim.launch.py rviz:=true gui:=false'
alias teleop='ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_teleop -p speed:=0.15 -p turn:=0.8'
$END
EOF
ok "~/.bashrc: sim, sim_lite, teleop, use_sim, use_robot N"

echo
echo "== Done. Open a NEW terminal (or run: source ~/.bashrc), then:"
echo "     sim          # Gazebo + RViz2   (slow laptop: sim_lite)"
echo "     teleop       # in a second terminal: drive with i j k l"
