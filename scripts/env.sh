# usage: source src/krazy8/scripts/env.sh   (from the workspace root, in a FRESH shell)
# ROS, then the workspace venv, then the firmware bindings. It does not set ROS_DOMAIN_ID.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/.venv/bin/activate"
export PYTHONNOUSERSITE=1  # ~/.local has numpy builds that clash with ROS
export PYTHONPATH="$WS/src/deps/crazyflie-firmware/build:$PYTHONPATH"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
