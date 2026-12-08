# usage: source src/krazy8/scripts/env.sh   (from the workspace root, in a FRESH shell)
# ROS (whichever is installed), then the workspace venv, then the firmware bindings. It does not set ROS_DOMAIN_ID.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
ROS=(/opt/ros/*/setup.bash)  # the one ROS installed (Humble or Jazzy)
if [ "${#ROS[@]}" -ne 1 ]; then echo "env.sh: need exactly one ROS in /opt/ros, found: ${ROS[*]}" >&2; return 1; fi
source "${ROS[0]}"
source "$WS/.venv/bin/activate"
export PYTHONNOUSERSITE=1  # ~/.local has numpy builds that clash with ROS
export PYTHONPATH="$WS/src/deps/crazyflie-firmware/build:$PYTHONPATH"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
