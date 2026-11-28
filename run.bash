#!/bin/bash
# Run a service in a throw-away container: ./run.bash [dev|sim|real|eval] (default dev).
# Use CONTROLLER=..., ROBOT_IP=..., CONTROLLERS="..." to choose what the services launch,
# and GPU=1 to add the NVIDIA override.

export MYUID=$(id -u)
export MYGID=$(id -g)

# Allow local containers to open windows on the X server (MuJoCo viewer, RViz).
# On Wayland this is XWayland's X server (DISPLAY is set by the session).
if command -v xhost > /dev/null; then
    xhost +local: > /dev/null
else
    echo "warning: xhost not found, GUI windows will not open (Arch: sudo pacman -S xorg-xhost)"
fi

FILES="-f .devcontainer/docker-compose.yml"
[ "${GPU:-0}" = "1" ] && FILES="$FILES -f .devcontainer/docker-compose.nvidia.yml"
docker compose $FILES run --rm ${1:-dev}
