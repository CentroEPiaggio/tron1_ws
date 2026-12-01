#!/bin/bash
# Run a service in a throw-away container: ./run.bash [-p|-r] [dev|sim|real|eval] (default dev).
# Use CONTROLLER=..., ROBOT_IP=..., CONTROLLERS="..." to choose what the services launch,
# and GPU=1 to add the NVIDIA override.
#
#   -p, --permanent  shell in the permanent terminal container `tron1_dev` (dev only): started if
#                    stopped, created if missing, kept running after you exit the shell.
#   -r, --refresh    recreate the permanent container (implies -p), e.g. after ./build.bash.
# The VS Code devcontainer is a separate container, `tron1_code`. Both: ./attach.bash.

NAME=tron1_dev
IMAGE=tron1:humble
YELLOW='\e[33m'; RED='\e[31m'; RESET='\e[0m'

PERMANENT=0
REFRESH=0
SERVICE=dev
while [ $# -gt 0 ]; do
    case "$1" in
        -p|--permanent) PERMANENT=1 ;;
        -r|--refresh) REFRESH=1 ;;
        -*) echo -e "${RED}error: unknown option $1${RESET}" >&2; exit 1 ;;
        *) SERVICE=$1 ;;
    esac
    shift
done
if [ "$REFRESH" = "1" ] && [ "$PERMANENT" = "0" ]; then
    echo -e "${YELLOW}warning: -r implies -p, $NAME will be a permanent container (docker stop $NAME to stop it)${RESET}"
    PERMANENT=1
fi

export MYUID=$(id -u)
export MYGID=$(id -g)

# Allow local containers to open windows on the X server (MuJoCo viewer, RViz).
# On Wayland this is XWayland's X server (DISPLAY is set by the session).
if command -v xhost > /dev/null; then
    xhost +local: > /dev/null
else
    echo "warning: xhost not found, GUI windows will not open (Arch: sudo pacman -S xorg-xhost)"
fi

COMPOSE="docker compose --project-name tron1 -f .devcontainer/docker-compose.yml"
[ "${GPU:-0}" = "1" ] && COMPOSE="$COMPOSE -f .devcontainer/docker-compose.nvidia.yml"

if [ "$PERMANENT" = "0" ]; then
    $COMPOSE run --rm "$SERVICE"
    exit
fi

if [ "$SERVICE" != "dev" ]; then
    echo -e "${RED}error: --permanent is only available for the dev service${RESET}" >&2
    exit 1
fi

EXISTS=$(docker ps -aq --filter "name=^${NAME}$")
if [ -n "$EXISTS" ] && [ "$REFRESH" = "1" ]; then
    docker rm -f "$NAME" > /dev/null || exit 1
    EXISTS=
fi

if [ -z "$EXISTS" ]; then
    # `sleep infinity` keeps the container alive between shells (the default command is bash).
    $COMPOSE run -d --name "$NAME" --entrypoint sleep dev infinity > /dev/null || exit 1
    echo "created permanent container $NAME"
else
    if [ "$(docker inspect -f '{{.Image}}' "$NAME")" != "$(docker image inspect -f '{{.Id}}' "$IMAGE")" ]; then
        echo -e "${YELLOW}warning: $NAME runs an older $IMAGE image, ./run.bash -r to recreate it${RESET}"
    fi
    if [ "$(docker inspect -f '{{.State.Running}}' "$NAME")" != "true" ]; then
        docker start "$NAME" > /dev/null || exit 1
    fi
fi
docker exec -it "$NAME" /entrypoint.sh bash
