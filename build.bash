#!/bin/bash
# Build the image tron1:humble: ./build.bash [-h|--help]
#
# What it does:
#   1. writes docker/.env (your UID/GID, the input group, the workspace path), see docker/env.bash
#   2. docker compose build dev, from docker/Dockerfile (ROS 2 Humble and all dependencies)
# It does not touch running containers: after a rebuild, ./run.bash -r recreates tron1_dev and
# VS Code needs "Dev Containers: Rebuild Container". Throw-away containers use the new image at once.
# For the robot's onboard computer (aarch64) see README, "aarch64".
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

case "$1" in
    -h|--help) print_help "$0"; exit 0 ;;
    "") ;;
    *) error "unknown option $1 (see --help)" ;;
esac

"$DOCKER_DIR/env.bash"
dc build dev
