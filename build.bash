#!/bin/bash
# Build the image. For the robot's onboard computer (aarch64) see README, "aarch64".

export MYUID=$(id -u)
export MYGID=$(id -g)
echo "MYUID=$(id -u)" > .devcontainer/.env
echo "MYGID=$(id -g)" >> .devcontainer/.env
echo "INPUT_GID=$(getent group input | cut -d: -f3)" >> .devcontainer/.env

docker compose -f .devcontainer/docker-compose.yml build dev
