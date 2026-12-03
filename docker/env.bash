#!/bin/bash
# Write docker/.env, read by docker compose (MYUID, MYGID, INPUT_GID for the user and the gamepad group,
# WS_DIR / WS_NAME for the workspace mount). Run by build.bash, run.bash and devcontainer.json.
DIR=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$DIR")
mkdir -p "$DIR/commandhistory"
printf 'MYUID=%s\nMYGID=%s\nINPUT_GID=%s\nWS_DIR=%s\nWS_NAME=%s\n' \
    "$(id -u)" "$(id -g)" "$(getent group input | cut -d: -f3)" "$ROOT" "$(basename "$ROOT")" > "$DIR/.env"
