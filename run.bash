#!/bin/bash
# Start a container: ./run.bash [-p|-r] [dev|sim|real|eval] [-- command...]   (default: dev, a shell)
#
#   (none)           throw-away container, removed on exit
#   -p, --permanent  shell in the permanent terminal container tron1_dev (dev only): created if
#                    missing, started if stopped, kept running after the shell exits (./stop.bash)
#   -r, --refresh    recreate the permanent container (implies -p), e.g. after ./build.bash
#   -h, --help       this help
#   -- command...    run this command instead of the default (shell, or the service's launch)
#
# Use CONTROLLER=..., ROBOT_IP=..., CONTROLLERS="..." to choose what the services launch, GPU=1 to add
# the NVIDIA override. The VS Code devcontainer is a separate container, tron1_code. See ./attach.bash.
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

PERMANENT=0
REFRESH=0
SERVICE=dev
while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help) print_help "$0"; exit 0 ;;
        -p|--permanent) PERMANENT=1 ;;
        -r|--refresh) REFRESH=1 ;;
        --) shift; break ;;
        -*) error "unknown option $1 (see --help)" ;;
        *) SERVICE=$1 ;;
    esac
    shift
done
if [ "$REFRESH" = "1" ] && [ "$PERMANENT" = "0" ]; then
    warn "-r implies -p: $NAME_TERMINAL becomes a permanent container (./stop.bash to stop it)"
    PERMANENT=1
fi

require_image
"$DOCKER_DIR/env.bash"
allow_x11

if [ "$PERMANENT" = "0" ]; then
    NOTTY=(); [ -t 0 ] || NOTTY=(-T)
    dc run --rm "${NOTTY[@]}" "$SERVICE" "$@"
    exit $?
fi

[ "$SERVICE" = "dev" ] || error "--permanent is only available for the dev service"

if [ "$REFRESH" = "1" ]; then
    UP=(up -d --force-recreate dev-permanent)
else
    UP=(up -d --no-recreate dev-permanent)
fi
OUT=$(dc "${UP[@]}" 2>&1) || { echo "$OUT" >&2; error "could not start $NAME_TERMINAL"; }

# Warn (never force: a working permanent container stays) when it is out of date.
if [ "$(docker inspect -f '{{.Image}}' "$NAME_TERMINAL")" != "$(docker image inspect -f '{{.Id}}' "$IMAGE")" ]; then
    warn "$NAME_TERMINAL runs an older $IMAGE image, ./run.bash -r to recreate it"
fi
if [ "$(docker inspect -f '{{index .Config.Labels "com.docker.compose.config-hash"}}' "$NAME_TERMINAL")" \
     != "$(dc --profile permanent config --hash dev-permanent | awk '{print $2}')" ]; then
    warn "the compose configuration changed since $NAME_TERMINAL was created, ./run.bash -r to recreate it"
fi

docker exec $TTY_FLAGS "$NAME_TERMINAL" /entrypoint.sh "${@:-bash}"
