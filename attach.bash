#!/bin/bash
# Shell (or command) in a running container: ./attach.bash [-t|--terminal | -c|--code] [-- command...]
#   -t, --terminal  tron1_dev, the permanent container of ./run.bash -p
#   -c, --code      tron1_code, the VS Code devcontainer
#   -h, --help      this help
# Without an option, the one that is running (error if both are). Never starts a container.
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

NAME=
case "$1" in
    -h|--help) print_help "$0"; exit 0 ;;
    -t|--terminal) NAME=$NAME_TERMINAL; shift ;;
    -c|--code) NAME=$NAME_CODE; shift ;;
    ""|--) ;;
    *) error "unknown option $1 (see --help)" ;;
esac
[ "$1" = "--" ] && shift

if [ -z "$NAME" ]; then
    if running "$NAME_TERMINAL" && running "$NAME_CODE"; then
        error "both $NAME_TERMINAL (terminal) and $NAME_CODE (VS Code) are running, choose with -t or -c"
    elif running "$NAME_TERMINAL"; then NAME=$NAME_TERMINAL
    elif running "$NAME_CODE"; then NAME=$NAME_CODE
    else error "no container running, start one with ./run.bash -p or VS Code \"Reopen in Container\""
    fi
fi

running "$NAME" || error "$NAME is not running"
echo "attaching to $NAME" >&2
docker exec $TTY_FLAGS "$NAME" /entrypoint.sh "${@:-bash}"
