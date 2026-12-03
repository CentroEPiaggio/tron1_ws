#!/bin/bash
# Stop the permanent terminal container: ./stop.bash [-c|--code] [-d|--delete]
#   -c, --code    the VS Code container (tron1_code) instead of tron1_dev
#   -d, --delete  also remove the container (the next ./run.bash -p creates a new one)
#   -h, --help    this help
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

NAME=$NAME_TERMINAL
DELETE=0
while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help) print_help "$0"; exit 0 ;;
        -c|--code) NAME=$NAME_CODE ;;
        -d|--delete) DELETE=1 ;;
        *) error "unknown option $1 (see --help)" ;;
    esac
    shift
done

exists "$NAME" || error "$NAME does not exist"
running "$NAME" && docker stop "$NAME" > /dev/null && echo "stopped $NAME"
if [ "$DELETE" = "1" ]; then
    docker rm "$NAME" > /dev/null && echo "removed $NAME"
fi
