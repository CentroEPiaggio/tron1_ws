#!/bin/bash
# Open a shell in a running container: ./attach.bash [-t|--terminal | -c|--code]
#   -t, --terminal  tron1_dev, the permanent container of ./run.bash -p
#   -c, --code      tron1_code, the VS Code devcontainer
# Without an option, the one that is running (error if both are).

TERMINAL=tron1_dev
CODE=tron1_code
RED='\e[31m'; RESET='\e[0m'

error() { echo -e "${RED}error: $1${RESET}" >&2; exit 1; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2> /dev/null)" = "true" ]; }

case "$1" in
    -t|--terminal) NAME=$TERMINAL ;;
    -c|--code) NAME=$CODE ;;
    "")
        if running $TERMINAL && running $CODE; then
            error "both $TERMINAL (terminal) and $CODE (VS Code) are running, choose with -t or -c"
        elif running $TERMINAL; then NAME=$TERMINAL
        elif running $CODE; then NAME=$CODE
        else error "no container running, start one with ./run.bash -p or VS Code \"Reopen in Container\""
        fi ;;
    *) error "unknown option $1 (use -t/--terminal or -c/--code)" ;;
esac

running $NAME || error "$NAME is not running"
echo "attaching to $NAME"
docker exec -it $NAME /entrypoint.sh bash
