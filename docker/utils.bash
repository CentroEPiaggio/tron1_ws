# Shared by build.bash, run.bash, attach.bash and stop.bash (source it, do not run it).

# ---- project names -----------------------------------------------------------------------------
PROJ=tron1
IMAGE=tron1:jazzy           # the image tag in docker-compose.yml
NAME_TERMINAL=${PROJ}_dev    # permanent terminal container (run.bash -p), service dev-permanent
NAME_CODE=${PROJ}_code       # VS Code devcontainer (.devcontainer/docker-compose.vscode.yml)
# ------------------------------------------------------------------------------------------------

DOCKER_DIR=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
ROOT_DIR=$(dirname "$DOCKER_DIR")
# Folder mounted at /workspace/<name>: this workspace unless the caller sets WS_DIR.
export WS_DIR=${WS_DIR:-$ROOT_DIR}
export WS_NAME=$(basename "$WS_DIR")
export MYUID=$(id -u) MYGID=$(id -g)

# -h/--help: print the comment block at the top of the script given ($0).
print_help() { awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$1"; }

YELLOW='\e[33m'; RED='\e[31m'; RESET='\e[0m'
warn()  { echo -e "${YELLOW}warning: $1${RESET}" >&2; }
error() { echo -e "${RED}error: $1${RESET}" >&2; exit 1; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2> /dev/null)" = "true" ]; }
exists()  { docker inspect "$1" > /dev/null 2>&1; }

# docker exec needs a terminal on stdin and stdout for -t (not from a pipe, cron, an IDE task).
# Decided here, once: inside a $(...) stdout is a pipe, so a function could never see the terminal.
if [ -t 0 ] && [ -t 1 ]; then TTY_FLAGS=-it; else TTY_FLAGS=-i; fi

# docker compose with this project's files; GPU=1 adds the NVIDIA override.
dc() {
    local files=(-f "$DOCKER_DIR/docker-compose.yml")
    [ "${GPU:-0}" = "1" ] && files+=(-f "$DOCKER_DIR/docker-compose.nvidia.yml")
    docker compose --project-name "$PROJ" --project-directory "$DOCKER_DIR" "${files[@]}" "$@"
}

# Allow local containers to open windows on the X server (MuJoCo viewer, RViz).
# On Wayland this is XWayland's X server (DISPLAY is set by the session).
allow_x11() {
    if command -v xhost > /dev/null; then
        xhost +local: > /dev/null
    else
        warn "xhost not found, GUI windows will not open (Arch: sudo pacman -S xorg-xhost)"
    fi
}

require_image() {
    docker image inspect "$IMAGE" > /dev/null 2>&1 || error "image $IMAGE not found, run ./build.bash first"
}
