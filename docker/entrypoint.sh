#!/bin/bash
# Give the host's input group (added by GID for the gamepad) a name inside the container,
# otherwise `groups` prints "cannot find name for group ID ..." at every shell start.
if [ -n "$INPUT_GID" ] && ! getent group "$INPUT_GID" > /dev/null; then
    sudo groupadd -g "$INPUT_GID" input_host
fi

# The working directory is set by Docker (compose working_dir). An interactive shell loads ~/.bashrc
# (ROS, workspace overlay). "$*" (not $@) so that compose commands with arguments reach bash -c as one string.
exec bash -i -c "$*"
