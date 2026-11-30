#!/bin/bash
# First build: fetch the upstream submodules (shallow, not recursive), then build everything.
# Run inside the container, from the workspace root.
set -e
git submodule update --init --depth 1
colcon build --symlink-install
source install/setup.bash
python3 src/tron1_control/test/gen_reference.py
colcon test --packages-select tron1_bridge tron1_control tron1_eval
colcon test-result --verbose
