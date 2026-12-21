#!/bin/bash
# Regenerate the robot models from the description: ./generate_models.bash [-h|--help]   (on the host)
#
# After changing tron1_description/urdf/*.xacro, tron1_sim/config/mjcf.yaml or tron1_model/config/tron1.yaml:
#   1. tron1_description/urdf/tron1.urdf   expansion of the xacro: the one URDF everything else reads
#   2. tron1_sim/models/tron1.xml          the MuJoCo model, from the URDF and config/mjcf.yaml
#   3. tron1_model/generated               the thunder model, from the URDF and config/tron1.yaml: commented for now,
#                                          see below
# Steps 1-2 run in a throw-away container and need the workspace built. All three outputs are committed; the tests
# (and, for the thunder model, a warning at every build) say when one of them is stale.
# Then rebuild and test: colcon build && colcon test && colcon test-result.
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

case "$1" in
    -h|--help) print_help "$0"; exit 0 ;;
    "") ;;
    *) error "unknown option $1 (see --help)" ;;
esac

URDF=src/tron1_description/urdf/tron1.urdf
"$ROOT_DIR/run.bash" dev -- "set -e
    xacro $URDF.xacro > $URDF.new && mv $URDF.new $URDF && echo 'wrote $URDF'
    colcon build --packages-select tron1_description > /dev/null    # installs a URDF created for the first time
    ros2 run tron1_sim make_mjcf"

# 3. Thunder model. Thunder is not in this repository yet (it will be a submodule); until then the model is generated
# from local Tron1 folder, which holds this workspace, thunder_contacts and the thunder container. Uncomment there:
# "$ROOT_DIR/../generate_tron1_model.bash" "$WS_NAME"
