#!/bin/bash
# Run the evaluation scenarios for each controller, then build the comparison report.
#   src/tron1_eval/run_eval.bash rl_policy lqr_wip      (from the workspace root, in the container)
# OUTPUT_DIR (default eval_results/ in the workspace) collects bags, metrics and the report.
set -e
OUTPUT_DIR=${OUTPUT_DIR:-${WORKSPACE:-$PWD}/eval_results}
for c in ${@:-rl_policy lqr_wip}; do
  ros2 launch tron1_bringup eval.launch.py controller:=$c output_dir:=$OUTPUT_DIR
done
ros2 run tron1_eval report $OUTPUT_DIR
