"""Run a LimX script (train.py, play.py) with our tasks registered.

    isaaclab.sh -p /workspace/tron1_training/run.py train --task Isaac-Tron1-WF-NoDrift-v0 --headless
"""
import os
import runpy
import sys

import gymnasium as gym

SCRIPTS = "/workspace/tron1-rl-isaaclab/scripts/rsl_rl"

# Strings: the configuration is imported only after Isaac Sim has started.
gym.register(
    id="Isaac-Tron1-WF-NoDrift-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "tron1_training.no_drift_cfg:WFNoDriftEnvCfg",
        "rsl_rl_cfg_entry_point": "tron1_training.no_drift_cfg:WFNoDriftRunnerCfg",
    },
)

script = os.path.join(SCRIPTS, sys.argv[1] + ".py")
sys.path[0] = SCRIPTS
sys.path.insert(1, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.argv = [script] + sys.argv[2:]
runpy.run_path(script, run_name="__main__")
