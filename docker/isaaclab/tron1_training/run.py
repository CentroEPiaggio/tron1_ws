"""Run a LimX script (train.py, play.py) with our tasks registered.

    isaaclab.sh -p /workspace/tron1_training/run.py train --task Isaac-Tron1-WF-NoDrift-v0 --headless
"""
import os
import runpy
import sys

import gymnasium as gym

SCRIPTS = "/workspace/tron1-rl-isaaclab/scripts/rsl_rl"

# Strings: the configuration is imported only after Isaac Sim has started.
for name, env_cfg, runner_cfg in (("NoDrift", "no_drift_cfg:WFNoDriftEnvCfg", "no_drift_cfg:WFNoDriftRunnerCfg"),
                                  ("Still", "still_cfg:WFStillEnvCfg", "no_drift_cfg:WFNoDriftRunnerCfg"),
                                  ("StillFriction", "still_cfg:WFStillFrictionEnvCfg", "no_drift_cfg:WFNoDriftRunnerCfg"),
                                  ("OneWheel", "one_wheel_cfg:WFOneWheelEnvCfg", "one_wheel_cfg:WFOneWheelRunnerCfg"),
                                  ("OneWheelHard", "one_wheel_cfg:WFOneWheelHardEnvCfg", "one_wheel_cfg:WFOneWheelRunnerCfg")):
    gym.register(
        id=f"Isaac-Tron1-WF-{name}-v0",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"tron1_training.{env_cfg}",
            "rsl_rl_cfg_entry_point": f"tron1_training.{runner_cfg}",
        },
    )

script = os.path.join(SCRIPTS, sys.argv[1] + ".py")
sys.path[0] = SCRIPTS
sys.path.insert(1, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.argv = [script] + sys.argv[2:]
runpy.run_path(script, run_name="__main__")
