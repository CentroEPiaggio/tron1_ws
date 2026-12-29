"""Height at which the leaning left wheel touches the ground, against the real tyre profile. CPU only.

    isaaclab.sh -p /workspace/tron1_training/test_round_wheel.py [flat]
"""
import math
import os
import sys

FLAT = "flat" in sys.argv
sys.argv = sys.argv[:1]
from isaaclab.app import AppLauncher  # noqa: E402

app = AppLauncher(headless=True, device="cpu").app

import isaaclab.sim as sim_utils  # noqa: E402
import torch  # noqa: E402
from bipedal_locomotion.assets.config.wheelfoot_cfg import WHEELFOOT_CFG  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sensors import ContactSensor, ContactSensorCfg  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tron1_training.round_wheel import CENTER_Y, RADIUS, SECTION, with_round_wheels  # noqa: E402

DT = 0.001
sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=DT, device="cpu"))
sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
cfg = WHEELFOOT_CFG if FLAT else with_round_wheels(WHEELFOOT_CFG)
robot = Articulation(cfg.replace(prim_path="/World/Robot"))
touch = ContactSensor(ContactSensorCfg(prim_path="/World/Robot/wheel_L_Link"))
sim.reset()
print("shapes", robot.root_physx_view.max_shapes, "mass", round(float(robot.root_physx_view.get_masses().sum()), 3), flush=True)
wheel = robot.find_bodies("wheel_L_Link")[0][0]


def place(roll, z):
    q = [math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0]
    robot.write_root_pose_to_sim(torch.tensor([[0.0, 0.0, z, *q]]))
    robot.write_root_velocity_to_sim(torch.zeros(1, 6))
    robot.write_joint_state_to_sim(torch.zeros(1, 8), torch.zeros(1, 8))


worst = 0.0
for deg in (0, 4, 8, 12, 16, 20, 24, 30):
    roll = -math.radians(deg)  # towards the left: the right wheel is off the ground
    place(roll, 2.0)
    sim.step(render=False)
    robot.update(DT)
    offset = float(robot.data.body_link_pos_w[0, wheel, 2] - robot.data.root_link_pos_w[0, 2])
    lo, hi = 0.5, 1.2  # root height: touching, free
    for _ in range(14):
        z = (lo + hi) / 2
        place(roll, z)
        sim.step(render=False)
        touch.update(DT, force_recompute=True)
        lo, hi = (z, hi) if float(touch.data.net_forces_w[0, 0, 2]) > 1.0 else (lo, z)
    axle = lo + offset
    # wheel frame height when the tyre centre is CENTER_Y further out on the axle
    ideal = (RADIUS - SECTION) * math.cos(roll) + SECTION - CENTER_Y * math.sin(roll)
    worst = max(worst, abs(axle - ideal))
    print(f"lean {deg:2d} deg: wheel height {axle * 1000:.1f} mm, real tyre {ideal * 1000:.1f} mm, "
          f"error {(axle - ideal) * 1000:+.1f} mm", flush=True)
print("PASS" if worst < 0.001 else "FAIL", f"worst error {worst * 1000:.1f} mm", flush=True)
os._exit(0)
