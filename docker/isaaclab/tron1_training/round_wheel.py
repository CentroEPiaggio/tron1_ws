"""Round tyre for the wheel-foot robot in Isaac Lab.

LimX's model has flat 5 cm wide cylinders as wheels. The real tyre (wheel mesh) is round like a
motorcycle's: radius 130 mm, cross-section radius 25 mm. Upright it makes little difference, but a
leaning wheel must roll on its side, not on a sharp edge. PhysX has no torus, so the tyre is a stack
of coaxial cylinders whose edges lie on the profile, every 8 degrees up to 52 (within 0.1 mm of it).
"""
import math

from isaaclab.sim.spawners.from_files.from_files import _spawn_from_usd_file
from isaaclab.sim.utils import clone
from pxr import Gf, UsdGeom, UsdPhysics

RADIUS, SECTION, CENTER_Y = 0.130, 0.025, 0.0077  # [m]; the tyre is centred 7.7 mm outside the wheel frame
EDGE_ANGLES = (4, 12, 20, 28, 36, 44, 52)  # [deg] from the middle of the tread


@clone
def spawn_with_round_wheels(prim_path, cfg, translation=None, orientation=None):
    robot = _spawn_from_usd_file(prim_path, cfg.usd_path, cfg, translation, orientation)
    stage = robot.GetStage()
    for side, sign in (("L", 1.0), ("R", -1.0)):
        link = f"{prim_path}/wheel_{side}_Link"
        flat = stage.GetPrimAtPath(f"{link}/collisions")
        if not flat.IsValid():
            raise RuntimeError(f"{link}/collisions not found: the robot USD has changed")
        flat.SetActive(False)
        for i, angle in enumerate(EDGE_ANGLES):
            a = math.radians(angle)
            disk = UsdGeom.Cylinder.Define(stage, f"{link}/tyre_{i}")
            disk.CreateAxisAttr("Y")
            disk.CreateRadiusAttr(RADIUS - SECTION + SECTION * math.cos(a))
            disk.CreateHeightAttr(2.0 * SECTION * math.sin(a))
            disk.CreatePurposeAttr("guide")  # not rendered
            disk.AddTranslateOp().Set(Gf.Vec3d(0.0, sign * CENTER_Y, 0.0))
            UsdPhysics.CollisionAPI.Apply(disk.GetPrim())
    return robot


def with_round_wheels(robot_cfg):
    """Copy of an ArticulationCfg (USD) with round tyres."""
    return robot_cfg.replace(spawn=robot_cfg.spawn.replace(func=spawn_with_round_wheels))
