"""The MuJoCo model of TRON1 (MJCF), made from tron1_description's URDF (urdf/tron1.urdf).

make_mjcf converts the URDF with MjSpec and adds what only MuJoCo needs (config/mjcf.yaml): free joint,
floor and light, IMU site and sensors, motors, joint armature/damping/frictionloss, contact settings. The result,
models/tron1.xml, is committed; test/test_mjcf.py fails when it no longer matches the description.
  ./generate_models.bash                     (workspace root, host: the URDF, then this, then the thunder model)
  ros2 run tron1_sim make_mjcf               (this step alone, from the workspace root: writes src/tron1_sim/models/tron1.xml)
The file names its meshes without a folder (they are in the robot_description package): load it with load_model().
"""
import os
import re
import sys

import mujoco
import yaml
from ament_index_python.packages import get_package_share_directory

JOINTS = ['abad_L_Joint', 'hip_L_Joint', 'knee_L_Joint', 'wheel_L_Joint',
          'abad_R_Joint', 'hip_R_Joint', 'knee_R_Joint', 'wheel_R_Joint']
COLLISION_GROUP = 3     # hidden in the viewer by default (key 3 shows them); visual meshes are group 1


def mesh_dir():
    return os.path.join(get_package_share_directory('robot_description'), 'pointfoot', 'WF_TRON1A', 'meshes') + '/'


def default_model_path():
    return os.path.join(get_package_share_directory('tron1_sim'), 'models', 'tron1.xml')


def load_model(path):
    """MjModel from an MJCF file; a file without meshdir (ours) takes the meshes of robot_description."""
    spec = mujoco.MjSpec.from_file(path)
    if not spec.meshdir:
        spec.meshdir = mesh_dir()
    return spec.compile()


def read_urdf():
    with open(os.path.join(get_package_share_directory('tron1_description'), 'urdf', 'tron1.urdf')) as f:
        return f.read()


def build_spec(urdf, settings):
    """MjSpec of the robot from the URDF text, with the MuJoCo settings; meshes still to be located (meshdir)."""
    urdf = re.sub(r'(file|package)://[^"]*/meshes/', '', urdf)    # the mesh folder is set at load time (load_model)
    # keep the visual meshes and the fixed imu_Link (its 1 g keeps the total mass equal to the URDF's)
    compiler = '<mujoco><compiler discardvisual="false" balanceinertia="false" fusestatic="false"/></mujoco>'
    urdf = re.sub(r'(<robot [^>]*>)', r'\1' + compiler, urdf, count=1)
    spec = mujoco.MjSpec.from_string(urdf)
    spec.option.timestep = settings['timestep']

    base = spec.body('base_Link')
    base.pos = [0.0, 0.0, settings['initial_height']]
    base.add_freejoint()
    base.add_site(name='imu', pos=[0.0, 0.0, 0.0])     # as LimX's MJCF: at the base_Link origin, base axes

    j = settings['joints']
    for name in JOINTS:
        joint = spec.joint(name)
        joint.armature = j['armature']
        joint.damping = [j['damping'], 0.0, 0.0]                 # linear term (MuJoCo 3.17: a 3-vector)
        if name.startswith('wheel'):
            joint.limited = mujoco.mjtLimited.mjLIMITED_FALSE        # continuous (the URDF gives a huge range)
            joint.range = [0.0, 0.0]
            joint.frictionloss = j['wheel_frictionloss']
        # one motor per joint, limits = the URDF effort limit (imported as the joint's actfrcrange)
        spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                          ctrllimited=mujoco.mjtLimited.mjLIMITED_TRUE, ctrlrange=joint.actfrcrange)

    c = settings['contact']
    for geom in spec.geoms:
        if geom.contype or geom.conaffinity:
            geom.friction, geom.condim, geom.margin = c['friction'], c['condim'], c['margin']
            geom.group = COLLISION_GROUP

    add_scene(spec, c)
    add_sensors(spec)
    return spec


def add_scene(spec, contact):
    """floor, light, sky and the tracking camera, as LimX's MJCF"""
    spec.add_texture(type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     width=512, height=512, rgb1=[1, 1, 1], rgb2=[1, 1, 1])
    spec.add_texture(name='texplane', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     mark=mujoco.mjtMark.mjMARK_CROSS, width=512, height=512,
                     rgb1=[0.35, 0.35, 0.35], rgb2=[0.55, 0.55, 0.55], markrgb=[0.8, 0.8, 0.8])
    floor_material = spec.add_material(name='matplane', texrepeat=[1, 1], texuniform=True)
    floor_material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'texplane'
    world = spec.worldbody
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.25], material='matplane',
                   friction=contact['friction'], condim=contact['condim'], margin=contact['margin'])
    world.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.8, 0.8, 0.8], pos=[0, 0, 10], dir=[0, 0, -1],
                    castshadow=False)
    world.add_camera(name='track', mode=mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM, pos=[0, -2.3, 1.6],
                     xyaxes=[1, 0, 0, 0, 0.707, 0.707])


def add_sensors(spec):
    """the IMU (names read by tron1_sim) and the joint positions, as LimX's MJCF"""
    site = mujoco.mjtObj.mjOBJ_SITE
    spec.add_sensor(name='quat', type=mujoco.mjtSensor.mjSENS_FRAMEQUAT, objtype=site, objname='imu')
    spec.add_sensor(name='gyro', type=mujoco.mjtSensor.mjSENS_GYRO, objtype=site, objname='imu')
    spec.add_sensor(name='acc', type=mujoco.mjtSensor.mjSENS_ACCELEROMETER, objtype=site, objname='imu')
    for name in JOINTS:
        spec.add_sensor(name=name, type=mujoco.mjtSensor.mjSENS_JOINTPOS, objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=name)


def generate(settings_path=None):
    """the MJCF text of the current description and settings (what models/tron1.xml must contain)"""
    settings_path = settings_path or os.path.join(get_package_share_directory('tron1_sim'), 'config', 'mjcf.yaml')
    with open(settings_path) as f:
        settings = yaml.safe_load(f)
    spec = build_spec(read_urdf(), settings)
    spec.meshdir = mesh_dir()                            # to_xml() compiles, so the meshes must be found
    header = ('<!-- Generated by `ros2 run tron1_sim make_mjcf` from tron1_description/urdf/tron1.urdf and config/mjcf.yaml: '
              'do not edit. Load it with tron1_sim.mjcf.load_model (meshes from robot_description). -->\n')
    return header + spec.to_xml().replace(f' meshdir="{spec.meshdir}"', '')


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join('src', 'tron1_sim', 'models', 'tron1.xml')
    if not os.path.isdir(os.path.dirname(out) or '.'):
        sys.exit(f'{os.path.dirname(out)} not found: run from the workspace root, or give the output file')
    with open(out, 'w') as f:
        f.write(generate())
    print(f'wrote {out}')
