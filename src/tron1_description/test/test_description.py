"""Checks on the expanded TRON1 URDF: joint names, total mass, physically valid inertias."""
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import pytest
from ament_index_python.packages import get_package_share_directory

# Joint names as in the LimX SDK (tron1-gazebo-ros2, tron1-rl-deploy-ros2), in URDF order
JOINTS = ['abad_L_Joint', 'hip_L_Joint', 'knee_L_Joint', 'wheel_L_Joint',
          'abad_R_Joint', 'hip_R_Joint', 'knee_R_Joint', 'wheel_R_Joint']
TOTAL_MASS = 9.585 + 0.001 + 2 * (1.469 + 2.3 + 1.49 + 1.08)   # base + imu + 2 legs [kg]


@pytest.fixture(scope='module')
def urdf():
    xacro_file = os.path.join(get_package_share_directory('tron1_description'), 'urdf', 'tron1.urdf.xacro')
    return subprocess.run(['xacro', xacro_file], check=True, capture_output=True, text=True).stdout


def test_joint_names(urdf):
    model = pin.buildModelFromXML(urdf)
    assert list(model.names)[1:] == JOINTS


def test_total_mass(urdf):
    # free-flyer root: with a fixed root Pinocchio gives the base body to the universe and does not count it
    model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
    assert pin.computeTotalMass(model) == pytest.approx(TOTAL_MASS, abs=1e-9)


def test_inertias_physical(urdf):
    # positive definite and triangle inequality on the principal moments, per link
    for link in ET.fromstring(urdf).iter('link'):
        inertial = link.find('inertial')
        assert inertial is not None, link.get('name')
        a = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        inertia = np.array([[a['ixx'], a['ixy'], a['ixz']],
                            [a['ixy'], a['iyy'], a['iyz']],
                            [a['ixz'], a['iyz'], a['izz']]])
        moments = np.linalg.eigvalsh(inertia)
        assert moments.min() > 0, link.get('name')
        assert moments[0] + moments[1] >= moments[2], link.get('name')
