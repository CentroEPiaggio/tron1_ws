"""models/tron1.xml: up to date with tron1_description/urdf/tron1.urdf and config/mjcf.yaml, and loadable."""
from pathlib import Path

import pytest

from tron1_sim.mjcf import JOINTS, generate, load_model

PKG = Path(__file__).resolve().parent.parent
MODEL = PKG / 'models' / 'tron1.xml'


def test_model_up_to_date():
    # a fail means the URDF or the settings changed: ./generate_models.bash (workspace root, on the host)
    assert MODEL.read_text() == generate(PKG / 'config' / 'mjcf.yaml')


def test_model_as_tron1_sim_expects():
    m = load_model(str(MODEL))
    assert m.opt.timestep == pytest.approx(0.001)
    assert sum(m.body_mass) == pytest.approx(22.264, abs=1e-9)     # the URDF's total mass
    for i, name in enumerate(JOINTS):                               # free joint first, then the limxsdk order
        assert m.joint(name).qposadr[0] == 7 + i
        assert m.actuator(name).trnid[0] == m.joint(name).id
    for name in ('quat', 'gyro', 'acc'):
        m.sensor(name)
