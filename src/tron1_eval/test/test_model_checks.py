"""check_sim and check_wheels on tron1_sim's MuJoCo model (a few seconds each)."""
import pytest

from tron1_eval import check_sim, check_wheels
from tron1_eval.robot_model import passed


@pytest.mark.parametrize('check', [check_sim, check_wheels], ids=['check_sim', 'check_wheels'])
def test_check(check):
    results, info = check.run()
    failed = [f'{r.name}: {r.value:+.6f} (expected {r.expected:+.6f} +- {r.tol:g})' for r in results if not passed(r)]
    assert not failed, '\n'.join(failed + list(info))
