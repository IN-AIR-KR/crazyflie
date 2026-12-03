"""편대 DMPC 오프라인 시험 (ROS 불필요)."""

import numpy as np
import pytest

from crazyflie_formation import offline_sim, settings
from crazyflie_formation.planner import FormationPlanner


def test_square_offsets_follow_route():
    cfg = settings.load(None, {'route': {'start': [0.0, -1.0], 'goal': [0.0, 1.0]}, 'bounds': [[-1.5, -1.8, 0.5], [1.5, 1.8, 1.5]]})
    offsets = settings.formation_offsets(cfg, 4)
    gaps = sorted(np.linalg.norm(a - b) for i, a in enumerate(offsets) for b in offsets[i + 1:])
    assert gaps[:4] == pytest.approx([0.8] * 4) and gaps[4:] == pytest.approx([0.8 * 2**0.5] * 2)
    assert np.allclose(sorted(abs(offsets[:, 0])), 0.4) and np.allclose(offsets[:, 2], 0.0)


def test_rejects_bad_settings():
    with pytest.raises(ValueError):
        FormationPlanner(('a', 'b', 'c', 'd'), settings.load(None, {'route': {'goal': [5.0, 0.0]}}))   # 골이 bounds 밖
    with pytest.raises(ValueError):
        FormationPlanner(('a', 'b', 'c', 'd'), settings.load(None, {'formation': {'spacing': 0.5}}))
    with pytest.raises(ValueError):
        settings.load(None, {'typo': 1})


def test_assignment_avoids_crossing():
    cfg = settings.load()
    planner = FormationPlanner(('cf1', 'cf2', 'cf3', 'cf4'), cfg)
    # 자리의 정반대 순서로 놓아도 가장 가까운 자리를 받는다.
    places = {'cf1': [-0.6, -0.4, 1.0], 'cf2': [-1.4, -0.4, 1.0], 'cf3': [-1.4, 0.4, 1.0], 'cf4': [-0.6, 0.4, 1.0]}
    planner.reset(places, 0.0)
    planner.assign('start')
    for name, slot in planner.slots().items():
        assert np.allclose(slot, places[name], atol=1e-6)


@pytest.mark.parametrize('kind', ['none', 'cross', 'chase', 'hover'])
def test_scenarios_keep_separation(kind):
    cfg = settings.load()
    stats = offline_sim.run(kind, cfg)
    assert stats['min_pair'] > cfg['separation']['minimum'] - 0.04
    assert stats['fallback'] == 0 and stats['final_error'] < 0.05
    assert stats['phase'] == ('READY' if kind == 'hover' else 'ARRIVED')
    if kind != 'none':
        assert stats['min_wand'] > cfg['obstacles']['radius'] - 0.1
