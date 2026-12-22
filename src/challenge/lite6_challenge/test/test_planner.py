from pathlib import Path

import numpy as np
import pytest

from lite6_challenge.board import BoardLayout, flange_from_tcp
from lite6_challenge.configuration import flight_clearance, load_config
from lite6_challenge.planner import (PlanError, check_plan, make_plan, sigma_min_of,
                                     solve, survey)
from lite6_kinematics.forward_kinematics import forward_kinematics

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'challenge.yaml'


@pytest.fixture(scope='module')
def setup():
    cfg = load_config(CONFIG)
    return cfg, BoardLayout.from_config(cfg), np.asarray(cfg['motion']['home'], dtype=float)


def plan(cfg, layout, supply, cell):
    b = cfg['board']
    return make_plan(layout, supply, cell, b['grasp_height'], b['flight_height'],
                     b['wait_height'])


def test_home_is_well_conditioned_and_tool_vertical(setup):
    cfg, layout, home = setup
    assert sigma_min_of(home) > 0.05
    assert forward_kinematics(home)[2, 2] == pytest.approx(-1.0, abs=1e-6)


def test_grasp_pose_accounts_for_the_gripper(setup):
    cfg, layout, home = setup
    q = solve(layout.pose_for('b2', 0.017), home, cfg['tool']['tcp_offset'])
    flange = forward_kinematics(q)
    # A flange fica tcp_offset acima do link_tcp, que está 17 mm acima da bancada.
    assert flange[2, 3] == pytest.approx(-0.006 + 0.017 + cfg['tool']['tcp_offset'], abs=1e-6)


def test_every_cell_from_both_reserves_passes_preflight(setup):
    cfg, layout, home = setup
    for supply in ('x1', 'x5', 'o1', 'o4'):
        for cell in ('a1', 'b1', 'c1', 'a2', 'b2', 'c2', 'a3', 'b3', 'c3'):
            p = check_plan(plan(cfg, layout, supply, cell), home, cfg)
            assert set(p.selected) == {'supply_wait', 'supply_contact', 'supply_flight',
                                       'cell_flight', 'cell_contact'}


def test_wrist_crossing_is_refused_when_not_tolerated(setup):
    cfg, layout, home = setup
    strict = {**cfg, 'motion': {**cfg['motion'], 'wrist_pass': False}}
    with pytest.raises(PlanError) as error:
        check_plan(plan(strict, layout, 'x1', 'b1'), home, strict)
    assert 'singularity' in error.value.reason


def test_unreachable_place_is_refused_with_reason(setup):
    cfg, layout, home = setup
    far = BoardLayout(layout.frame, supply_y=0.60)
    with pytest.raises(PlanError) as error:
        check_plan(plan(cfg, far, 'x1', 'b2'), home, cfg)
    assert error.value.reason


def test_survey_covers_18_places_at_3_heights(setup):
    cfg, layout, home = setup
    rows = survey(layout, cfg, home)
    assert len(rows) == 18 * 3
    assert all(r['status'] == 'ok' for r in rows)
    assert 0 < min(r['manipulability_ratio'] for r in rows) < 1


def test_flight_clearance_meets_pr05_target(setup):
    cfg, _, _ = setup
    assert flight_clearance(cfg) >= 0.020
