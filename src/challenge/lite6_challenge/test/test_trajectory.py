import numpy as np
import pytest

from lite6_challenge.trajectory import (SpeedProfile, final_approach, joint_move,
                                        joint_move_duration, straight_line)


def pose(x, y, z):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


def test_straight_line_from_rest_to_rest_respects_peak():
    samples = straight_line(pose(0, 0, 0), pose(0.10, 0, 0), 0.01,
                            v_start=0.0, v_end=0.0, v_peak=0.06, acceleration=0.12)
    np.testing.assert_allclose(samples[0].T[:3, 3], [0, 0, 0])
    np.testing.assert_allclose(samples[-1].T[:3, 3], [0.10, 0, 0])
    speeds = [s.speed for s in samples]
    assert speeds[0] == pytest.approx(0.0) and speeds[-1] == pytest.approx(0.0)
    assert max(speeds) == pytest.approx(0.06)
    assert all(np.linalg.norm(s.twist[3:]) == 0.0 for s in samples)


def test_sampled_distance_matches_speed():
    samples = straight_line(pose(0, 0, 0), pose(0.05, 0, 0), 0.005,
                            v_start=0.0, v_end=0.0, v_peak=0.05, acceleration=0.25)
    xs = np.array([s.T[0, 3] for s in samples])
    ts = np.array([s.time for s in samples])
    measured = np.diff(xs) / np.diff(ts)
    mid = 0.5 * (np.array([s.speed for s in samples[1:]]) +
                 np.array([s.speed for s in samples[:-1]]))
    np.testing.assert_allclose(measured, mid, atol=2e-3)


def test_triangular_profile_for_short_moves():
    profile = SpeedProfile.plan(0.004, 0.0, 0.0, 0.1, 0.25)
    assert profile.v_cruise < 0.1
    assert profile.at(profile.duration)[0] == pytest.approx(0.004)


def test_final_approach_speed_law():
    end = pose(0, 0, 0)
    samples = final_approach(pose(0, 0, 0.06), end, 0.02, 0.01, v_peak=0.06,
                             v_contact=0.01, acceleration=0.12, guard=0.005)
    final = [s for s in samples if s.T[2, 3] <= 0.0200001]
    assert final and max(s.speed for s in final) <= 0.0100001
    transit = [s.speed for s in samples if s.T[2, 3] > 0.025]
    assert max(transit) == pytest.approx(0.06)
    # Descida monotónica depois do pico.
    speeds = [s.speed for s in samples]
    peak = int(np.argmax(speeds))
    assert all(a >= b - 1e-12 for a, b in zip(speeds[peak:], speeds[peak + 1:]))
    np.testing.assert_allclose(samples[-1].T, end)


def test_joint_move_duration_limits_tcp_and_joint_speed():
    def tcp(q):
        return np.array([np.cos(q[0]), np.sin(q[0]), 0.0]) * 0.3
    q0, q1 = np.zeros(6), np.array([1.0, 0, 0, 0, 0, 0])
    duration = joint_move_duration(q0, q1, tcp, v_peak=0.1, qdot_max=1.5)
    path = joint_move(q0, q1, duration, 0.01)
    ts = np.array([t for t, _ in path])
    ps = np.array([tcp(q) for _, q in path])
    qs = np.array([q for _, q in path])
    assert np.max(np.linalg.norm(np.diff(ps, axis=0), axis=1) / np.diff(ts)) <= 0.1
    assert np.max(np.abs(np.diff(qs, axis=0)) / np.diff(ts)[:, None]) <= 1.5
