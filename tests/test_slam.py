import math

import numpy as np
import pytest

from pyrobot.slam import (
    Fix, Known, Log, Noise, Sighting, build_linear, dead_reckoning, first_guess, residuals,
    simulate, solve_linear, solve_nonlinear, without_loop_closure,
)


def position_error(poses, truth) -> float:
    return float(np.sqrt(np.mean(np.sum((poses[:, :2] - truth.poses[:, :2]) ** 2, axis=1))))


def test_small_example_by_hand():
    """Moved 0.50 m; the marker went from 1.50 to 1.02 m: 0.48 m."""
    noise = Noise(start=1e-6, move_floor=0.03, move_ratio=0, sight_floor=0.01, sight_ratio=0)
    log = Log([0, 0], [(0.50, 0)], [Sighting(0, 24, 1.50, 0), Sighting(1, 24, 1.02, 0)])
    s = solve_linear(log, noise)
    assert s.poses[1, 0] == pytest.approx(0.50 - 0.02 * 9 / 11, abs=1e-6)
    assert s.markers[24][0] == pytest.approx(1.5018, abs=1e-4)
    assert math.sqrt(s.pose_cov[1, 0, 0]) == pytest.approx(math.sqrt(18 / 11) / 100, rel=1e-3)
    assert s.dof == 2  # one spare equation in x, one in y


def test_each_marker_seen_once_changes_nothing():
    log = Log([0, 0.3, 0.6], [(0.5, 0), (0.5, 0)], [Sighting(0, 1, 1, 0), Sighting(2, 2, 1, 0.2)])
    s = solve_linear(log)
    assert s.dof == 0
    assert s.cost == pytest.approx(0, abs=1e-12)
    assert np.allclose(s.poses, dead_reckoning(log))


def test_without_the_start_row_the_origin_is_free():
    _, log = simulate(np.random.default_rng(0))
    A, _ = build_linear(log, Noise())
    assert np.linalg.matrix_rank(A) == A.shape[1]
    assert np.linalg.matrix_rank(A[2:]) == A.shape[1] - 2


def test_jacobian_matches_finite_differences():
    _, log = simulate(np.random.default_rng(1))
    noise = Noise()
    log.known = {24: Known(2.5, 0.4, 0.05), 99: Known(1, 1, 0.1)}
    log.fixes = [Fix(5, 2.0, 0.1, 0.7)]
    w = first_guess(log)
    _, J = residuals(w, log, noise)
    eps = 1e-6
    for j in range(len(w)):
        e = np.zeros(len(w))
        e[j] = eps
        numeric = (residuals(w + e, log, noise)[0] - residuals(w - e, log, noise)[0]) / (2 * eps)
        assert np.allclose(J[:, j], numeric, atol=1e-4, rtol=1e-5)


def test_trusted_gyro_gives_the_linear_answer():
    _, log = simulate(np.random.default_rng(2))
    noise = Noise(turn=1e-7)
    noise_linear = Noise()
    linear, nonlinear = solve_linear(log, noise_linear), solve_nonlinear(log, noise)
    # The start heading is a prior too: allow for its tiny freedom.
    assert np.allclose(linear.poses, nonlinear.poses, atol=2e-3)


def test_better_than_dead_reckoning():
    errors = []
    for seed in range(30):
        truth, log = simulate(np.random.default_rng(seed))
        errors.append([position_error(p, truth) for p in (
            dead_reckoning(log), solve_linear(log).poses, solve_nonlinear(log).poses)])
    dead, linear, nonlinear = np.mean(errors, axis=0)
    assert nonlinear < linear < dead


def test_closing_the_loop_corrects_the_end_of_the_path():
    stop = 24  # back at the start
    errors = []
    for seed in range(30):
        truth, log = simulate(np.random.default_rng(seed))
        errors.append([
            np.linalg.norm(solve_nonlinear(a_log).poses[stop, :2] - truth.poses[stop, :2])
            for a_log in (log, without_loop_closure(log))
        ])
    closed, still_open = np.mean(errors, axis=0)
    assert closed < 0.6 * still_open


def test_uncertainty_is_honest():
    """The truth falls in the 95 % ellipses about 95 % of the time, and the
    reduced cost is about 1."""
    inside, reduced = [], []
    for seed in range(60):
        truth, log = simulate(np.random.default_rng(seed))
        s = solve_nonlinear(log)
        reduced.append(s.reduced_cost)
        for k, m in s.markers.items():
            e = m - truth.markers[k]
            inside.append(e @ np.linalg.solve(s.marker_cov[k], e) < 5.991)  # chi2, 2 dof
    assert 0.90 < np.mean(inside) < 0.99
    assert np.mean(reduced) == pytest.approx(1, abs=0.1)


def test_known_markers_place_the_start():
    """The whole drive, elsewhere on the map: both solvers find where."""
    truth, log = simulate(np.random.default_rng(3))
    shift = np.array([0.8, -0.5])
    log.known = {k: Known(*(m + shift), 0.01) for k, m in truth.markers.items()}
    log.start = (0.7, -0.3)
    noise = Noise(start=0.3, start_turn=0.2)
    for s in (solve_linear(log, noise), solve_nonlinear(log, noise)):
        assert np.linalg.norm(s.poses[0, :2] - shift) < 0.08
        assert s.dof > 0
