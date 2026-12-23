"""Forecast quality and exposure time, with no control or camera connection."""
import numpy as np
import pytest

from capture_sim.adaptive_mpc import AdaptiveForecast
from capture_sim.moving_board import MovingBoard


def test_confidence_has_no_effect_on_raw_guards_or_exposure_time():
    board = MovingBoard()
    adaptive = AdaptiveForecast()
    goal = np.eye(4)
    for i in range(10):
        goal[0, 3] = .00005 * (-1)**i
        board.update((i*.06, goal, np.array([0., 0., 1.]), .17))
    original = board.pose.copy()
    filtered = adaptive.update(board)
    assert adaptive.weights == (0., 0.)
    assert adaptive.update(board) is filtered
    assert np.array_equal(board.pose, original)
    assert board.stamp == filtered.stamp
    for i in range(10, 28):
        goal[0, 3] = .010 * (i-9)*.06
        board.update((i*.06, goal, np.array([0., 0., 1.]), .17))
        adaptive.update(board)
    assert adaptive.weights == pytest.approx((1., 0.))
    board.angle_error = np.deg2rad(4.)
    board.stamp += .06
    filtered = adaptive.update(board)
    assert adaptive.weights == (0., 0.)
    assert np.linalg.norm(filtered.velocity) == 0 and board.speed > .009
