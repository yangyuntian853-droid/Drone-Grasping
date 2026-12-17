"""Offline D405 pose and forecast tests, independent of arm control and hardware."""

import cv2
import numpy as np
import pytest

from capture_sim.moving_board import MovingBoard
from capture_sim.pick_vision import camera_tag, depth_plane_pose, moving_tag_position


def test_intercept_forecasts_turns_without_advancing_exposure():
    board = MovingBoard()
    for stamp in np.linspace(0., .4, 8):
        pose = np.eye(4)
        pose[:3, :3] = cv2.Rodrigues(np.array([.1 * stamp, 0., 0.]))[0]
        pose[0, 3] = .01 * stamp
        board.update((stamp, pose, -pose[:3, 2], .18))
    future, normal = board.forecast(.45, .5)
    assert future[0, 3] == pytest.approx(.0095)
    assert normal[1] == pytest.approx(np.sin(.095))
    assert board.stamp == .4 and board.pose[0, 3] == pytest.approx(.004)
    assert board.predict(2.)[0][0, 3] == pytest.approx(.005)
    with pytest.raises(ValueError):
        board.forecast(.45, .71)


def test_moving_depth_corrects_tilt_with_asymmetric_coverage_and_outliers():
    k = np.array([[390., 0., 320.], [0., 390., 240.], [0., 0., 1.]])
    normal = np.array([.6, 0., .8])
    ray = np.array([.15, 0., 1.])
    raw = np.eye(4)
    raw[:3, :3] = np.column_stack(([.8, 0., -.6], normal, [0., -1., 0.]))
    raw[:3, 3] = .383 * ray
    xy = np.column_stack((np.linspace(.09, .16, 90), np.linspace(-.05, .05, 90)))
    depth = .377 * (ray @ normal) / (xy @ normal[:2] + normal[2])
    support = np.column_stack((xy * 390 + k[:2, 2], depth))
    support[:10, 2] += .025
    result = moving_tag_position(raw, .383, k, support)
    assert np.allclose(result[:3, 3], .377 * ray)
    assert np.allclose(result[:3, :3], raw[:3, :3])
    assert moving_tag_position(raw, .383, k, None) is raw
    assert moving_tag_position(raw, .095, k, support) is raw
    support[:, 2] += .025
    assert moving_tag_position(raw, .383, k, support) is None


def test_motion_fit_reduces_a_single_depth_spike_without_enabling_contact():
    moving = MovingBoard()
    for i in range(10):
        pose = np.eye(4)
        pose[0, 3] = .025 * i * .06 + (.010 if i == 9 else 0.)
        assert moving.update((i * .06, pose, np.array([0., 0., -1.]), .210))
    assert moving.raw_velocity[0] > .035
    assert .025 <= moving.speed < .035 and moving.follow_only
    assert moving.position_error > .004 and not moving.capture_window


def test_moving_board_rejects_a_pose_spike_and_predicts_from_the_last_good_frame():
    moving = MovingBoard()
    normal = np.array([0., 0., -1.])
    for stamp in (1., 1.06, 1.12, 1.18, 1.24):
        pose = np.eye(4)
        pose[0, 3] = .010 * (stamp - 1.)
        assert moving.update((stamp, pose, normal, .095))
    spike = pose.copy()
    spike[0, 3] += .030
    assert not moving.update((1.30, spike, normal, .095))
    prediction, direction = moving.predict(1.30)
    assert prediction[0, 3] == pytest.approx(.003)
    assert direction == pytest.approx(normal)
    assert moving.speed == pytest.approx(.010) and not moving.capture_window


def test_tag_pose_faces_camera_and_uses_aligned_depth():
    k = np.array([[391., 0, 312.], [0, 390., 241.], [0, 0, 1.]])
    rvec = np.array([3., .12, .12])
    position = np.array([.02, .01, .19])
    square = np.array([[-.03, .03, 0], [.03, .03, 0], [.03, -.03, 0], [-.03, -.03, 0]])
    pixels, _ = cv2.projectPoints(square, rvec, position, k, None)
    pose = camera_tag(pixels, .192, k, .060)
    assert pose[2, 1] > .9
    assert np.allclose(pose[:3, 3], position * (.192 / .19), atol=1e-6)
    assert camera_tag(pixels, .30, k, .060) is None


def test_marker_interior_depth_disambiguates_two_planar_poses():
    k = np.array([[390., 0, 310.], [0, 390., 242.], [0, 0, 1.]])
    rvec = np.array([3.0991971, -.0303272, -.0000489])
    position = np.array([.0071582, .0133246, .2060969])
    corners = np.array([[265.82, 211.415], [378.484, 209.638], [381.612, 323.293], [267.951, 325.32]])
    grid = np.array([(x, y, 0.) for x in np.linspace(-.018, .018, 9) for y in np.linspace(-.018, .018, 9)])
    points = grid @ cv2.Rodrigues(rvec)[0].T + position
    support = np.column_stack(((points @ k.T)[:, :2] / points[:, 2:], points[:, 2]))
    assert camera_tag(corners, position[2], k, .060) is None
    assert camera_tag(corners, position[2], k, .060, support[:12]) is None
    pose = camera_tag(corners, position[2], k, .060, support)
    assert pose is not None
    assert np.allclose(pose[:3, 3], position, atol=.0003)


def test_intercept_uses_common_refined_pose_despite_noisy_depth_tilt():
    # Near-frontal 60 mm marker around 34 cm. The raw IPPE normals disagree.
    k = np.array([[391.51, 0., 311.84], [0., 390.47, 241.62], [0., 0., 1.]])
    corners = np.array([[302.36, 163.98], [371.62, 163.48], [371.39, 233.23], [302.63, 233.28]])
    uv = np.array([(x, y) for x in np.linspace(314., 360., 13) for y in np.linspace(175., 222., 13)])
    normals = []
    for tilt in [-.00007, .00007]:
        support = np.column_stack((uv, .339 + (uv[:, 0] - 337) * tilt))
        pose = camera_tag(corners, .339, k, .060, support, refine_ambiguous=True)
        assert pose is not None
        normals.append(pose[:3, 1])
    assert np.linalg.norm(normals[0] - normals[1]) < .001
    assert camera_tag(corners, .339, k, .060, None, refine_ambiguous=True) is None
    support[:, 2] += np.where(np.arange(len(uv)) % 2, .015, -.015)
    assert camera_tag(corners, .339, k, .060, support, refine_ambiguous=True) is None


def test_depth_plane_pose_checks_metric_marker_geometry():
    k = np.array([[390., 0, 310.], [0, 390., 242.], [0, 0, 1.]])
    corners = np.array([[250., 182.], [370., 182.], [370., 302.], [250., 302.]])
    support = np.array([(u, v, .195) for u in np.linspace(270., 350., 9) for v in np.linspace(202., 282., 9)])
    normals = [np.array([.08, 0., .997]), np.array([-.08, 0., .997])]
    pose = depth_plane_pose(corners, .195, k, .060, support, normals)
    assert np.allclose(pose[:3, 3], [0., 0., .195], atol=1e-5)
    assert np.allclose(pose[:3, 1], [0., 0., 1.], atol=1e-5)
    assert depth_plane_pose(corners, .195, k, .080, support, normals) is None
