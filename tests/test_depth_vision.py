import numpy as np
import pytest

from capture_sim.vision import DepthCamera


@pytest.fixture
def depth_camera():
    camera = DepthCamera()
    camera_to_world = np.array([
        [1., 0., 0., 0.],
        [0., 0., 1., -.30],
        [0., -1., 0., .85],
        [0., 0., 0., 1.],
    ])
    camera.set_pose(camera_to_world)
    return camera


def face_depth(camera, center_x=0., noise_m=.003, seed=21):
    """Create independent metric depth pixels for a box's front face."""
    rng = np.random.default_rng(seed)
    u, v = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
    depth_m = .30
    x = (u-camera.K[0, 2])*depth_m/camera.K[0, 0]
    y = (v-camera.K[1, 2])*depth_m/camera.K[1, 1]
    visible = (np.abs(x-center_x) <= .065) & (np.abs(y) <= .065)
    visible &= rng.random(visible.shape) > .02
    depth = np.zeros_like(x, dtype=np.float32)
    depth[visible] = depth_m+rng.normal(0., noise_m, visible.sum())
    return depth


def test_metric_depth_recovers_pad_with_noise_and_holes(depth_camera):
    image = face_depth(depth_camera, center_x=.035)
    result = depth_camera.detect(image, noise_m=.003)

    assert result is not None
    center, covariance, frame, error_m = result
    pad = center-.065*frame[:, 2]
    np.testing.assert_allclose(pad, [.035, .025, .785], atol=.008)
    assert frame[2, 2] > .98
    assert np.linalg.eigvalsh(covariance).min() > 0.
    assert 0. < error_m < .006


def test_two_valid_objects_do_not_yield_a_grasp_target(depth_camera):
    left = face_depth(depth_camera, center_x=-.09)
    right = face_depth(depth_camera, center_x=.09)
    assert depth_camera.detect(left, noise_m=.003) is not None
    assert depth_camera.detect(right, noise_m=.003) is not None

    assert depth_camera.detect(np.maximum(left, right), noise_m=.003) is None
    assert depth_camera.detection_reason == 'ambiguous_targets'
    assert depth_camera.fit_error_m is None


def test_truncated_and_partially_hidden_faces_are_rejected(depth_camera):
    clipped = face_depth(depth_camera, center_x=.275)
    assert np.any(clipped[:, -1] > 0)
    assert depth_camera.detect(clipped, noise_m=.003) is None

    occluded = face_depth(depth_camera)
    occluded[:, depth_camera.width//2+8:] = 0.
    assert depth_camera.detect(occluded, noise_m=.003) is None


def test_invalid_depth_clears_the_previous_fit(depth_camera):
    assert depth_camera.detect(face_depth(depth_camera), noise_m=.003) is not None
    bad_values = [0., -.1, .02, .60, np.nan, np.inf]
    invalid = np.resize(np.asarray(bad_values, dtype=np.float32),
                        (depth_camera.height, depth_camera.width))

    assert depth_camera.detect(invalid, noise_m=.003) is None
    assert depth_camera.fit_error_m is None
