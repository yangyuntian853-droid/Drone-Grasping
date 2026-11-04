import numpy as np
import pytest
from capture_sim.config import Config
from capture_sim.estimation import Estimator
from capture_sim.geometry import point, ik, fk
from capture_sim.simulation import Simulation
from capture_sim.vision import TagCamera


def test_config_rejects_nonfinite_and_invalid():
    for kwargs in ({'length': 0}, {'noise_mm': float('nan')}, {'duration': float('inf')}, {'method': 'bad'}, {'seed': 1.5}):
        with pytest.raises(ValueError): Config(**kwargs)


def test_inverse_kinematics_roundtrip_and_unreachable():
    for p in ([0, .9], [-.3, 1.], [.3, .7]):
        q = ik(p, .3)
        assert q is not None
        np.testing.assert_allclose(fk(q)[1], p, atol=1e-10)
    assert ik([5, 5], 0) is None


def test_camera_runs_from_pixels_only():
    cam = TagCamera()
    rng = np.random.default_rng(2)
    for angle in (-.4, 0, .4):
        expected = point(angle, .8)
        image = cam.render(expected, angle, rng, 0)
        result = cam.detect(image, 0)
        assert result is not None
        assert np.linalg.norm(result[0]-expected) < .015
    assert cam.detect(np.full((480, 640), 238, np.uint8), 0) is None


def test_delayed_filter_timestamp_and_prediction_are_not_mutated():
    est = Estimator(Config(observation='position'))
    est.update(0, point(.3, .8), np.eye(2)*1e-5)
    est.update(.03, point(.295, .8), np.eye(2)*1e-5)
    x, P = est.x.copy(), est.P.copy()
    est.predict(.5)
    assert est.t == .03
    np.testing.assert_array_equal(est.x, x)
    np.testing.assert_array_equal(est.P, P)
    assert not est.update(.02, point(.3, .8), np.eye(2)*1e-5)
    assert not est.update(.04, np.array([100, 100]), np.eye(2)*1e-5)


def test_dropout_and_stale_observations_cannot_authorize_capture():
    sim = Simulation(Config(dropout=1, observation='position', duration=1))
    while not sim.done: sim.step()
    assert sim.capture_time is None and sim.plan is None
    assert sim.summary()['forecast_rmse_mm'] is None
    sim = Simulation(Config(latency_ms=400, max_age=.2, observation='position', duration=1))
    while not sim.done: sim.step()
    assert sim.phase == 'STALE' and sim.plan is None and sim.capture_time is None


def test_same_observations_without_contact_and_determinism():
    sims = [Simulation(Config(method=m, observation='position', duration=2)) for m in ('cv', 'ekf', 'ekf')]
    for sim in sims:
        # Keep the robot parked so physical contact cannot change the input
        # trajectory differently for different controllers.
        sim.control = lambda: None
        while not sim.done: sim.step()
    assert [s.detected for s in sims] == [sims[0].detected]*3
    np.testing.assert_array_equal(sims[0].measurement, sims[1].measurement)
    assert sims[1].summary() == sims[2].summary()
    assert sims[1].summary()['forecast_rmse_mm'] < sims[0].summary()['forecast_rmse_mm']


def test_filter_covariance_remains_positive_and_arm_finite():
    sim = Simulation(Config(observation='position', duration=3, noise_mm=10))
    while not sim.done:
        sim.step()
        if sim.estimator.P is not None:
            assert np.linalg.eigvalsh(sim.estimator.P).min() >= -1e-10
        assert np.isfinite(sim.world.data.qpos).all()
        assert (np.abs(sim.world.command_velocity) <= sim.c.joint_speed+1e-9).all()


def test_image_estimator_recovers_after_occlusion_without_contact():
    sim = Simulation(Config(duration=8, seed=19))
    original_step = sim.world.step
    sim.world.step = lambda desired: original_step(None)
    phases = set()
    while not sim.done:
        sim.step(); phases.add(sim.phase)
    assert 'STALE' in phases
    assert sim.phase in {'INTERCEPT', 'APPROACH'}
    assert sim.summary()['forecast_rmse_mm'] < 20
    assert all(x['t_delivery'] >= x['t_capture']+.1-1e-8 for x in sim.observations)
    assert all(abs(x['t_evaluated']-x['t_target']) < sim.c.dt+1e-8 for x in sim.prediction_records)


def test_collision_enabled_and_physical_contact_surface_geometry():
    from capture_sim.geometry import contact_point, wrist_goal, TOOL_LENGTH, up_axis
    from capture_sim.world import World
    w = World(Config())
    assert np.all(w.model.geom_contype == 1)
    for angle in (-.4, 0., .4):
        center = point(angle, .8)
        q = ik(wrist_goal(center, angle, gap=0), angle)
        assert q is not None
        rim = fk(q)[1]+TOOL_LENGTH*up_axis(angle)
        np.testing.assert_allclose(rim, contact_point(center, angle), atol=1e-10)
        assert np.linalg.norm(rim-center) > .06


@pytest.mark.parametrize('amplitude,seed', [(10, 0), (25, 7), (50, 19), (65, 42)])
def test_collision_penetration_remains_submillimeter(amplitude, seed):
    sim = Simulation(Config(amplitude_deg=amplitude, seed=seed, duration=12))
    while not sim.done: sim.step()
    assert sim.max_penetration < .001, sim.summary()
    assert sim.estimator.accepted > 20
    if amplitude == 25:
        assert sim.capture_time is not None


def test_three_consistent_observations_recover_after_motion_change():
    est = Estimator(Config())
    for i in range(20):
        est.update(i/30, point(0, .8), np.eye(2)*1e-6)
    for i in range(3):
        t = (20+i)/30
        est.update(t, point(.30+.5*i/30, .8), np.eye(2)*1e-6)
    assert est.recoveries == 1
    assert abs(est.x[1]-.5) < .01
    assert est.acquisition_count == 1  # reacquisition must not authorize immediate contact
    assert np.linalg.eigvalsh(est.P).min() > 0


def test_single_outlier_does_not_trigger_recovery_and_isolated_outlier_is_cleared():
    est = Estimator(Config())
    for i in range(20): est.update(i/30, point(0, .8), np.eye(2)*1e-6)
    assert not est.update(20/30, point(.3, .8), np.eye(2)*1e-6)
    assert est.update(21/30, point(0, .8), np.eye(2)*1e-6)
    assert not est.change_candidates and est.recoveries == 0
    # Even after a long gap, impossible radius must not initialize a new target.
    assert not est.update(2., [100., 100.], np.eye(2)*1e-6)
    assert est.t == 21/30
