import numpy as np
import pytest
from capture_sim.config import Config
from capture_sim.simulation import Simulation
from capture_sim.spatial import SpatialEstimator


def test_spatial_vibration_identification_and_future_xyz():
    c=Config(workspace='spatial')
    estimator=SpatialEstimator(c)
    def point(t):
        return np.array([.1*t+.006*np.sin(2*np.pi*3*t), .2+.004*np.cos(2*np.pi*3*t), .9+.002*np.sin(2*np.pi*3*t)])
    for i in range(61):
        assert estimator.update(i/30,point(i/30),np.eye(3)*1e-8,np.eye(3))
    assert estimator.frequency == 3.
    np.testing.assert_allclose(estimator.amplitude,[.006,.004,.002],atol=.001)
    np.testing.assert_allclose(estimator.predict(2.05)['p'],point(2.05),atol=.001)
    assert not estimator.update(1., point(1.),np.eye(3)*1e-8,np.eye(3))


def test_spatial_image_keeps_y_and_pose():
    sim=Simulation(Config(workspace='spatial',camera_profile='d405_wrist',
                          spatial_vision='tag',amplitude_deg=10,noise_mm=0,dropout=0))
    sim.observe()
    assert sim.pending
    _, _, source, (p, cov, R, _) = sim.pending[0]
    assert source == 'tag'
    truth=sim.world.site('target')[0]
    assert abs(truth[1])>.05
    np.testing.assert_allclose(p,truth,atol=.015)
    assert cov.shape==(3,3) and R.shape==(3,3)


def test_markerless_depth_tracks_and_seals_a_moving_payload(monkeypatch):
    from capture_sim.vision import TagCamera

    def unexpected_tag_call(*args, **kwargs):
        pytest.fail('Depth-only mode initialized the tag/PnP pipeline')

    monkeypatch.setattr(TagCamera, '__init__', unexpected_tag_call)
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', duration=6))
    while not sim.done:
        sim.step()
    summary = sim.summary()
    assert summary['hold_success']
    assert summary['first_vacuum_source'] == 'depth'
    assert -2 <= summary['first_vacuum_gap_mm'] <= 8
    assert summary['observations_by_source']['tag'] == 0
    assert not summary['preseal_non_cup_contact']
    assert summary['peak_preseal_contact_speed_mps'] < .15


def test_spatial_auto_falls_back_when_tag_is_unreadable(monkeypatch):
    from capture_sim.vision import TagCamera

    monkeypatch.setattr(TagCamera, 'detect', lambda *args: None)
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='auto', duration=4, amplitude_deg=0))
    while not sim.done:
        sim.step()
    assert sim.summary()['hold_success']
    assert sim.summary()['first_vacuum_source'] == 'depth'
    assert any(row['accepted'] and row['source'] == 'depth' for row in sim.observations)


def test_depth_distance_can_veto_valve_even_with_a_nearby_pose(monkeypatch):
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', duration=3, amplitude_deg=0,
                            dropout=0, occlusion_duration=0))
    actual_depth_gap = sim.depth_gap
    observed_near = []

    def depth_plane_recessed(current, tool):
        gap = actual_depth_gap(current, tool)
        if gap is None:
            return None
        if -.002 <= gap <= .008:
            observed_near.append(gap)
        return gap+.025

    monkeypatch.setattr(sim, 'depth_gap', depth_plane_recessed)
    while not sim.done:
        sim.step()
    assert observed_near
    assert sim.summary()['first_vacuum_source'] is None
    assert not any(row['vacuum_on'] for row in sim.records)


def test_depth_gate_clears_on_missing_depth_after_tracking():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', duration=3, amplitude_deg=0,
                            dropout=0, occlusion_start=1.2, occlusion_duration=3))
    while not sim.done:
        sim.step()
    assert sim.summary()['observations_by_source']['depth'] >= 6
    assert sim.snapshot()['depth_gap_mm'] is None
    assert not any(row['vacuum_on'] for row in sim.records)


def test_search_changes_view_and_locks_a_target_hidden_at_home():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', amplitude_deg=0, camera_up_offset=.16,
                            dropout=0, occlusion_duration=0, duration=6))
    home, _ = sim.world.site('wrist_origin')
    sim.step()
    assert sim.detected == 0
    searched_from_new_pose = False
    while not sim.done:
        sim.step()
        if not sim.target_locked:
            assert not sim.vacuum_on
        if sim.phase == 'SEARCH_TARGET':
            wrist, _ = sim.world.site('wrist_origin')
            searched_from_new_pose |= np.linalg.norm(wrist-home) > .04
    assert searched_from_new_pose
    summary = sim.summary()
    assert summary['lock_count'] == 1
    assert summary['first_lock_time_s'] > .5
    assert summary['first_vacuum_source'] == 'depth'
    assert summary['hold_success']
    assert not summary['preseal_non_cup_contact']
    assert summary['peak_preseal_contact_speed_mps'] < .05


def test_search_does_not_grasp_without_any_observations():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', dropout=1, duration=4))
    while not sim.done:
        sim.step()
    assert sim.summary()['viewpoint_search_used']
    assert sim.summary()['lock_count'] == 0
    assert not any(row['vacuum_on'] for row in sim.records)
    assert not sim.summary()['preseal_non_cup_contact']


def test_occlusion_releases_then_reacquires_the_target_lock():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision='depth', dropout=0, duration=10,
                            occlusion_start=.7, occlusion_duration=.7))
    released = False
    while not sim.done:
        sim.step()
        if sim.lock_count == 1 and not sim.target_locked:
            released = True
            assert not sim.vacuum_on
    assert released
    assert sim.summary()['lock_count'] >= 2
    assert sim.summary()['hold_success']
    assert not sim.summary()['preseal_non_cup_contact']


@pytest.mark.parametrize('mode, frequency, force', [('auto', 5, 1.25), ('depth', 6, 1)])
def test_weak_fast_vibration_keeps_a_seal(mode, frequency, force):
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            spatial_vision=mode, vibration_hz=frequency,
                            vibration_force=force, duration=7))
    while not sim.done:
        sim.step()
    summary = sim.summary()
    assert summary['hold_success']
    assert summary['peak_preseal_contact_speed_mps'] < .15
    assert not summary['preseal_non_cup_contact']


def test_vacuum_starts_only_after_contact_gates_and_vents_on_stale():
    sim=Simulation(Config(workspace='spatial',camera_profile='d405_wrist',amplitude_deg=0,
                          noise_mm=0,dropout=0,occlusion_duration=0,duration=3))
    assert not sim.vacuum_on
    while not sim.done:sim.step()
    assert any(r['vacuum_on'] for r in sim.records)
    assert sim.capture_time is not None
    assert not sim.vacuum_on  # end-of-experiment output is closed
    assert sim.max_penetration<.001
    sim.world.data.time += 1
    sim.control()
    assert not sim.vacuum_on and sim.plan is None


def test_spatial_motion_and_prediction_have_three_coordinates():
    sim=Simulation(Config(workspace='spatial',camera_profile='d405_wrist',duration=1,dropout=1))
    while not sim.done:sim.step()
    xyz=np.array([[r['target_x'],r['target_y'],r['target_z']] for r in sim.records])
    assert np.all(np.ptp(xyz,axis=0)>.01)
    assert not any(r['vacuum_on'] for r in sim.records)
    assert sim.snapshot()['scene_geometry']


def test_slow_spatial_swing_is_not_reported_as_micro_vibration():
    estimator=SpatialEstimator(Config(workspace='spatial'))
    for i in range(120):
        t=i/30
        theta=.4*np.cos(3.2*t)
        p=np.array([.8*np.sin(theta), .1*np.sin(2.7*t), 1.7-.8*np.cos(theta)])
        estimator.update(t,p,np.eye(3)*9e-6,np.eye(3))
    assert estimator.frequency == 0


def test_i16_joint_units_forward_kinematics_and_home_stability():
    import mujoco
    from capture_sim.aubo import JOINTS, MODEL, rotation_rpy
    from capture_sim.spatial import SpatialWorld

    world = SpatialWorld(Config(workspace='spatial'))
    transform = np.eye(4)
    transform[:3, 3] = [.36, -.48, .2]
    for joint, angle in zip(MODEL['joints'], world.home):
        origin = np.eye(4)
        origin[:3, :3] = rotation_rpy(np.fromstring(joint['origin']['rpy'], sep=' '))
        origin[:3, 3] = np.fromstring(joint['origin']['xyz'], sep=' ')
        turn = np.eye(4)
        turn[:3, :3] = rotation_rpy([0., 0., angle])
        transform = transform @ origin @ turn
    np.testing.assert_allclose(world.site('wrist_origin')[0], transform[:3, 3], atol=1e-8)
    for name in JOINTS:
        joint = world.model.joint(name)
        assert joint.type[0] == mujoco.mjtJoint.mjJNT_HINGE
        np.testing.assert_allclose(joint.range, [-2*np.pi, 2*np.pi])
    for _ in range(100):
        world.step(world.home, np.zeros(6))
    np.testing.assert_allclose(world.data.qpos[world.arm_q], world.home, atol=.002)


def test_i16_ik_preserves_physics_state():
    from capture_sim.aubo import inverse_kinematics
    from capture_sim.spatial import SpatialWorld

    world = SpatialWorld(Config(workspace='spatial'))
    before = world.data.qpos.copy()
    result = inverse_kinematics(world, np.array([.05, .03, .70, 0., 0., 0.]), world.home)
    assert result is not None
    np.testing.assert_array_equal(world.data.qpos, before)
    np.testing.assert_allclose(world.ik_data.site_xpos[world.model.site('wrist_origin').id],
                               [.05, .03, .70], atol=.0001)


def test_default_swing_captures_and_holds_with_delayed_noisy_images():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist', duration=6))
    while not sim.done:
        sim.step()
    assert sim.summary()['hold_success']
    assert sim.hold_duration >= 1
    assert sim.seal_losses == 0
    assert sim.max_penetration < .002
    assert not sim.vacuum_on and not sim.world.data.eq_active[0]
    assert sim.summary()['forecast_samples'] > 0
    assert sim.summary()['forecast_rmse_mm'] < 10


def test_large_swing_avoids_a_fast_impact_before_suction():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist',
                            amplitude_deg=35, seed=19))
    while not sim.done:
        sim.step()
    summary = sim.summary()
    assert summary['hold_success']
    assert summary['peak_preseal_contact_speed_mps'] < .15
    assert summary['preseal_contact_impulse_ns'] < .15
    assert not summary['preseal_non_cup_contact']


def test_expired_vision_prevents_new_suction_command():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist', duration=6))
    while sim.time < .8:
        sim.step()
    assert not sim.attached
    sim.world.data.time += 1
    sim.vacuum_on = True
    sim.control()
    assert not sim.vacuum_on and sim.plan is None
    assert not sim.snapshot()['target_locked']


def test_suction_cannot_attach_from_residual_pressure_without_a_seal():
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist', dropout=1))
    sim.pressure_kpa = -60
    sim.sealing = sim.c.seal_time
    sim.step()
    assert not sim.attached and sim.capture_time is None
    assert not sim.world.data.eq_active[0]


def test_model_specific_acceleration_defaults_preserve_explicit_settings():
    assert Config().joint_accel == 10
    assert Config(workspace='spatial').joint_accel == 20
    assert Config(workspace='spatial', joint_accel=12).joint_accel == 12


@pytest.mark.parametrize('settings', [
    dict(motion_profile='mixed', duration=18),
    dict(vibration_force=1),
])
def test_disturbed_motion_reaches_sustained_suction_hold(settings):
    sim = Simulation(Config(workspace='spatial', camera_profile='d405_wrist', **settings))
    while not sim.done:
        sim.step()
    summary = sim.summary()
    assert summary['hold_success']
    assert not summary['preseal_non_cup_contact']
    assert summary['peak_preseal_contact_speed_mps'] < .15
    assert sim.max_penetration < .002


@pytest.mark.parametrize('length', [.35, 1.15])
def test_observation_home_adapts_to_supported_pendulum_lengths(length):
    from capture_sim.spatial import SpatialWorld

    world = SpatialWorld(Config(workspace='spatial', length=length))
    np.testing.assert_allclose(world.site('wrist_origin')[0], [0, 0, 1.7-length-.25], atol=.0001)
