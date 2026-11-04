import numpy as np
import pytest
from capture_sim.config import Config
from capture_sim.estimation import Estimator
from capture_sim.geometry import point, wrist_goal, ik
from capture_sim.simulation import Simulation
from capture_sim.world import World


def test_adaptive_state_recovery_covariance_and_prediction_purity():
    est = Estimator(Config(method='adaptive'))
    for i in range(90):
        est.update(i/30, point(.1*np.sin(i/15), .8), np.eye(2)*1e-5)
    x, P = est.x.copy(), est.P.copy()
    for t in (3., 3.2, 3.7):
        state = est.predict(t)
        assert np.linalg.eigvalsh(state['cov']).min() > 0
    np.testing.assert_array_equal(x, est.x)
    np.testing.assert_array_equal(P, est.P)
    assert est.x.shape == (3,) and np.linalg.eigvalsh(P).min() > 0
    assert not est.update(3., point(0., .8), -np.eye(2))
    assert est.update(4., point(0., .8), np.eye(2)*1e-5)
    assert est.acquisition_count == 1 and est.x.shape == (3,)


def test_compensation_entry_and_stale_cancels_feedforward():
    sim = Simulation(Config(method='adaptive', controller='compensated'))
    for i in range(6):
        sim.estimator.update(i/30, point(0., .8), np.eye(2)*1e-6)
    sim.world.data.time = .2
    sim.world.data.qpos[1:] = ik(wrist_goal(point(0., .8), 0), 0)
    import mujoco
    mujoco.mj_forward(sim.world.model, sim.world.data)
    sim.control()
    assert sim.phase == 'COMPENSATE' and sim.desired_velocity is not None
    sim.world.data.time = 1.
    sim.control()
    assert sim.phase == 'STALE' and sim.desired_velocity is None and sim.plan is None


def test_velocity_feedforward_reduces_small_command_oscillation_lag():
    errors = []
    physical_errors = []
    for enabled in (False, True):
        world = World(Config())
        origin = world.command.copy()
        residuals = []
        physical_residuals = []
        for i in range(600):
            t = i*world.c.dt
            desired = origin + np.array([.015*np.sin(4*t), 0, 0])
            velocity = np.array([.06*np.cos(4*t), 0, 0])
            world.step(desired, velocity if enabled else None)
            if t > 1:
                residuals.append(np.linalg.norm(world.command-desired))
                physical_residuals.append(np.linalg.norm(world.data.qpos[1:]-desired))
            assert np.max(abs(world.command_velocity)) <= world.c.joint_speed
        errors.append(np.mean(residuals))
        physical_errors.append(np.sqrt(np.mean(np.square(physical_residuals))))
    assert errors[1] < errors[0]*.2
    assert physical_errors[1] < physical_errors[0]*.8


@pytest.mark.parametrize('motion', ['driven', 'mixed', 'impulse'])
def test_new_motion_runs_with_limits_and_collision(motion):
    sim = Simulation(Config(method='adaptive', controller='compensated',
                            motion_profile=motion, observation='position', duration=4))
    while not sim.done:
        sim.step()
        assert np.isfinite(sim.world.data.qpos).all()
        assert np.max(abs(sim.world.command_velocity)) <= sim.c.joint_speed+1e-9
    assert sim.estimator.accepted > 20
    assert sim.max_penetration < .001
