"""Offline dynamic hover checks with no robot transport."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from capture_sim.dynamic_mpc import BASE_TARGET, BURST_TARGET, FACETS, PEAK, DynamicSpeed, braking_speed
from capture_sim.moving_board import MovingBoard
from capture_sim.zone_mpc import HoverZone
from test_adaptive_mpc import Immediate, commands
from test_hover_mpc import HOME, control, i16_fk, mpc_cell


def test_facets_remain_inside_euclidean_cap_and_improve_diagonal():
    rays = np.random.default_rng(23).normal(size=(5000, 3))
    gauge = np.max(np.abs(rays @ FACETS.T), axis=1)
    assert np.all(gauge >= np.linalg.norm(rays, axis=1) - 1e-12)
    assert np.all(gauge <= np.sum(np.abs(rays), axis=1) + 1e-12)
    assert np.max(np.abs(FACETS @ np.array([1., 1., 0.]))) == pytest.approx(np.sqrt(2))
    assert PEAK[0] < .025 and PEAK[1] < .14


def test_latency_quality_jacobian_and_brake_reduce_speed():
    speed = DynamicSpeed(np.eye(4))
    board = SimpleNamespace(position_error=.001, angle_error=.001)
    def caps(jac=np.eye(6), gap=.080, q=np.zeros(6)):
        return speed.limits(np.eye(4), jac, q, np.zeros(6), board, [gap]*10,
                            -np.ones(6), np.ones(6), .135*np.ones(6))
    assert np.allclose(caps()[0], PEAK)
    speed.image_age = .135
    assert np.all(caps()[0] < PEAK)
    speed.image_age = .020
    board.position_error = .004
    assert np.all(caps()[0] < PEAK)
    board.position_error = .001
    assert np.all(caps(jac=np.diag([1., 1., 1., .01, 1., 1.]))[0] < PEAK)
    assert caps(gap=.063)[0][0] < PEAK[0]
    assert caps(q=np.array([.975, 0., 0., 0., 0., 0.]))[1][0] < .135
    with pytest.raises(RuntimeError, match="制动余量"):
        caps(gap=.057)
    assert braking_speed(.010, .05, .2) < braking_speed(.010, .05, .1)


def test_burst_only_with_recoverable_motion_and_cooldown():
    gov = DynamicSpeed(np.eye(4))
    board = MovingBoard(follow_limits=BASE_TARGET)
    normal = np.array([0., -1., 0.])
    plate = np.eye(4)
    zone = HoverZone(plate, .06)
    for i in range(9):
        plate[0, 3] = .045*i*.05
        board.update((.05*i, plate, normal, .175))
    actual = control.HoverIntercept.hover(plate, normal)
    def admit(t, fresh=True):
        board.stamp = t
        return gov.admit(board, actual, normal, t+.01, fresh, zone)
    assert admit(.4, False) is None
    assert admit(.4) is not None and board.follow_limits == BURST_TARGET
    assert admit(.59) is None and board.follow_limits == BASE_TARGET
    board.velocity *= 0
    assert admit(.60) is None
    board.velocity[0] = .045
    assert admit(.61) is None
    board.velocity[1] = .022
    assert admit(1.) is None
    board.velocity[:] = [.060, 0., 0.]
    assert admit(1.1) is None
    board.velocity[0] = .045
    actual[0, 3] += .060
    assert admit(1.2) is None and board.follow_limits == BASE_TARGET


@pytest.mark.parametrize("mode, other", [("mpc_dynamic", "mpc_zone"), ("mpc_rolling", "mpc_dynamic"),
                                         ("mpc_dynamic", "mpc_rolling")])
def test_dynamic_requires_its_own_dry_run(monkeypatch, mode, other):
    device = SimpleNamespace(state=lambda: {"phase":"live"})
    session = control.PickSession(device, device, "fake", "", "rob1", ".")
    session.status = {"phase":"mpc_ready", "control_mode":other}
    for action in ("start", "preposition", "hover_test", "hover_plan"):
        with pytest.raises(ValueError):
            session.action(action, mode)
    cell = mpc_cell(monkeypatch)
    result = cell.run(monkeypatch, mode=mode, action="plan")
    assert result["phase"] == "mpc_ready" and result["control_mode"] == mode, result
    assert 0 < result["dynamic_linear"] <= 24.6 and 0 < result["dynamic_angular"] <= 7.8
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


@pytest.mark.parametrize("mode", ["mpc_dynamic", "mpc_rolling"])
@pytest.mark.parametrize("issue", ["", "ik", "loss", "near", "jitter", "jump", "acceleration"])
def test_dynamic_never_replays_or_grasps(monkeypatch, issue, mode):
    cell = mpc_cell(monkeypatch, issue)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    if issue == "jitter":
        wait = cell.wait
        cell.wait = lambda t: wait(t + (.045 if commands(cell) else 0.))
    if issue in ("jump", "acceleration"):
        span = control.JointSpline.span
        def broken(self, q):
            points = span(self, q)
            points[1, 3] += .07 if issue == "jump" else .003
            return points
        monkeypatch.setattr(control.JointSpline, "span", broken)
    state = cell.run(monkeypatch, mode=mode, cancel_at=2.)
    if issue:
        assert state["phase"] == "fault", state
        if issue in ("jump", "acceleration", "ik"):
            assert not commands(cell)
        if issue == "jitter":
            assert "超限" in state["error"] and len(commands(cell)) == 1
    else:
        sent = commands(cell)
        assert state["phase"] == "stopped" and len(sent)>25, state
        assert np.allclose(np.diff([t for t,args in sent]), .030)
        values = np.array([HOME]*3 + [args[0] for _,args in sent])
        for limit in (.1351, .442, 6.03):
            values = np.diff(values, axis=0)/.030
            assert np.max(np.abs(values)) <= limit
    assert not cell.servo_mode and cell.runtime == "Stopped"
    assert not any(name.startswith("IoControl.set") for _,name,_ in cell.commands)


@pytest.mark.parametrize("mode", ["mpc_dynamic", "mpc_rolling"])
def test_long_translation_and_yaw_keep_flange_origin(monkeypatch, mode):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    home = i16_fk(HOME)
    axis = -home[:3, 2]
    events = []
    publish = control.PickSession.publish

    def sample(_):
        actual = i16_fk(cell.position)
        board = home.copy()
        t = max(cell.now - 1., 0.)
        board[:3, 3] += -.080*axis + .012*t*home[:3, 0]
        board[:3, :3] = cv2.Rodrigues(axis*np.deg2rad(3.*t))[0] @ home[:3, :3]
        return actual, (control.time()-.025, board, axis, .175)

    def record(session, phase, **data):
        if phase == "mpc_dual_follow":
            events.append(data)
        publish(session, phase, **data)

    cell.sample = sample
    monkeypatch.setattr(control.PickSession, "publish", record)
    state = cell.run(monkeypatch, mode=mode, cancel_at=11.)
    assert not cell.servo_mode and cell.runtime == "Stopped"
    assert not any(n.startswith("IoControl.set") for _, n, _ in cell.commands)
    if mode == "mpc_dynamic":
        assert state["phase"] == "fault" and "全局边界" in state["error"], state
        return
    assert state["phase"] == "stopped", state
    last = events[-1]
    assert last["zone_total_mm"] > 115 and last["zone_total_deg"] > 29
    assert last["zone_rolls"] >= 5 and last["target_offset_mm"] < 20
    assert 0 < last["flange_room_mm"] < 175 and 0 < last["flange_room_deg"] < 15
    assert all(e["flange_room_mm"] >= 0 and e["flange_room_deg"] >= 0 for e in events)
    assert np.allclose(np.diff([t for t, _ in commands(cell)]), .030)


@pytest.mark.parametrize("fault, message", [
    ("translation", "240 mm"), ("rotation", "法兰"), ("jump", "滚动参考范围"), ("feedback", "反馈已过期"),
])
def test_rolling_aborts_before_next_write(monkeypatch, fault, message):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    if fault == "feedback":
        original = cell.line_feedback
        def feed(**kwargs):
            stream = original(**kwargs)
            snapshot = stream.snapshot
            def read(*args):
                if commands(cell):
                    raise RuntimeError("机械臂状态反馈已过期。")
                return snapshot(*args)
            stream.snapshot = read
            return stream
        cell.line_feedback = feed
    elif fault == "jump":
        original = cell.sample
        def sample(servo):
            actual, observation = original(servo)
            if commands(cell):
                observation[1][:3, 3] += .050*actual[:3, 0]
            return actual, observation
        cell.sample = sample
    else:
        original = control.AdaptiveMpcServo.validate_point
        def corrupt_pose(servo, q):
            pose, v, a = original(servo, q)
            if commands(cell):
                pose = pose.copy()
                if fault == "translation":
                    pose[:3, 3] += .241*pose[:3, 0]
                else:
                    pose[:3, :3] = pose[:3, :3] @ cv2.Rodrigues(np.array([0., 0., .46]))[0]
            return pose, v, a
        monkeypatch.setattr(control.AdaptiveMpcServo, "validate_point", corrupt_pose)
    state = cell.run(monkeypatch, mode="mpc_rolling", cancel_at=2.)
    assert state["phase"] == "fault" and message in state["error"], state
    assert len(commands(cell)) == 1
    assert not cell.servo_mode and cell.runtime == "Stopped"
    assert not any(n.startswith("IoControl.set") for _, n, _ in cell.commands)
