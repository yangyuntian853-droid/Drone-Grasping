"""No device access: timed fake controller and manual planner futures."""
from concurrent.futures import Future
from types import SimpleNamespace

import numpy as np
import pytest

from capture_sim import pick_control as control
from capture_sim.adaptive_mpc import AdaptiveForecast, JointSpline
from capture_sim.moving_board import MovingBoard
from test_hover_mpc import HOME, mpc_cell


MODE = "mpc_adaptive"


class Immediate:
    def __init__(self, **kwargs):
        assert kwargs["max_workers"] == 1

    def submit(self, fn):
        task = Future()
        try:
            task.set_result(fn())
        except Exception as error:
            task.set_exception(error)
        return task

    def shutdown(self, **kwargs):
        pass


def commands(cell):
    return [(t, args) for t, method, args in cell.commands if method == "MotionControl.servoJoint"]


def test_dual_requires_own_precheck_and_prohibits_io():
    device = SimpleNamespace(state=lambda: {"phase": "live"})
    session = control.PickSession(device, device, "fake", "", "rob1", ".")
    for checked in ("mpc", "mpc_fast"):
        session.status = {"phase": "mpc_ready", "control_mode": checked}
        for action in ("start", "preposition", "hover_test", "hover_plan"):
            with pytest.raises(ValueError):
                session.action(action, MODE)
    for index in (0, 1):
        with pytest.raises(RuntimeError, match="禁止写入"):
            control.AdaptiveMpcServo(None, "rob1", lambda: None).command(
                "IoControl.setStandardDigitalOutput", index, True)


def test_dual_plan_without_runtime(monkeypatch):
    cell = mpc_cell(monkeypatch)
    state = cell.run(monkeypatch, mode=MODE, action="plan")
    assert state["phase"] == "mpc_ready" and state["control_mode"] == MODE, state
    assert "2 个插值点" in state["note"]
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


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


def test_spline_substeps_no_endpoint_pause_or_overshoot():
    spline = JointSpline(HOME)
    increments = np.ones(6)*.0008
    spans = np.vstack([spline.span(HOME+i*increments) for i in range(1, 9)])
    assert spans.shape == (16, 6)
    assert np.all(np.diff(spans, axis=0) > 0)
    assert np.allclose(np.diff(spans[6:], axis=0), increments/2.)
    assert np.allclose(spans[-1], HOME+7*increments)
    with pytest.raises(ValueError):
        spline.span(np.full(6, np.nan))


@pytest.mark.parametrize("modern", [False, True])
def test_dual_cadence_and_bounds(monkeypatch, modern):
    cell = mpc_cell(monkeypatch)
    cell.modern_servo = modern
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    events = []
    original = control.PickSession.publish
    def record(session, phase, **data):
        if phase == "mpc_dual_follow":
            events.append(data)
        original(session, phase, **data)
    monkeypatch.setattr(control.PickSession, "publish", record)
    state = cell.run(monkeypatch, mode=MODE, cancel_at=4.)
    assert state["phase"] == "stopped", state
    sent = commands(cell)
    assert len(sent) >= 100 and all(args[3] == .030 for _, args in sent)
    assert np.allclose(np.diff([t for t, _ in sent]), .030)
    assert events[-1]["servo_sends"] == 2*events[-1]["ik_solves"]
    assert events[-1]["tick_ms"] == events[-1]["tick_max_ms"] == 30.
    assert 0 <= events[-1]["linear_weight"] <= 100
    values = np.array([HOME]*3 + [args[0] for _, args in sent])
    for limit in (.1151, .442, 6.03):
        values = np.diff(values, axis=0)/.030
        assert np.max(np.abs(values)) <= limit
    assert not any(name.startswith("IoControl.set") or name=="MotionControl.moveLine" for _,name,_ in cell.commands)
    assert not cell.servo_mode and cell.runtime == "Stopped"


@pytest.mark.parametrize("problem,message", [
    ("late", "下一段"), ("loss", "过期"), ("near", "55 mm"), ("model", "模型"),
    ("ik", "逆解不一致"), ("jitter", "调度超限"), ("feedback", "反馈已过期"),
    ("bad_point", "超限"), ("cancel", "")])
def test_dual_stops_without_reuse_or_grasp(monkeypatch, problem, message):
    cell = mpc_cell(monkeypatch, problem)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    if problem == "late":
        monkeypatch.setattr(Immediate, "submit", lambda self, fn: Future())
    if problem == "jitter":
        wait = cell.wait
        def delayed(delay):
            wait(delay + (.040 if commands(cell) else 0.))
        cell.wait = delayed
    if problem == "feedback":
        original = cell.line_feedback
        def feed(**kwargs):
            feedback = original(**kwargs)
            snapshot = feedback.snapshot
            def stale(*args):
                if commands(cell):
                    raise RuntimeError("机械臂状态反馈已过期。")
                return snapshot(*args)
            feedback.snapshot = stale
            return feedback
        cell.line_feedback = feed
    if problem == "bad_point":
        original_span = JointSpline.span
        def bad(self, q):
            points = original_span(self, q)
            points[1, 3] += .003
            return points
        monkeypatch.setattr(JointSpline, "span", bad)
    state = cell.run(monkeypatch, mode=MODE, cancel_at=.85 if problem == "cancel" else 2.)
    if problem == "cancel":
        assert state["phase"] == "stopped" and len(commands(cell)) > 0, state
    else:
        assert state["phase"] == "fault" and message in state["error"], state
    if problem in ("late", "jitter", "feedback", "ik", "bad_point"):
        assert len(commands(cell)) == {"late": 2, "jitter": 1, "feedback": 1}.get(problem, 0)
    assert cell.runtime == "Stopped" and not cell.servo_mode
    assert not any(name.startswith("IoControl.set") for _,name,_ in cell.commands)


def test_dual_wait_uses_absolute_time_and_checks_stop_between_sleeps(monkeypatch):
    now = [0.]
    waits = []
    def nap(seconds):
        waits.append(seconds)
        now[0] += seconds + .0004
    monkeypatch.setattr(control, "monotonic", lambda: now[0])
    monkeypatch.setattr(control, "sleep", nap)
    for i in range(1, 21):
        due = i*.030
        assert due <= control.wait_dual_tick(due, lambda: None) <= due + .000401
    assert all(0 < t <= .003 for t in waits)
    waits.clear()
    def cancel():
        if waits:
            raise control.Cancelled()
    with pytest.raises(control.Cancelled):
        control.wait_dual_tick(.630, cancel)
    assert waits == [.003]


def test_dual_preserves_absolute_deadline_even_if_interval_is_valid(monkeypatch):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    original = control.wait_dual_tick
    def delayed(due, cancelled):
        extra = {5: .0051, 6: .0084}.get(len(commands(cell)), 0.)
        return original(due + extra, cancelled)
    monkeypatch.setattr(control, "wait_dual_tick", delayed)
    state = cell.run(monkeypatch, mode=MODE, cancel_at=2.)
    assert state["phase"] == "fault" and len(commands(cell)) == 6, state
    assert "间隔 33.3 ms" in state["error"] and "唤醒偏差 8.4 ms" in state["error"]
    assert "调度超限" in state["error"] and "不补发" in state["error"]
    assert cell.runtime == "Stopped" and not cell.servo_mode
