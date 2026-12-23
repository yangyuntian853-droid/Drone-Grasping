"""Only a simulated cell and synthetic tag/plate poses. Never opens a device."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from capture_sim import pick_control as control
from capture_sim.zone_mpc import zone_outline
from capture_sim.zone_mpc import HoverZone, RollingAnchor
from test_adaptive_mpc import Immediate, commands
from test_hover_mpc import mpc_cell, HOME, i16_fk


def tag(x=0., yaw=0., tilt=0.):
    pose = np.eye(4)
    pose[:3, :3] = cv2.Rodrigues(np.deg2rad([tilt, 0., 0.]))[0] @ cv2.Rodrigues(np.deg2rad([0., -yaw, 0.]))[0]
    pose[0, 3] = x
    return pose


def zone():
    mount = tag(tilt=30.)
    mount[:3, 3] = [-.014, -.190, -.046]
    return HoverZone(mount, .060)


def test_fixed_geometry_and_same_frame_overlay():
    with pytest.raises(ValueError):
        HoverZone(np.eye(4), .050)
    points = np.array([[100, 90], [160, 90], [160, 150], [100, 150]])
    assert np.allclose(zone_outline(points), [[110, 100], [150, 100], [150, 140], [110, 140]])


def test_zone_projection_keeps_normal_and_compensates_lever():
    z = zone()
    # The actual flange already hovers over an admissible off-centre pose.
    actual = tag(.012, 9.) @ z.mount
    actual[1, 3] -= .080
    goal = z.project(z.mount, actual)
    assert np.allclose(goal, tag(.012, 9.) @ z.mount)
    m = z.metrics(z.mount, actual)
    assert m["zone_error_mm"] == 0. and m["zone_yaw_deg"] == 9.
    angle = tag(.060, 21.) @ z.mount
    assert np.allclose(z.project(z.mount, angle), tag(.020, 12.) @ z.mount)
    tilted = tag(tilt=8.) @ z.mount
    result = z.project(tilted, actual) @ z.inverse
    assert np.allclose(result[:3, 1], tag(tilt=8.)[:3, 1])
    with pytest.raises(RuntimeError, match="55 mm"):
        z.check_clearance(z.mount, goal, np.array([0., -1., 0.]))


def test_rolling_requires_tracking_fresh_quality_and_never_resets_global_limit():
    z = zone()
    window = RollingAnchor(z.mount, z)
    board = SimpleNamespace(ready=True, position_error=.001, angle_error=.01, stamp=1.)
    normal = np.array([0., -1., 0.])
    first = tag(.020) @ z.mount
    actual = control.HoverIntercept.hover(first, normal)
    window.advance(first, actual, normal, board, False)
    window.advance(first, first, normal, board, True)
    board.position_error = .008
    window.advance(first, actual, normal, board, True)
    assert window.count == 0
    board.position_error = .001
    for i in range(1, 5):
        target = tag(.020*i) @ z.mount
        board.stamp += 1
        control.PickSession.check_tracking_displacement(target, window.local)
        window.advance(target, control.HoverIntercept.hover(target, normal), normal, board, True)
        assert window.count == i
    with pytest.raises(RuntimeError, match="全局"):
        window.guard(tag(.091) @ z.mount)
    with pytest.raises(RuntimeError, match="全局"):
        window.guard(tag(yaw=26) @ z.mount)


def test_continuous_reference_requires_fresh_close_fit_and_checks_tag_lever():
    z = zone()
    window = RollingAnchor(z.mount, z, continuous=True)
    normal = np.array([0., -1., 0.])
    board = SimpleNamespace(ready=True, position_error=.001, angle_error=.01, stamp=1.)
    first = tag(.025) @ z.mount
    actual = control.HoverIntercept.hover(first, normal)
    window.advance(first, actual, normal, board, False)
    window.advance(first, first, normal, board, True)
    board.position_error = .006
    window.advance(first, actual, normal, board, True)
    assert window.count == 0
    board.position_error = .001
    window.advance(first, actual, normal, board, True)
    second = tag(.050) @ z.mount
    window.advance(second, control.HoverIntercept.hover(second, normal), normal, board, True)
    assert window.count == 1 and np.allclose(window.local, first)
    with pytest.raises(RuntimeError, match="滚动参考"):
        window.guard(tag(.025, yaw=15) @ z.mount)
    # A short local flange displacement can hide a large tag jump on tilt.
    lever = first.copy()
    lever[:3, :3] = tag(tilt=12)[:3, :3] @ first[:3, :3]
    lever[2, 3] += .020
    with pytest.raises(RuntimeError, match="标签中心"):
        window.guard(lever)


def test_mode_preflight_and_no_io(monkeypatch):
    device = SimpleNamespace(state=lambda: {"phase":"live"})
    session = control.PickSession(device, device, "fake", "", "rob1", ".")
    for other in ("mpc", "mpc_adaptive", "mpc_fast"):
        session.status = {"phase":"mpc_ready", "control_mode":other}
        with pytest.raises(ValueError):
            session.action("start", "mpc_zone")
    for action in ("preposition", "hover_plan", "hover_test"):
        with pytest.raises(ValueError):
            session.action(action, "mpc_zone")
    cell = mpc_cell(monkeypatch)
    status = cell.run(monkeypatch, mode="mpc_zone", action="plan")
    assert status["phase"] == "mpc_ready" and status["control_mode"] == "mpc_zone", status
    assert status["zone_error_mm"] == 0.
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


@pytest.mark.parametrize("issue", ["", "near", "loss", "ik"])
def test_zone_fast_dual_hover(monkeypatch, issue):
    cell = mpc_cell(monkeypatch, issue)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    events = []
    original = control.PickSession.publish
    def record(session, phase, **metrics):
        if phase == "mpc_dual_follow":
            events.append(metrics)
        original(session, phase, **metrics)
    monkeypatch.setattr(control.PickSession, "publish", record)
    state = cell.run(monkeypatch, mode="mpc_zone", cancel_at=2.)
    assert state["phase"] == ("fault" if issue else "stopped"), state
    if not issue:
        sent = commands(cell)
        assert len(sent) > 25
        assert all(args[3] == .030 for _, args in sent)
        assert events[-1]["speed_limit_mm_s"] == 40 and events[-1]["turn_limit_deg_s"] == 14
        assert events[-1]["zone_error_mm"] == 0
        assert events[-1]["follow_only"] is True
    assert cell.runtime == "Stopped" and not cell.servo_mode
    assert not any(n.startswith("IoControl.set") or n == "MotionControl.moveLine" for _, n, _ in cell.commands)


def test_real_planner_rolls_on_long_slow_path(monkeypatch):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    home = i16_fk(HOME)
    axis = -home[:3, 2]
    def sample(_):
        actual = i16_fk(cell.position)
        board = home.copy()
        board[:3, 3] += -.080*axis + .010*cell.now*home[:3, 0]
        return actual, (control.time() - .025, board, axis, .175)
    cell.sample = sample
    events = []
    original = control.PickSession.publish
    def record(session, phase, **metrics):
        if phase == "mpc_dual_follow":
            events.append(metrics)
        original(session, phase, **metrics)
    monkeypatch.setattr(control.PickSession, "publish", record)
    status = cell.run(monkeypatch, mode="mpc_zone", cancel_at=6.)
    assert status["phase"] == "stopped", status
    assert events[-1]["zone_rolls"] >= 2 and events[-1]["zone_total_mm"] > 45
    assert not any(n.startswith("IoControl.set") for _, n, _ in cell.commands)


def test_precompute_never_sends_early_or_bypasses_live_guard(monkeypatch):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    original = control.AdaptiveMpcServo.validate_point
    calls = []
    def check(servo, point):
        calls.append(cell.now)
        if len(calls) == 7:
            cell.wait(.016)
        return original(servo, point)
    monkeypatch.setattr(control.AdaptiveMpcServo, "validate_point", check)
    status = cell.run(monkeypatch, mode="mpc_zone", cancel_at=2.)
    sent = commands(cell)
    assert status["phase"] == "fault" and "调度超限" in status["error"], status
    assert len(sent) >= 2 and np.allclose(np.diff([t for t, _ in sent]), .030)
    assert not cell.servo_mode and cell.runtime == "Stopped"


def test_precomputed_point_still_rechecks_new_feedback(monkeypatch):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    original = control.AdaptiveMpcServo.preview_point
    def change_feedback(servo, *args):
        result = original(servo, *args)
        cell.position[1] += .05
        return result
    monkeypatch.setattr(control.AdaptiveMpcServo, "preview_point", change_feedback)
    status = cell.run(monkeypatch, mode="mpc_zone", cancel_at=2.)
    assert status["phase"] == "fault" and "反馈偏离" in status["error"], status
    assert len(commands(cell)) == 1 and not cell.servo_mode and cell.runtime == "Stopped"
