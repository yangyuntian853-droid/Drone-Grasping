"""Exercise the MPC mathematically and via a simulated six-axis controller."""

from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from capture_sim import hover_mpc, pick_control as control
from capture_sim.mpc_replay import i16_fk
from capture_sim.moving_board import MovingBoard
from test_pick_control import Cell


HOME = np.array([.1, -.4, 1.2, -.5, 1.1, .3])


def test_mpc_requires_preflight_and_blocks_non_follow_actions():
    device = SimpleNamespace(state=lambda: {"phase": "live"})
    session = control.PickSession(device, device, "fake", "", "rob1", ".")
    for action in ("start", "hover_test", "hover_plan", "preposition"):
        with pytest.raises(ValueError):
            session.action(action, "mpc")
    with pytest.raises(RuntimeError, match="禁止写入"):
        control.MpcServo(None, "rob1", lambda: None).command("IoControl.setStandardDigitalOutput", 1, True)


def test_reconstructed_axes_match_independent_i16_fk_and_jacobian():
    model = hover_mpc.ArmModel(HOME, i16_fk)
    q = HOME + np.array([.13, -.12, .22, -.15, .21, -.28])
    pose, jac = model.at(q)
    assert np.allclose(pose, i16_fk(q), atol=1e-8)
    for column, delta in enumerate(np.eye(6)*1e-4):
        a, b = i16_fk(q+delta), i16_fk(q-delta)
        diff = np.r_[a[:3, 3]-b[:3, 3], hover_mpc.rotation_delta(a, b)]
        assert np.allclose(jac[:, column], diff/2e-4, atol=1e-6)
    with pytest.raises(RuntimeError, match="不一致"):
        model.check(HOME, pose)
    with pytest.raises(RuntimeError, match="旋转轴"):
        hover_mpc.ArmModel(HOME, lambda _: np.eye(4))


def mpc_cell(monkeypatch, problem=""):
    pytest.importorskip("osqp")
    cell = Cell(monkeypatch)
    cell.position[:] = HOME
    initial = i16_fk(HOME)
    normal = -initial[:3, 2]
    model = hover_mpc.ArmModel(HOME, i16_fk)
    original_rpc = cell.rpc
    original_feedback = cell.line_feedback

    def rpc(method, *args):
        if method.endswith("getToolPose"):
            return control.pose_values(i16_fk(cell.position))
        if method.endswith("forwardKinematics"):
            return [control.pose_values(i16_fk(args[0])), -1 if problem == "fk" else 0]
        if method.endswith("inverseKinematics"):
            q = np.array(args[0])
            target = control.flange_transform(args[1])
            for _ in range(6):
                pose, jac = model.at(q)
                delta = np.r_[target[:3, 3]-pose[:3, 3], hover_mpc.rotation_delta(target, pose)]
                if np.linalg.norm(delta) < 1e-8:
                    break
                q += np.linalg.solve(jac, delta)
            if problem == "ik" and cell.runtime == "Running":
                q[3] += .003
            return [q.tolist(), 0]
        return original_rpc(method, *args)

    def feedback(**kwargs):
        result = original_feedback(**kwargs)
        snapshot = result.snapshot

        def read(runtime="Running"):
            state = snapshot(runtime)
            state.flange = i16_fk(cell.position)
            if cell.now > 1. and problem == "model":
                state.flange[0, 3] += .004
            return state

        result.snapshot = read
        return result

    def sample(_):
        actual = i16_fk(cell.position)
        if cell.now > 1. and problem == "loss":
            return actual, None
        board = initial.copy()
        board[:3, 3] += -.106 * normal + .008 * np.sin(cell.now - .4) * initial[:3, 0]
        if cell.now > 1. and problem == "near":
            board[:3, 3] = actual[:3, 3] - .054 * normal
        return actual, (control.time() - .025, board, normal, .095 + (actual[:3, 3]-board[:3, 3]) @ normal)

    cell.rpc, cell.line_feedback, cell.sample = rpc, feedback, sample
    return cell


def test_mpc_plan_solves_without_runtime_or_valves(monkeypatch):
    cell = mpc_cell(monkeypatch)
    state = cell.run(monkeypatch, mode="mpc", action="plan")
    assert state["phase"] == "mpc_ready", state
    assert "正逆解校验通过" in state["note"]
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


@pytest.mark.parametrize("checked,requested", [("mpc", "mpc_fast"), ("mpc_fast", "mpc")])
def test_mpc_speed_change_requires_matching_check(checked, requested):
    device = SimpleNamespace(state=lambda: {"phase": "live"})
    session = control.PickSession(device, device, "fake", "", "rob1", ".")
    session.status = {"phase": "mpc_ready", "control_mode": checked}
    with pytest.raises(ValueError, match="速度档"):
        session.action("start", requested)
    assert session.worker is None


def test_mpc_fast_plan_and_limits(monkeypatch):
    cell = mpc_cell(monkeypatch)
    original = control.MpcServo.optimize

    def check(servo, moving, now):
        assert moving.speed_limits(.08) == pytest.approx((.040, np.deg2rad(14)))
        assert moving.speed_limits(.04) == MovingBoard().speed_limits(.04)
        assert servo.controller.linear_limit == .024
        assert servo.controller.angular_limit == .125
        assert np.allclose(servo.controller.speed, .135)
        return original(servo, moving, now)

    monkeypatch.setattr(control.MpcServo, "optimize", check)
    state = cell.run(monkeypatch, mode="mpc_fast", action="plan")
    assert state["phase"] == "mpc_ready" and state["control_mode"] == "mpc_fast", state
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


@pytest.mark.parametrize("shift,turn", [(.046, 0.), (0., 15.)])
def test_mpc_displacement_diagnostics(shift, turn):
    target = np.eye(4)
    target[0, 3] = shift
    target[:3, :3] = cv2.Rodrigues(np.array([0., 0., np.deg2rad(turn)]))[0]
    with pytest.raises(RuntimeError) as error:
        control.PickSession.check_tracking_displacement(target, np.eye(4), "相机观测")
    assert f"{shift * 1000:.2f} / 45 mm" in str(error.value)
    assert f"{turn:.2f} / 14°" in str(error.value)


@pytest.mark.parametrize("delay", [.18, .28])
def test_mpc_delayed_start_uses_only_post_ready_exposures(monkeypatch, delay):
    cell = mpc_cell(monkeypatch)
    original_open = control.MpcServo.open
    original_optimize = control.MpcServo.optimize
    windows = []

    def delayed_open(servo):
        original_open(servo)
        cell.wait(delay)
        cell.ready_at = control.time()

    def optimize(servo, moving, now):
        if cell.servo_mode:
            windows.append((moving.samples[0][0], moving.span))
        return original_optimize(servo, moving, now)

    monkeypatch.setattr(control.MpcServo, "open", delayed_open)
    monkeypatch.setattr(control.MpcServo, "optimize", optimize)
    state = cell.run(monkeypatch, mode="mpc", cancel_at=1.8)
    assert state["phase"] == "stopped", state
    assert windows[0][0] > cell.ready_at and windows[0][1] >= control.OBSERVATION_WINDOW
    assert sum(name == "MotionControl.servoJoint" for _, name, _ in cell.commands) >= 5
    assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)


@pytest.mark.parametrize("problem,reason", [("old", "曝光早于"), ("drift", "起点变化"),
                                             ("close", "55 mm"), ("shift", "对位范围")])
def test_mpc_reacquire_rejects_invalid_start(monkeypatch, problem, reason):
    cell = mpc_cell(monkeypatch)
    original = cell.sample

    def sample(servo):
        actual, (stamp, pose, normal, depth) = original(servo)
        if cell.servo_mode:
            if problem == "old":
                stamp -= 2.
            elif problem == "drift":
                actual[0, 3] += .003
            elif problem == "close":
                pose[:3, 3] = actual[:3, 3] - .054 * normal
            elif problem == "shift":
                pose[:3, 3] += .06 * pose[:3, 0]
        return actual, (stamp, pose, normal, depth)

    cell.sample = sample
    state = cell.run(monkeypatch, mode="mpc", cancel_at=2.5)
    assert state["phase"] == "fault" and state["failed_stage"] == "mpc_reacquire", state
    assert reason in state["error"]
    assert not any(name == "MotionControl.servoJoint" for _, name, _ in cell.commands)
    assert cell.runtime == "Stopped" and not cell.servo_mode


def test_mpc_gap_after_motion_still_aborts_on_fresh_frame(monkeypatch):
    cell = mpc_cell(monkeypatch)
    original = cell.sample
    sent = []

    def sample(servo):
        actual, observation = original(servo)
        if servo.moving:
            sent.append(cell.now)
            if len(sent) <= 2:
                return actual, None
        return actual, observation

    cell.sample = sample
    state = cell.run(monkeypatch, mode="mpc", cancel_at=2.)
    assert state["phase"] == "fault" and state["failed_stage"] == "mpc_follow", state
    assert "连续视觉反馈已过期" in state["error"]
    assert len(sent) == 3
    assert cell.runtime == "Stopped" and not cell.servo_mode


@pytest.mark.parametrize("mode,rate", [("mpc", .115), ("mpc_fast", .135)])
def test_mpc_tracks_and_stops_without_valves(monkeypatch, mode, rate):
    cell = mpc_cell(monkeypatch)
    state = cell.run(monkeypatch, mode=mode, cancel_at=6.)
    assert state["phase"] == "stopped", state
    sent = [args[0] for _, name, args in cell.commands if name == "MotionControl.servoJoint"]
    assert len(sent) > 85
    values = np.array([HOME]*3 + sent)
    for limit in (rate + .0001, .442, 6.02):
        values = np.diff(values, axis=0) / control.PERIOD
        assert np.max(np.abs(values)) < limit
    pose = i16_fk(HOME)
    displacement = pose[:3, :3].T @ (i16_fk(cell.position)[:3, 3] - pose[:3, 3])
    assert displacement[2] == pytest.approx(.026, abs=.003)
    assert displacement[0] == pytest.approx(.008 * np.sin(cell.now-.4), abs=.004)
    assert cell.runtime == "Stopped" and not cell.servo_mode
    assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)


@pytest.mark.parametrize("problem,message", [("fk", "正解"), ("model", "模型"), ("ik", "逆解不一致"),
                                              ("inaccurate", "solved inaccurate"),
                                              ("loss", "过期"), ("near", "55 mm"), ("late", "预算")])
def test_mpc_faults_do_not_fall_back_to_grasp(monkeypatch, problem, message):
    cell = mpc_cell(monkeypatch, problem)
    if problem == "inaccurate":
        import osqp
        candidate = SimpleNamespace(info=SimpleNamespace(status="solved inaccurate"), x=np.zeros(60))
        monkeypatch.setattr(osqp.OSQP, "solve", lambda *_args, **_kwargs: candidate)
    if problem == "late":
        # Simulate a slow optimizer after the dry run has succeeded.
        ticks = iter([0., .006, .060, .090])
        monkeypatch.setattr(hover_mpc, "perf_counter", lambda: next(ticks))
    result = cell.run(monkeypatch, mode="mpc", cancel_at=2.)
    assert result["phase"] == "fault" and message in result["error"], result
    methods = [name for _, name, _ in cell.commands]
    if problem in ("fk", "late", "ik", "inaccurate"):
        assert "MotionControl.servoJoint" not in methods
    assert not any(name.startswith("IoControl.set") or name == "MotionControl.moveLine" for name in methods)
    assert cell.runtime == "Stopped" and not cell.servo_mode


def test_mpc_infeasible_gap_and_invalid_solution_fail_closed(monkeypatch):
    pytest.importorskip("osqp")
    model = hover_mpc.ArmModel(HOME, i16_fk)
    solver = hover_mpc.HoverMPC(model, .06, np.full(6, -2.), np.full(6, 2.), np.full(6, .2))
    board = MovingBoard()
    for t in np.arange(8)*.06:
        board.update((t, model.pose, np.array([0., 0., 1.]), .15))
    with pytest.raises(RuntimeError, match="可行解"):
        solver.solve(HOME, np.zeros(6), np.zeros(6), board, .42)
    fake = SimpleNamespace(info=SimpleNamespace(status="solved"), x=np.zeros(60))
    monkeypatch.setattr(solver.osqp.OSQP, "solve", lambda *_args, **_kwargs: fake)
    with pytest.raises(RuntimeError, match="约束复核"):
        solver.solve(HOME, np.zeros(6), np.zeros(6), board, .42)
