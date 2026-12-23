"""Exercise the dashboard pickup against a timed mock AUBO controller."""

from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from capture_sim import pick_control as control
from capture_sim.pick_vision import camera_tag, depth_plane_pose, moving_tag_position
from capture_sim.pick_vision import TagFrame


class Cell:
    def __init__(self, monkeypatch, loss_at=None, *, reject_output=None, missing_readback=None, modern_servo=False):
        self.now = 0.
        self.runtime = "Stopped"
        self.position = np.zeros(6)
        self.servo_mode = False
        self.modern_servo = modern_servo
        self.line = None
        self.valves = [False, False]
        self.assignments = ["None", "None"]
        self.reject_output = reject_output
        self.missing_readback = missing_readback
        self.commands = []
        self.loss_at = loss_at
        self.calibration = SimpleNamespace(tcp_offset=[0.] * 6, depth=.095, size=.06, flange_camera=np.eye(4),
                                           position_rms_mm=7.4)
        tool_to_tag = np.array([[1., 0., 0., 0.], [0., 0., -1., 0.], [0., 1., 0., .095], [0., 0., 0., 1.]])
        self.tag_to_pick = np.linalg.inv(tool_to_tag)
        self.intrinsics = np.array([[390., 0., 320.], [0., 390., 240.], [0., 0., 1.]])
        monkeypatch.setattr(control, "monotonic", lambda: self.now)
        monkeypatch.setattr(control, "time", lambda: 1780000000 + self.now)
        monkeypatch.setattr(control, "sleep", self.wait)
        monkeypatch.setattr(control, "PickupCalibration", lambda *args: self.calibration)
        monkeypatch.setattr(control, "PickObservations", lambda *args, **kwargs: self)

    def wait(self, delay):
        self.now += max(0, delay)
        if self.line is not None:
            start, goal, begin, duration = self.line
            fraction = min(1., (self.now - begin) / duration)
            self.position = start + fraction * (goal - start)
            if fraction == 1.:
                self.line = None

    def sample(self, _):
        current = control.flange_transform(self.position)
        if self.loss_at is not None and self.now >= self.loss_at:
            return current, None
        target = np.eye(4)
        target[:3, 3] = [.012 * np.clip((self.now - .6) / 2, 0, 1), 0., .070]
        normal = np.array([0., 0., -1.])
        return current, (control.time() - .025, target, normal, .095 + .070 - current[2, 3])

    def rpc(self, name, *args):
        method = name.removeprefix("rob1.")
        if method == "RuntimeMachine.getStatus":
            return self.runtime
        if method == "RobotState.getToolPose" or method == "RobotState.getJointPositions":
            return self.position.tolist()
        if method == "RobotState.getJointSpeeds":
            return [0. if self.line is None else .04] * 6
        if method == "RobotState.isSteady":
            return self.line is None
        if method == "MotionControl.getQueueSize":
            return 0 if self.line is None else 1
        if method == "MotionControl.getExecId":
            return -1 if self.line is None else 42
        if method == "MotionControl.getEqradius":
            return 1.
        if method == "RobotAlgorithm.inverseKinematics":
            return [args[1], 0]
        if method == "MotionControl.isServoModeEnabled":
            return self.servo_mode
        if method == "MotionControl.getServoModeSelect":
            if not self.modern_servo:
                raise control.AuboRpcError(method, {"code": -32601})
            return int(self.servo_mode)
        if method == "IoControl.getStandardDigitalOutputs":
            return sum(on << index for index, on in enumerate(self.valves) if index != self.missing_readback)
        if method == "IoControl.getStandardDigitalOutputRunstate":
            return self.assignments[args[0]]
        shared = {
            "RobotState.getRobotModeType": "Running", "RobotState.getSafetyModeType": "Normal",
            "RobotManage.getOperationalMode": "Manual",
            "RobotState.isWithinSafetyLimits": True,
            "RobotState.isCollisionOccurred": False, "RobotManage.isSimulationEnabled": False,
            "RobotState.getActualTcpOffset": [0.] * 6, "RobotConfig.getLimitJointMinPositions": [-2.] * 6,
            "RobotConfig.getLimitJointMaxPositions": [2.] * 6,
            "RobotConfig.getLimitJointMaxSpeeds": [2.] * 6,
        }
        if method in shared:
            return shared[method]
        self.commands.append((self.now, method, args))
        if method == "RuntimeMachine.start":
            self.runtime = "Running"
        elif method == "RuntimeMachine.stop":
            self.runtime = "Stopped"
        elif method == "MotionControl.setServoMode":
            self.servo_mode = args[0]
        elif method == "MotionControl.setServoModeSelect":
            assert self.modern_servo
            self.servo_mode = bool(args[0])
        elif method == "MotionControl.servoJoint":
            assert self.runtime == "Running" and self.servo_mode and not any(self.valves)
            self.position = np.array(args[0])
        elif method == "MotionControl.moveLine":
            assert self.runtime == "Stopped" and not self.servo_mode and self.line is None
            assert all(self.valves) or not any(self.valves)
            goal, _, speed, blend, duration = args
            assert blend == duration == 0.
            goal = np.asarray(goal)
            travel = np.linalg.norm(goal[:3] - self.position[:3])
            self.line = self.position.copy(), goal, self.now, max(.1, travel / speed)
        elif method == "MotionControl.stopLine":
            self.line = None
        elif method == "IoControl.setStandardDigitalOutput":
            assert self.runtime == "Stopped" and not self.servo_mode
            index, on = args
            if index == self.reject_output:
                return -1
            self.valves[index] = on
        else:
            assert method in ("RobotAlgorithm.validatePath1", "MotionControl.stopJoint")
        return 0

    def line_feedback(self, *, holding=False):
        def snapshot(runtime="Running"):
            assert self.runtime == runtime
            if holding and not all(self.valves):
                raise RuntimeError("吸盘输出改变，回位已中止。")
            return SimpleNamespace(started=self.now, flange=control.flange_transform(self.position),
                                   joints=self.position.copy(),
                                   line_idle=self.line is None,
                                   joint_speeds=np.array(self.rpc("rob1.RobotState.getJointSpeeds")))

        return SimpleNamespace(start=lambda: None, stop=lambda: None, close=lambda: None,
                               snapshot=snapshot, wait_for_runtime=lambda runtime, _: snapshot(runtime))

    def run(self, monkeypatch, *, cancel_at=None, action="start", mode="tracking", session=None, feedback=None,
            sdk=None):
        if session is None:
            session = control.PickSession(None, None, "fake", "", "rob1", ".")
        cancelled = session.stop

        def wait(delay):
            self.wait(delay)
            if cancel_at is not None and self.now >= cancel_at:
                cancelled.set()

        session.stop = SimpleNamespace(wait=wait, is_set=cancelled.is_set)
        if mode in control.DUAL_MODES:
            monkeypatch.setattr(control, "sleep", wait)
        monkeypatch.setattr(control, "AuboRpc", lambda *args, **kwargs: self.rpc)
        monkeypatch.setattr(control.AuboSdkMotion, "configured", lambda *_: sdk)
        monkeypatch.setattr(control.PickSession, "motion_feedback",
                            lambda _, holding=False: self.line_feedback(holding=holding)
                            if mode in ("fixed", "github", "moving", *control.FOLLOW_MODES)
                            and (feedback is None or holding) else feedback)
        session.run(action, mode)
        return session.state()


def test_moves_continuously_and_corrects_a_moved_target(monkeypatch):
    cell = Cell(monkeypatch)
    assert cell.run(monkeypatch) == {"phase": "engaged", "active": False}
    points = [(t, args[0]) for t, method, args in cell.commands if method == "MotionControl.servoJoint"]
    times, poses = map(np.asarray, zip(*points))
    assert len(times) > 40 and np.allclose(np.diff(times), control.PERIOD)
    velocity = np.diff(poses[:, :3], axis=0) / control.PERIOD
    assert np.linalg.norm(velocity, axis=1).max() <= .025 + 1e-9
    assert np.all(np.linalg.norm(velocity, axis=1) > 0)
    assert np.allclose(cell.position[:3], [.012, 0., .070], atol=.003)
    valve = [args for _, method, args in cell.commands if method == "IoControl.setStandardDigitalOutput"]
    assert valve == [(0, True), (1, True)]
    assert cell.valves == [True, True]


def moving_sample(cell, velocity):
    def sample(_):
        actual = control.flange_transform(cell.position)
        target = np.eye(4)
        target[:3, 3] = [velocity * cell.now, 0., .070]
        return actual, (control.time() - .025, target, np.array([0., 0., -1.]), .095 + .070 - cell.position[2])

    return sample


@pytest.mark.parametrize("problem", ["missing", "old", "jumps"])
def test_intercept_sampler_explains_rejected_frames(monkeypatch, problem):
    cell = Cell(monkeypatch)
    sample = moving_sample(cell, 0.)
    cell.last_issue = "曝光时刻缺少可插值的法兰位姿"

    def unreliable(servo):
        actual, observation = sample(servo)
        if problem == "missing":
            return actual, None
        if problem == "old":
            return actual, (observation[0] - .2, *observation[1:])
        observation[1][0, 3] = .025 * (round(cell.now / .025) % 2)
        return actual, observation

    cell.sample = unreliable
    result = cell.run(monkeypatch, mode="intercept")
    assert result["phase"] == "fault" and not cell.commands
    assert {"missing": cell.last_issue, "old": "画面已过期", "jumps": "位姿跳变"}[problem] in result["error"]
    assert "350 ms" in result["error"]


def test_intercept_checks_hover_only_and_never_writes_io(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = -.050
    cell.sample = moving_sample(cell, .002)
    result = cell.run(monkeypatch, mode="intercept", action="plan")
    assert result["phase"] == "intercept_ready", result
    assert [name for _, name, _ in cell.commands] == ["RobotAlgorithm.validatePath1"]
    assert cell.commands[0][2][3][2] == pytest.approx(-.010)
    guard = control.FollowOnlyServo(cell.rpc, "rob1", lambda: None)
    with pytest.raises(RuntimeError, match="禁止写入"):
        guard.command("IoControl.setStandardDigitalOutput", 0, True)
    for action in ("preposition", "hover_plan", "hover_test"):
        with pytest.raises(ValueError):
            control.PickSession(None, None, "fake", "", "rob1", ".").action(action, "intercept")


def test_intercept_rechecks_changed_hover_after_slow_preflight(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = -.050
    cell.sample = moving_sample(cell, .018)
    check = control.Servo.check_joint_route
    calls = []

    def delayed(servo, start, hover, *args, **kwargs):
        calls.append(hover[0, 3])
        if len(calls) == 1:
            cell.wait(.12)
        return check(servo, start, hover, *args, **kwargs)

    monkeypatch.setattr(control.Servo, "check_joint_route", delayed)
    result = cell.run(monkeypatch, mode="intercept", action="plan")
    assert result["phase"] == "intercept_ready", result
    assert len(calls) == 2 and calls[1] > calls[0] + .006
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


def test_intercept_forecasts_turns_without_advancing_exposure():
    board = control.MovingBoard()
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


@pytest.mark.parametrize("withdraw", ["near", "j4", "shortened", "stale"])
def test_follow_translation_ramps_and_discards_cached_boost(withdraw):
    servo = control.FollowOnlyServo(None, "rob1", lambda: None)
    servo.reference = np.zeros(6)
    plan = control.MovingJointPlan()
    actual = np.eye(4)
    command = np.eye(4)
    command[:3, :3] = cv2.Rodrigues(np.array([.01, 0., 0.]))[0]
    command[0, 3] = .006
    assert servo.extend_translation(actual, command, plan, .12, True) is command
    plan.goal = np.zeros(6)
    for tick in range(1, 7):
        result = servo.extend_translation(actual, command, plan, .12, True)
        assert result[0, 3] == pytest.approx(.006 * min(1.25, 1 + tick * .05))
        assert np.array_equal(result[:3, :3], command[:3, :3])
    sweep = command.copy()
    sweep[0, 3] = .00825
    assert servo.extend_translation(actual, sweep, plan, .080, True)[0, 3] == pytest.approx(.010)
    plan.pending = True
    if withdraw == "j4":
        plan.goal[3] = .93 * control.IK_JOINT_CHANGE_LIMIT
    if withdraw == "shortened":
        plan.scale = .7
    gap = .065 if withdraw == "near" else .080
    assert servo.extend_translation(actual, command, plan, gap, withdraw != "stale") is command
    assert not plan.pending and plan.goal is None


def test_follow_translation_improves_alignment_and_tracking_without_changing_limits(monkeypatch):
    def run(gain):
        cell = Cell(monkeypatch)
        cell.position[2], cell.position[0] = -.15, -.005
        monkeypatch.setattr(control, "FOLLOW_TRANSLATION_GAIN", gain)
        sample = moving_sample(cell, 0.)
        session = control.PickSession(None, None, "fake", "", "rob1", ".")
        aligned, errors = [], []

        def sweep(servo):
            actual, observation = sample(servo)
            observation[1][0, 3] = .014 * np.sin(.55 * max(0., cell.now - 18.))
            if session.state()["phase"] == "intercept_track":
                aligned.append(cell.now)
            if cell.now > 18.:
                hover = control.HoverIntercept.hover(observation[1], observation[2])
                errors.append(np.linalg.norm(actual[:3, 3] - hover[:3, 3]))
            return actual, observation

        cell.sample = sweep
        initial = cell.position.copy()
        result = cell.run(monkeypatch, mode="intercept", session=session)
        assert result["phase"] == "intercept_done", result
        commands = [args[0] for _, name, args in cell.commands if name == "MotionControl.servoJoint"]
        values = np.array([initial] * 3 + commands)
        assert np.max(np.abs(np.diff(values, axis=0))) <= control.IK_JOINT_CHANGE_LIMIT
        for limit in (control.JOINT_SPEED_LIMIT, control.JOINT_ACCEL_LIMIT, control.JOINT_JERK_LIMIT):
            values = np.diff(values, axis=0) / control.PERIOD
            assert np.max(np.abs(values)) < limit
        assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)
        return aligned[0], np.sqrt(np.mean(np.square(errors)))

    gain = control.FOLLOW_TRANSLATION_GAIN
    baseline_time, baseline_error = run(1.)
    elapsed, error = run(gain)
    assert elapsed < .9 * baseline_time
    assert error < .9 * baseline_error


def test_intercept_approaches_matches_and_follows_reversal(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = -.045
    sample = moving_sample(cell, .004)
    history = []
    session = control.PickSession(None, None, "fake", "", "rob1", ".")

    def reverse(servo):
        actual, observation = sample(servo)
        observation[1][0, 3] = .004 * (6. - abs(cell.now - 6.))
        history.append((cell.now, session.state(), actual[0, 3]))
        return actual, observation

    cell.sample = reverse
    result = cell.run(monkeypatch, mode="intercept", session=session, cancel_at=11.)
    assert result["phase"] == "stopped", result
    assert {"intercept_align", "intercept_aim", "intercept_track"} <= {s["phase"] for _, s, _ in history}
    assert any(s.get("horizon_ms", 0) > 0 for _, s, _ in history)
    assert max(x for _, _, x in history) > .019 and cell.position[0] < .009
    assert cell.position[2] == pytest.approx(-.010, abs=.003)
    assert all(s.get("gap_mm", 80) >= 55 for _, s, _ in history)
    assert cell.runtime == "Stopped" and not cell.servo_mode
    assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)


@pytest.mark.parametrize("problem", ["stationary", "near", "valve", "lost", "drift", "fast", "route", "closing"])
def test_intercept_limits_and_no_grasp(monkeypatch, problem):
    cell = Cell(monkeypatch)
    cell.position[2] = .020 if problem == "near" else -.020
    cell.valves[1] = problem == "valve"
    sample = moving_sample(cell, .04 if problem == "fast" else 0.)
    if problem == "route":
        monkeypatch.setattr(control.Servo, "path_result", lambda *_: -24)

    def disturbed(servo):
        actual, observation = sample(servo)
        if cell.now > 1.:
            if problem == "lost":
                return actual, None
            if problem == "drift":
                observation[1][0, 3] += .046
            if problem == "closing":
                observation[1][2, 3] = actual[2, 3] + .054
        return actual, observation

    cell.sample = disturbed
    result = cell.run(monkeypatch, mode="intercept")
    if problem == "stationary":
        assert result["phase"] == "intercept_done" and cell.now >= 38., result
        assert cell.position[2] == pytest.approx(-.010, abs=.003)
    else:
        assert result["phase"] == "fault", result
        assert {"near": "55 mm", "valve": "DO01", "lost": "过期", "drift": "对位范围",
                "fast": "过快", "route": "-24", "closing": "55 mm"}[problem] in result["error"]
    if problem in ("near", "valve", "fast", "route"):
        assert not any(name == "RuntimeMachine.start" for _, name, _ in cell.commands)
    assert not any(name.startswith("IoControl.set") or name == "MotionControl.moveLine"
                   for _, name, _ in cell.commands)
    assert cell.runtime == "Stopped" and not cell.servo_mode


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


def distant_moving_cell(monkeypatch, velocity=.002):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.0728, 0., -.3208]
    cell.sample = moving_sample(cell, velocity)
    return cell


def test_moving_plan_far_is_read_only_and_reports_first_segment(monkeypatch):
    cell = distant_moving_cell(monkeypatch)
    result = cell.run(monkeypatch, mode="moving", action="plan")
    assert result["phase"] == "moving_ready" and "低速预对位" in result["note"], result
    assert cell.commands and all(method == "RobotAlgorithm.validatePath1" for _, method, _ in cell.commands)


@pytest.mark.parametrize("gap, lateral", [(.2751, .0851), (.3908, .0728), (.125, .090)])
def test_moving_waypoint_then_fresh_fine_route_and_contact(monkeypatch, gap, lateral):
    cell = distant_moving_cell(monkeypatch)
    cell.position[:3] = [-lateral, 0., .070 - gap]
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "engaged", result
    methods = [method for _, method, _ in cell.commands]
    first, second = [i for i, name in enumerate(methods) if name == "RuntimeMachine.start"]
    pause = methods.index("RuntimeMachine.stop")
    assert "RobotAlgorithm.validatePath1" in methods[pause + 1:second]
    assert cell.commands[second][0] - cell.commands[pause][0] >= .15
    assert "MotionControl.moveLine" not in methods
    assert methods.index("IoControl.setStandardDigitalOutput") > second
    poses = np.array([args[0][:3] for _, method, args in cell.commands[first:pause]
                      if method == "MotionControl.servoJoint"])
    assert np.linalg.norm(np.diff(poses, axis=0), axis=1).max() <= .015 * control.PERIOD + 1e-9
    assert np.max(poses[:, 2]) <= .070 - .045
    assert np.linalg.norm(cell.position[:3] - [.002 * cell.now, 0., .070]) < control.CONTACT_POSITION_LIMIT
    assert cell.valves == [True, True]


@pytest.mark.parametrize("problem", ["loss", "fast", "drift", "recheck", "cancel"])
def test_moving_waypoint_faults_before_fine_or_suction(monkeypatch, problem):
    cell = distant_moving_cell(monkeypatch, velocity=.008 if problem == "drift" else .002)
    sample = cell.sample

    def observed(servo):
        actual, obs = sample(servo)
        if problem == "loss" and cell.now > 2.:
            return actual, None
        if problem == "fast":
            obs[1][0, 3] += .040 * max(cell.now - 2., 0.)
        if problem == "recheck" and cell.runtime == "Stopped" and cell.now > 2.:
            return actual, None
        return actual, obs

    cell.sample = observed
    result = cell.run(monkeypatch, mode="moving", cancel_at=2. if problem == "cancel" else None)
    assert result["phase"] == ("stopped" if problem == "cancel" else "fault"), result
    expected = {"loss": "过期", "fast": "过快", "drift": "本轮对位范围", "recheck": "新鲜"}
    if problem != "cancel":
        assert expected[problem] in result["error"], result
    methods = [name for _, name, _ in cell.commands]
    assert methods.count("RuntimeMachine.start") == 1 and "MotionControl.stopJoint" in methods
    assert "IoControl.setStandardDigitalOutput" not in methods and not cell.servo_mode


def test_moving_waypoint_rejected_by_controller_never_starts(monkeypatch):
    cell = distant_moving_cell(monkeypatch)
    original = cell.rpc
    cell.rpc = lambda name, *args: -24 if name.endswith(".validatePath1") else original(name, *args)
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "-24" in result["error"], result
    assert not cell.commands


def test_moving_near_singular_route_reports_clearance_and_never_moves(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.005, 0., .030]
    cell.sample = moving_sample(cell, velocity=0.)
    original = cell.rpc
    cell.rpc = lambda name, *args: -24 if name.endswith(".validatePath1") else original(name, *args)
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "-24" in result["error"]
    assert "奇异位形" in result["error"] and "40.0 mm" in result["error"]
    assert "缩短" not in result["error"] and not cell.commands


def test_moving_near_contact_still_rejects_a_sideways_start(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.015, 0., .060]
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "近接触限制" in result["error"], result
    assert not cell.commands


def test_moving_fine_route_rejected_after_waypoint_does_not_chain_moves(monkeypatch):
    cell = distant_moving_cell(monkeypatch)
    original = cell.rpc

    def reject_second_route(name, *args):
        if name.endswith(".validatePath1") and cell.now > 2.:
            return -24
        return original(name, *args)

    cell.rpc = reject_second_route
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "-24" in result["error"], result
    assert result["failed_stage"] == "moving_reacquire"
    assert sum(name == "RuntimeMachine.start" for _, name, _ in cell.commands) == 1
    assert not any(cell.valves)


def test_moving_slow_preflight_refits_before_servo(monkeypatch):
    cell = distant_moving_cell(monkeypatch)
    original = cell.rpc

    def delayed(name, *args):
        if name.endswith(".validatePath1"):
            cell.wait(.090)
        return original(name, *args)

    cell.rpc = delayed
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "engaged", result


def test_moving_precheck_subdivides_sensitive_j3_but_rejects_a_branch_jump(monkeypatch):
    cell = Cell(monkeypatch)
    cell.sample = moving_sample(cell, velocity=0.)
    original = cell.rpc
    branch = False
    queries = []

    def rpc(name, *args):
        if name.endswith(".inverseKinematics"):
            pose = list(args[1])
            queries.append(pose[2])
            pose[2] = 20. * pose[2] + (.08 if branch and pose[2] > .010 else 0.)
            return [pose, 0]
        return original(name, *args)

    cell.rpc = rpc
    result = cell.run(monkeypatch, mode="moving", action="plan")
    assert result["phase"] == "moving_ready", result
    assert queries[1] > queries[2] > 0.
    branch = True
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "J3 关节跳变" in result["error"]
    assert "关节连续性预检" in result["error"]
    assert all(method == "RobotAlgorithm.validatePath1" for _, method, _ in cell.commands)


@pytest.mark.parametrize("sustained", [False, True])
def test_moving_fine_plans_less_frequently_without_skipping_servo_ticks(monkeypatch, sustained):
    cell = Cell(monkeypatch)
    cell.position[2] = -.010
    sample = moving_sample(cell, velocity=.002)
    rpc = cell.rpc
    ik_times = []

    def seen(servo):
        actual, obs = sample(servo)
        t = cell.now
        if not sustained:
            obs[1][0, 3] = .002 * min(t, 1.15)
        obs[1][0, 3] += .0008 * np.sin(42 * t) + .0004 * np.sin(13 * t)
        obs[1][1, 3] += .0006 * np.sin(24 * t)
        obs[1][2, 3] += .00045 * np.cos(38 * t)
        obs[1][:3, :3] = cv2.Rodrigues(np.array([.003 * np.sin(31 * t), 0., 0.]))[0]
        return actual, obs

    def trace(name, *args):
        if name.endswith("inverseKinematics") and cell.runtime == "Running":
            ik_times.append(cell.now)
        return rpc(name, *args)

    cell.sample, cell.rpc = seen, trace
    result = cell.run(monkeypatch, mode="moving")
    if sustained:
        # With simultaneous drift and noise the velocity repeatedly leaves the
        # suction window. Filtering the command must not override that guard.
        assert result["phase"] == "fault" and "本轮对位范围" in result["error"], result
        assert not any(name.endswith("setStandardDigitalOutput") for _, name, _ in cell.commands)
    else:
        assert result["phase"] == "engaged", result
    points = [(t, args[0]) for t, name, args in cell.commands if name.endswith("servoJoint")]
    times, poses = map(np.asarray, zip(*points))
    assert np.allclose(np.diff(times), control.PERIOD)
    assert len(points) / 2 <= len(ik_times) < .60 * len(points)
    assert max(np.diff(ik_times)) <= control.MOVING_PLAN_PERIOD + 1e-9
    # Wrist oscillation on this synthetic trace previously gave RMS jerk 0.624.
    jerk = np.diff(poses, n=3, axis=0) / control.PERIOD**3
    assert np.sqrt(np.mean(jerk[:, 3]**2)) < .30
    assert np.abs(jerk).max() <= control.JOINT_JERK_LIMIT


def test_moving_board_can_be_grasped_while_still_translating_slowly(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.012, 0., .008]
    cell.sample = moving_sample(cell, velocity=.002)
    original_rpc = cell.rpc
    contact_errors = []

    def rpc(name, *args):
        if name == "rob1.IoControl.setStandardDigitalOutput":
            contact_errors.append(np.linalg.norm(cell.position[:3] - [.002 * cell.now, 0., .070]))
        return original_rpc(name, *args)

    cell.rpc = rpc
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "engaged", result
    assert len(contact_errors) == 2 and max(contact_errors) < control.CONTACT_POSITION_LIMIT
    setpoints = [args[0] for _, method, args in cell.commands if method == "MotionControl.servoJoint"]
    assert len(setpoints) > 60 and setpoints[-1][0] - setpoints[0][0] > .015
    assert cell.valves == [True, True]


@pytest.mark.parametrize("sweep_until", [1.15, 2.40])
def test_fast_lateral_follow_waits_for_slowdown_then_picks(monkeypatch, sweep_until):
    cell = Cell(monkeypatch)
    cell.position[2] = -.015
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    original = session.publish
    fast = []

    def publish(phase, **metrics):
        if phase == "tracking" and metrics["follow_only"]:
            fast.append((cell.now, cell.position.copy(), metrics))
        original(phase, **metrics)

    session.publish = publish
    sample = moving_sample(cell, velocity=.030)

    def sweep(servo):
        actual, obs = sample(servo)
        obs[1][0, 3] = .030 * min(cell.now, sweep_until)
        return actual, obs

    cell.sample = sweep
    result = cell.run(monkeypatch, mode="moving", session=session)
    assert result["phase"] == "engaged", result
    assert len(fast) > 10 and fast[-1][1][0] - fast[0][1][0] > .012
    assert all(m["speed_limit_mm_s"] == 35 and m["turn_limit_deg_s"] == 12
               and not m["capture_window"] and pose[2] < .070 - .045 for _, pose, m in fast)
    assert np.linalg.norm(cell.position[:3] - [.030 * sweep_until, 0., .070]) < control.CONTACT_POSITION_LIMIT
    assert all(t > sweep_until for t, name, _ in cell.commands if name == "IoControl.setStandardDigitalOutput")
    if sweep_until > 2.:
        methods = [name for _, name, _ in cell.commands]
        assert methods.count("RuntimeMachine.start") == 2
        stop = methods.index("RuntimeMachine.stop")
        assert "RobotAlgorithm.validatePath1" in methods[stop:methods.index("RuntimeMachine.start", stop)]


@pytest.mark.parametrize("fault", ["blocked", "unbounded", "overspeed"])
def test_fast_follow_faults_cannot_trigger_suction(monkeypatch, fault):
    cell = Cell(monkeypatch)
    cell.position[2] = -.020
    original = cell.rpc
    sample = moving_sample(cell, velocity=.030)

    def rpc(name, *args):
        if fault == "blocked" and name.endswith("validatePath1") and cell.now > 1.:
            return -24
        return original(name, *args)

    def sweep(servo):
        actual, obs = sample(servo)
        if fault == "overspeed":
            obs[1][0, 3] += .025 * max(0., cell.now - .6)
        return actual, obs

    cell.rpc, cell.sample = rpc, sweep
    result = cell.run(monkeypatch, mode="moving")
    expected = {"blocked": "-24", "unbounded": "本轮对位范围", "overspeed": "35 mm/s"}
    assert result["phase"] == "fault" and expected[fault] in result["error"], result
    methods = [name for _, name, _ in cell.commands]
    assert methods.count("RuntimeMachine.start") == (2 if fault == "unbounded" else 1)
    assert "IoControl.setStandardDigitalOutput" not in methods and not cell.servo_mode


@pytest.mark.parametrize("gap, lateral, normal, turn, expected", [
    (.08, .032, 0., 0., None), (.08, 0., 0., 10., None),
    (.08, .040, 0., 0., "35 mm/s"), (.08, 0., 0., 14., "12°/s"),
    (.025, .024, 0., 0., "20 mm/s"), (.025, 0., 0., 10., "8°/s"),
    (.08, 0., .025, 0., "法向移动过快"),
])
def test_speed_limits_depend_on_clearance_and_direction(monkeypatch, gap, lateral, normal, turn, expected):
    cell = Cell(monkeypatch)
    cell.position[2] = .070 - gap
    sample = moving_sample(cell, velocity=lateral)

    def motion(servo):
        actual, obs = sample(servo)
        obs[1][2, 3] += normal * cell.now
        obs[1][:3, :3] = cv2.Rodrigues(np.array([0., 0., np.deg2rad(turn) * cell.now]))[0]
        return actual, obs

    cell.sample = motion
    result = cell.run(monkeypatch, mode="moving", action="plan")
    if expected:
        assert result["phase"] == "fault" and expected in result["error"], result
    else:
        assert result["phase"] == "moving_ready", result
    assert all(method == "RobotAlgorithm.validatePath1" for _, method, _ in cell.commands)


def test_motion_fit_reduces_a_single_depth_spike_without_enabling_contact():
    moving = control.MovingBoard()
    for i in range(10):
        pose = np.eye(4)
        pose[0, 3] = .025 * i * .06 + (.010 if i == 9 else 0.)
        assert moving.update((i * .06, pose, np.array([0., 0., -1.]), .210))
    assert moving.raw_velocity[0] > .035
    assert .025 <= moving.speed < .035 and moving.follow_only
    assert moving.position_error > .004 and not moving.capture_window


def test_moving_board_keeps_standoff_outside_the_capture_speed(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = .048
    cell.sample = moving_sample(cell, velocity=.009)
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "超出了本轮对位范围" in result["error"], result
    setpoints = [args[0] for _, method, args in cell.commands if method == "MotionControl.servoJoint"]
    assert len(setpoints) > 10 and max(pose[2] for pose in setpoints) < .064
    assert not any(method == "IoControl.setStandardDigitalOutput" for _, method, _ in cell.commands)


def test_moving_board_reacquires_once_if_it_moves_before_the_valves_open(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.012, 0., .008]
    original_sample = moving_sample(cell, velocity=.002)
    shifted = False

    def sample(servo):
        nonlocal shifted
        if cell.runtime == "Stopped" and any(name == "MotionControl.servoJoint" for _, name, _ in cell.commands):
            shifted = True
        actual, observation = original_sample(servo)
        if shifted:
            observation[1][0, 3] += .008
        return actual, observation

    cell.sample = sample
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "engaged", result
    methods = [method for _, method, _ in cell.commands]
    assert methods.count("RuntimeMachine.start") == 2
    stops = [i for i, method in enumerate(methods) if method == "RuntimeMachine.stop"]
    assert len(stops) == 2 and stops[-1] < methods.index("IoControl.setStandardDigitalOutput")
    assert cell.valves == [True, True]


def test_moving_board_rejects_a_pose_spike_and_predicts_from_the_last_good_frame():
    moving = control.MovingBoard()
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


def test_moving_board_stops_when_a_fresh_frame_arrives_after_an_expired_gap(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = .008
    original_sample = moving_sample(cell, velocity=.002)
    frames = 0

    def sample(servo):
        nonlocal frames
        actual, observation = original_sample(servo)
        if cell.runtime == "Running":
            frames += 1
            if frames in (4, 5):
                return actual, None
        return actual, observation

    cell.sample = sample
    result = cell.run(monkeypatch, mode="moving")
    assert result["phase"] == "fault" and "连续视觉反馈已过期" in result["error"], result
    assert any(method == "MotionControl.stopJoint" for _, method, _ in cell.commands)
    assert cell.valves == [False, False]


@pytest.mark.parametrize("loss, cancel, phase", [(1., None, "fault"), (None, 1., "stopped")])
def test_interruption_stops_servo_without_touching_valve(monkeypatch, loss, cancel, phase):
    cell = Cell(monkeypatch, loss_at=loss)
    assert cell.run(monkeypatch, cancel_at=cancel)["phase"] == phase
    assert [method for _, method, _ in cell.commands[-3:]] == [
        "MotionControl.stopJoint", "MotionControl.setServoMode", "RuntimeMachine.stop",
    ]
    assert not any(cell.valves) and not cell.servo_mode
    last_point = max(t for t, method, _ in cell.commands if method == "MotionControl.servoJoint")
    assert last_point <= 1 + (control.MAX_FRAME_AGE if loss else 0)


@pytest.mark.parametrize("index", [0, 1])
def test_already_active_valve_blocks_all_commands(monkeypatch, index):
    cell = Cell(monkeypatch)
    cell.valves[index] = True
    assert cell.run(monkeypatch)["phase"] == "fault"
    assert cell.commands == []


@pytest.mark.parametrize("pose, details", [
    ([.34, 0., 0., 0., 0., 2.95], ["横向偏差", "腕部角度差", "直线位移"]),
    ([-.060, 0., -.330, 0., 0., 0.], ["直线位移 404.5 mm（上限 240 mm）"]),
    ([.011, 0., .060, 0., 0., 0.], ["横向偏差 11.0 mm（上限 10 mm）", "近接触限制"]),
])
def test_out_of_range_start_explains_limit_before_any_commands(monkeypatch, pose, details):
    cell = Cell(monkeypatch)
    cell.position = np.asarray(pose)
    status = cell.run(monkeypatch)
    assert status["phase"] == "fault" and "起点超出对位范围" in status["error"]
    assert all(detail in status["error"] for detail in details)
    assert cell.commands == []


@pytest.mark.parametrize("mode, movement", [("tracking", "servoJoint"), ("fixed", "moveLine")])
def test_start_automatically_reaches_a_checked_preposition_then_picks(monkeypatch, mode, movement):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.060, 0., -.168]
    state = cell.run(monkeypatch, mode=mode)
    assert state["phase"] == "engaged", state
    first_move = next(i for i, (_, name, _) in enumerate(cell.commands)
                      if name == f"MotionControl.{movement}")
    checks = [args for _, name, args in cell.commands[:first_move] if name == "RobotAlgorithm.validatePath1"]
    assert len(checks) >= 2
    assert np.allclose(checks[0][1][:3], [-.060, 0., -.168])
    assert np.linalg.norm(np.asarray(checks[0][3][:3]) - [.012, 0., .070]) < control.MAX_REACH
    assert cell.valves == [True, True]


def test_start_does_not_move_if_no_preposition_path_passes(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.090, 0., -.071]
    original_rpc = cell.rpc

    def rpc(name, *args):
        response = original_rpc(name, *args)
        return -18 if name == "rob1.RobotAlgorithm.validatePath1" else response

    cell.rpc = rpc
    state = cell.run(monkeypatch)
    assert state["phase"] == "fault" and "未找到" in state["error"] and "-18" in state["error"]
    assert cell.commands and all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)
    assert cell.valves == [False, False]


@pytest.fixture
def distant_fixed_board(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[2] = -.325
    sample = cell.sample

    def stationary_sample(servo):
        current, observation = sample(servo)
        if observation is not None:
            observation[1][0, 3] = 0.
        return current, observation

    cell.sample = stationary_sample
    return cell


@pytest.mark.parametrize("mode", ["fixed", "github"])
def test_far_fixed_board_manual_move_stops_at_the_observation_waypoint(monkeypatch, distant_fixed_board, mode):
    cell = distant_fixed_board
    sample = cell.sample
    last_frame = -1.

    def sparse_far_frames(servo):
        nonlocal last_frame
        current, observation = sample(servo)
        if current[2, 3] < -.30:
            if cell.now - last_frame < .19:
                return current, None
            last_frame = cell.now
        return current, observation

    cell.sample = sparse_far_frames
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    status = cell.run(monkeypatch, action="plan", mode=mode, session=session)
    assert status["phase"] == "planned" and status["coarse_stage"], status
    assert not any(method == "MotionControl.moveLine" for _, method, _ in cell.commands)
    waypoint = session.planned_pose[2][:3, 3]
    assert .18 <= .070 - waypoint[2] <= .23

    session.stop = control.Event()
    status = cell.run(monkeypatch, action="preposition", mode=mode, session=session)
    assert status["phase"] == ("planned" if mode == "github" else "prepositioned"), status
    assert not status.get("coarse_stage")
    assert "停稳并复拍" in status["note"]
    assert sum(method == "MotionControl.moveLine" for _, method, _ in cell.commands) == 1
    assert np.allclose(cell.position[:3], waypoint)
    assert cell.valves == [False, False]

    if mode == "github":
        session.stop = control.Event()
        status = cell.run(monkeypatch, action="preposition", mode=mode, session=session)
        assert status["phase"] == "prepositioned" and status["github_handoff_ready"], status
        assert cell.valves == [False, False]


@pytest.mark.parametrize("mode", ["fixed", "github"])
def test_far_fixed_board_full_cycle_replans_at_the_observation_waypoint(monkeypatch, distant_fixed_board, mode):
    cell = distant_fixed_board
    initial = cell.position.copy()
    status = cell.run(monkeypatch, mode=mode)
    assert status["phase"] == "engaged" and status["returned_to_start"], status
    lines = [np.asarray(args[0]) for _, method, args in cell.commands if method == "MotionControl.moveLine"]
    assert .18 <= .070 - lines[0][2] <= .23
    assert np.allclose(lines[-2], lines[0])
    assert np.allclose(cell.position, initial)
    assert cell.valves == [True, True]


def test_far_fixed_board_lost_at_the_observation_waypoint_blocks_next_move(monkeypatch, distant_fixed_board):
    cell = distant_fixed_board
    cell.loss_at = 2.
    status = cell.run(monkeypatch, mode="github")
    assert status["phase"] == "fault" and status["failed_stage"] == "coarse_rechecking", status
    assert sum(method == "MotionControl.moveLine" for _, method, _ in cell.commands) == 1
    assert not any(method == "MotionControl.servoJoint" for _, method, _ in cell.commands)
    assert cell.valves == [False, False]


def test_preposition_checks_and_moves_to_a_fine_start_without_suction(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.090, 0., -.071]
    cell.valves = [True, True]
    assert cell.run(monkeypatch)["phase"] == "fault"
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    plan = cell.run(monkeypatch, action="plan", session=session)
    assert plan["phase"] == "planned" and "基座 XYZ" in plan["note"]
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)
    assert cell.valves == [True, True]
    expected = session.planned_pose[2][:3, 3].copy()

    cell.valves = [False, False]
    session.stop = control.Event()
    def feedback_snapshot():
        return SimpleNamespace(joints=cell.position.copy(), joint_speeds=np.zeros(6))

    feedback = SimpleNamespace(start=lambda: None, stop=lambda: None, close=lambda: None,
                               snapshot=feedback_snapshot, wait_for_runtime=lambda *_: feedback_snapshot())
    outcome = cell.run(monkeypatch, action="preposition", session=session, feedback=feedback)
    assert outcome["phase"] == "prepositioned", outcome
    assert np.allclose(cell.position[:3], expected, atol=.0025)
    assert any(name == "MotionControl.servoJoint" for _, name, _ in cell.commands)
    assert all(name != "IoControl.setStandardDigitalOutput" for _, name, _ in cell.commands)


def test_background_feedback_expiring_during_ik_blocks_servo_command():
    joint_values = np.zeros(6)
    methods = []

    def rpc(method, *_):
        methods.append(method)
        return [joint_values.tolist(), 0]

    checks = iter((SimpleNamespace(joints=joint_values), None))

    def snapshot():
        sample = next(checks)
        if sample is None:
            raise RuntimeError("机械臂状态反馈已过期")
        return sample

    servo = control.Servo(rpc, "rob1", lambda: None)
    servo.feedback = SimpleNamespace(snapshot=snapshot)
    servo.reference = joint_values.copy()
    servo.minimum, servo.maximum = np.full(6, -2.), np.full(6, 2.)
    with pytest.raises(RuntimeError, match="状态反馈已过期"):
        servo.send(np.eye(4), control.monotonic() + 1.)
    assert methods == ["rob1.RobotAlgorithm.inverseKinematics"]


@pytest.mark.parametrize("rate", [control.JOINT_REFERENCE_RATE, control.GITHUB_JOINT_REFERENCE_RATE])
def test_smoothed_joint_step_does_not_overshoot_and_respects_command_limits(rate):
    goal = np.array([.045])
    position = velocity = acceleration = np.zeros(1)
    commands = [0.] * 3
    for _ in range(45):
        position, velocity, acceleration = control.joint_reference_step(
            goal, position, velocity, acceleration, control.PERIOD, rate=rate,
        )
        commands.append(float(position[0]))
    assert all(value <= .045 for value in commands)
    assert commands[-1] == pytest.approx(.045, abs=1e-5)
    rates = np.diff(commands) / control.PERIOD
    accelerations = np.diff(rates) / control.PERIOD
    jerks = np.diff(accelerations) / control.PERIOD
    assert np.max(np.abs(rates)) < control.JOINT_SPEED_LIMIT
    assert np.max(np.abs(accelerations)) < control.JOINT_ACCEL_LIMIT
    assert np.max(np.abs(jerks)) < control.JOINT_JERK_LIMIT


def test_follow_only_impulse_bounds_for_all_accepted_joint_leads():
    # With goal = position + lead, the tracker from lead to each of the
    # three finite differences is linear and time invariant. For a bounded
    # lead sequence, the absolute impulse response sum bounds every output.
    servo = control.FollowOnlyServo(None, "rob1", lambda: None)
    q = v = a = 0.
    samples = [q, q, q]
    for tick in range(int(np.ceil(38. / control.PERIOD)) + 1):
        lead = control.IK_JOINT_CHANGE_LIMIT if not tick else 0.
        q, v, a = control.joint_reference_step(q + lead, q, v, a, control.PERIOD, rate=servo.reference_rate)
        samples.append(q)
    for limit in (control.JOINT_SPEED_LIMIT, control.JOINT_ACCEL_LIMIT, control.JOINT_JERK_LIMIT):
        samples = np.diff(samples) / control.PERIOD
        assert np.sum(np.abs(samples)) < .9 * limit


def test_follow_only_reverses_j4_with_real_plan_cache_and_no_acceleration_retry(monkeypatch):
    cell = Cell(monkeypatch)

    def rpc(name, *args):
        if name.endswith("inverseKinematics"):
            # A 6 mm command maps to 0.030 rad of J4, well inside the IK limit.
            return [[0., 0., 0., 5. * args[1][0], 0., 0.], 0]
        return cell.rpc(name, *args)

    servo = control.FollowOnlyServo(rpc, "rob1", lambda: None)
    plan = control.MovingJointPlan()
    servo.open()
    try:
        for direction in [1.] * 36 + [-1.] * 36 + [1., -1.] * 20:
            actual = np.eye(4)
            actual[0, 3] = cell.position[3] / 5.
            target = actual.copy()
            target[0, 3] += direction * .006
            scale = servo.send(target, cell.now + .05, actual=actual, plan=plan,
                               phase=("intercept_align", True), stamp=control.time() - .020)
            assert scale == 1.
            cell.wait(control.PERIOD)
    finally:
        servo.close()
    angles = [args[0][3] for _, method, args in cell.commands if method == "MotionControl.servoJoint"]
    assert len(angles) == plan.sends == 112 and plan.solves < plan.sends
    assert angles[35] > .06 and angles[71] < angles[35] - .06
    values = np.r_[0., 0., 0., angles]
    for limit in (control.JOINT_SPEED_LIMIT, control.JOINT_ACCEL_LIMIT, control.JOINT_JERK_LIMIT):
        values = np.diff(values) / control.PERIOD
        assert np.max(np.abs(values)) < limit
    assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)


def test_follow_only_still_rejects_invalid_acceleration_state(monkeypatch):
    cell = Cell(monkeypatch)
    servo = control.FollowOnlyServo(cell.rpc, "rob1", lambda: None)
    servo.open()
    try:
        servo.sent_velocity[3] = .06
        with pytest.raises(control.JointTargetRejected, match="J4 .*加速度超限.*0.65 rad/s²"):
            servo.send(np.eye(4), cell.now + .05, actual=np.eye(4))
    finally:
        servo.close()
    assert not any(name == "MotionControl.servoJoint" for _, name, _ in cell.commands)


def test_github_joint_speed_respects_each_active_controller_limit(monkeypatch):
    cell = Cell(monkeypatch)

    def rpc(name, *args):
        if name == "rob1.RobotConfig.getLimitJointMaxSpeeds":
            return [.12, 2., 2., 2., 2., 2.]
        return cell.rpc(name, *args)

    servo = control.Servo(rpc, "rob1", lambda: None, github=True)
    try:
        servo.open()
        assert servo.joint_speed_limit == pytest.approx([.12] + [control.GITHUB_JOINT_SPEED_LIMIT] * 5)
        assert servo.reference_rate > control.JOINT_REFERENCE_RATE
    finally:
        servo.close()


def test_ik_angle_wrap_keeps_current_turn_but_large_joint_jump_is_rejected():
    joints = np.zeros(6)
    joints[0] = np.deg2rad(179)
    goal = joints.copy()
    goal[0] = np.deg2rad(-179)
    sent = []

    def rpc(method, *args):
        if method.endswith("getJointPositions"):
            return joints.tolist()
        if method.endswith("inverseKinematics"):
            return [goal.tolist(), 0]
        sent.append(args[0])
        return 0

    servo = control.Servo(rpc, "rob1", lambda: None)
    servo.reference = joints.copy()
    servo.minimum, servo.maximum = np.full(6, -4.), np.full(6, 4.)
    servo.send(np.eye(4), control.monotonic() + 1.)
    assert joints[0] < sent[0][0] < np.deg2rad(181)
    goal[0] = np.deg2rad(-171)
    with pytest.raises(RuntimeError, match="关节跳变"):
        servo.send(np.eye(4), control.monotonic() + 1.)
    assert len(sent) == 1


@pytest.mark.parametrize("upper, expected_scale", [(2., .5), (.03, .25)])
def test_servo_retries_a_shorter_cartesian_step_without_relaxing_joint_limits(upper, expected_scale):
    attempts = []
    sent = []

    def rpc(method, *args):
        if method.endswith("getJointPositions"):
            return [0.] * 6
        if method.endswith("inverseKinematics"):
            distance = args[1][0]
            attempts.append(distance)
            return [[0., distance, 0., 0., 0., 0.], 0]
        assert method.endswith("servoJoint")
        sent.append(args[0])
        return 0

    servo = control.Servo(rpc, "rob1", lambda: None)
    servo.reference = np.zeros(6)
    servo.minimum = np.full(6, -2.)
    servo.maximum = np.array([2., upper, 2., 2., 2., 2.])
    pose = np.eye(4)
    pose[0, 3] = .08
    assert servo.send(pose, control.monotonic() + 1., actual=np.eye(4)) == expected_scale
    assert attempts == pytest.approx([.08, .04] if expected_scale == .5 else [.08, .04, .02])
    assert len(sent) == 1 and 0 < sent[0][1] < upper


def test_moving_plan_reduces_lead_after_large_j3_and_rechecks_feedback(monkeypatch):
    cell = Cell(monkeypatch)
    queries = []

    def rpc(name, *args):
        if name.endswith("inverseKinematics"):
            queries.append(args[1][2])
            return [[0., 0., args[1][2] * 38., 0., 0., 0.], 0]
        return cell.rpc(name, *args)

    servo = control.Servo(rpc, "rob1", lambda: None)
    servo.open()
    plan = control.MovingJointPlan()
    pose = np.eye(4)
    pose[2, 3] = .006

    def send():
        # This mock maps metres to J3 radians at a gain of 38. Undo it for FK.
        actual = np.eye(4)
        actual[2, 3] = cell.position[2] / 38.
        return servo.send(pose, cell.now + .05, actual=actual,
                          plan=plan, phase="follow", stamp=control.time() - .025)

    try:
        assert send() < .25
        assert len(queries) == 2 and plan.scale < .25
        assert abs(plan.goal[2]) < control.IK_JOINT_CHANGE_LIMIT
        cell.wait(control.PERIOD)
        send()
        assert len(queries) == 2 and plan.sends == 2
        cell.wait(control.PERIOD)
        send()
        assert queries[-1] < .002 and plan.sends == 3
        cell.wait(control.PERIOD)
        cell.position[2] += .040
        with pytest.raises(RuntimeError, match="关节反馈偏离"):
            send()
        assert plan.sends == 3
    finally:
        servo.close()


def test_moving_plan_ignores_old_goal_on_phase_change_or_stale_sample(monkeypatch):
    cell = Cell(monkeypatch)
    plan = control.MovingJointPlan()
    command = np.eye(4)
    plan.commit(np.zeros(6), command, "approach", control.time() - .025, 1., cell.now)
    cell.wait(control.PERIOD)
    assert plan.reusable(command, "approach", control.time())
    assert not plan.reusable(command, "hold", control.time())
    shifted = command.copy()
    shifted[1, 3] += .004
    assert not plan.reusable(shifted, "approach", control.time())
    plan.stamp = control.time() - .165
    assert not plan.reusable(command, "approach", control.time())


def test_ik_retry_never_sends_a_late_setpoint(monkeypatch):
    now = 0.
    attempts = []
    monkeypatch.setattr(control, "monotonic", lambda: now)

    def rpc(method, *args):
        nonlocal now
        if method.endswith("getJointPositions"):
            return [0.] * 6
        assert method.endswith("inverseKinematics")
        attempts.append(args[1][0])
        now += .028
        return [[args[1][0], 0., 0., 0., 0., 0.], 0]

    servo = control.Servo(rpc, "rob1", lambda: None)
    servo.reference = np.zeros(6)
    servo.minimum, servo.maximum = np.full(6, -2.), np.full(6, 2.)
    pose = np.eye(4)
    pose[0, 3] = .08
    with pytest.raises(RuntimeError, match="J1 关节跳变.*发送期限"):
        servo.send(pose, .05, actual=np.eye(4))
    assert attempts == pytest.approx([.08, .04])


@pytest.mark.parametrize("limit, joint_error", [(2., "J4 关节跳变"), (.10, "J4 逆解超出控制柜关节上限")])
def test_persistent_ik_failure_stops_the_arm_and_reports_the_axis(monkeypatch, limit, joint_error):
    cell = Cell(monkeypatch)
    original_rpc = cell.rpc
    attempts = []

    def rpc(name, *args):
        if name == "rob1.RobotConfig.getLimitJointMaxPositions":
            return [2., 2., 2., limit, 2., 2.]
        if name == "rob1.RobotAlgorithm.inverseKinematics" and cell.now >= 1.:
            attempts.append(args[1])
            return [[0., 0., 0., .2, 0., 0.], 0]
        return original_rpc(name, *args)

    cell.rpc = rpc
    state = cell.run(monkeypatch)
    assert state["phase"] == "fault" and joint_error in state["error"] and "缩小步进" in state["error"]
    assert len(attempts) == 3 and attempts[0] != attempts[-1]
    assert any(name == "MotionControl.stopJoint" for _, name, _ in cell.commands)
    assert cell.runtime == "Stopped" and cell.valves == [False, False]


def test_planning_needs_four_fresh_consistent_poses_with_one_outlier(monkeypatch):
    cell = Cell(monkeypatch)
    offsets = iter((0., .001, .013, -.001, .0005))

    def sample(_):
        target = np.eye(4)
        target[0, 3] = next(offsets)
        return np.eye(4), (control.time(), target, np.array([0., 0., -1.]), .095)

    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    session.stop = SimpleNamespace(wait=cell.wait, is_set=lambda: False)
    _, observation = session.stable_observation(None, SimpleNamespace(sample=sample))
    assert cell.now == pytest.approx(4 * control.STABLE_OBSERVATION_PERIOD)
    assert observation[1][0, 3] == pytest.approx(.0005)


def test_preflight_reports_visible_tag_without_depth(monkeypatch):
    cell = Cell(monkeypatch)
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    session.stop = SimpleNamespace(wait=cell.wait, is_set=lambda: False)
    images = SimpleNamespace(sample=lambda _: (np.eye(4), None), last_issue="标签中心缺少有效深度")
    with pytest.raises(RuntimeError, match="标签中心缺少有效深度"):
        session.stable_observation(None, images, timeout=.20)


def test_preposition_rejects_a_plan_after_start_position_changes(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.090, 0., -.071]
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    assert cell.run(monkeypatch, action="plan", session=session)["phase"] == "planned"
    cell.position[0] -= .020
    session.stop = control.Event()
    state = cell.run(monkeypatch, action="preposition", session=session)
    assert state["phase"] == "fault" and "偏离规划" in state["error"]
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


def test_preposition_stops_without_suction_when_vision_is_lost(monkeypatch):
    cell = Cell(monkeypatch, loss_at=.9)
    cell.position[:3] = [-.090, 0., -.071]
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    assert cell.run(monkeypatch, action="plan", session=session)["phase"] == "planned"
    session.stop = control.Event()
    state = cell.run(monkeypatch, action="preposition", session=session)
    assert state["phase"] == "fault" and "标签丢失" in state["error"]
    assert any(name == "MotionControl.stopJoint" for _, name, _ in cell.commands)
    assert all(name != "IoControl.setStandardDigitalOutput" for _, name, _ in cell.commands)


def test_fixed_preposition_uses_feedback_without_sampling_camera_while_moving(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.090, 0., -.071]
    original_sample = cell.sample

    def sample(servo):
        assert cell.line is None
        return original_sample(servo)

    cell.sample = sample
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    assert cell.run(monkeypatch, action="plan", mode="fixed", session=session)["phase"] == "planned"
    endpoint = session.planned_pose[2][:3, 3].copy()
    session.stop = control.Event()
    outcome = cell.run(monkeypatch, action="preposition", mode="fixed", session=session)
    assert outcome["phase"] == "prepositioned", outcome
    assert np.allclose(cell.position[:3], endpoint, atol=.0025)
    assert not any(cell.valves)
    line_speeds = [args[2] for _, method, args in cell.commands if method == "MotionControl.moveLine"]
    assert line_speeds == [pytest.approx(.030)]
    assert not any(method == "MotionControl.servoJoint" for _, method, _ in cell.commands)


@pytest.mark.parametrize("board_moves", [False, True])
def test_fixed_pick_rechecks_vision_before_suction(monkeypatch, board_moves):
    cell = Cell(monkeypatch)
    original_sample = cell.sample

    def sample(servo):
        assert cell.runtime == "Stopped"
        actual, observation = original_sample(servo)
        if not board_moves:
            observation[1][0, 3] = 0.
        return actual, observation

    cell.sample = sample
    outcome = cell.run(monkeypatch, mode="fixed")
    assert outcome["phase"] == ("fault" if board_moves else "engaged"), outcome
    assert cell.valves == [not board_moves] * 2
    assert any(method == "MotionControl.moveLine" for _, method, _ in cell.commands)
    assert all(method != "MotionControl.servoJoint" for _, method, _ in cell.commands)


def test_fixed_pick_can_enable_suction_near_contact_with_an_occluded_tag(monkeypatch):
    cell = Cell(monkeypatch)
    original_sample = cell.sample
    original_rpc = cell.rpc
    grip_positions = []

    def sample(servo):
        actual, observation = original_sample(servo)
        if cell.position[2] > .065:
            return actual, None
        observation[1][0, 3] = 0.
        return actual, observation

    cell.sample = sample
    def rpc(name, *args):
        if name == "rob1.IoControl.setStandardDigitalOutput":
            grip_positions.append(cell.position[2])
        return original_rpc(name, *args)

    cell.rpc = rpc
    result = cell.run(monkeypatch, mode="fixed")
    assert result["phase"] == "engaged", result
    assert len(grip_positions) == 2
    assert all(0. < .070 - z <= control.FIXED_SUCTION_GAP for z in grip_positions)
    assert np.allclose(cell.position, 0.) and result["returned_to_start"]
    assert cell.valves == [True, True]


@pytest.mark.parametrize("shift", [.004, .010])
def test_fixed_pick_replans_final_line_after_stable_hover_sample(monkeypatch, shift):
    cell = Cell(monkeypatch)
    cell.position[2] = -.040
    original_sample = cell.sample

    def sample(servo):
        assert cell.line is None
        actual, obs = original_sample(servo)
        obs[1][0, 3] = shift if cell.position[2] > -.020 else 0.
        return actual, obs

    cell.sample = sample
    outcome = cell.run(monkeypatch, mode="fixed")
    lines = [args[0] for _, method, args in cell.commands if method == "MotionControl.moveLine"]
    if shift < .008:
        assert outcome["phase"] == "engaged", outcome
        assert len(lines) == 4 and lines[1][0] == pytest.approx(shift, abs=.001)
        assert np.allclose(lines[2], lines[0]) and np.allclose(lines[3][:3], [0., 0., -.040])
    else:
        assert outcome["phase"] == "fault" and "悬停后标签位置发生变化" in outcome["error"]
        assert len(lines) == 1 and cell.valves == [False, False]


def test_hover_comparison_reuses_route_and_never_operates_valves(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.025, 0., -.065]
    initial = cell.position.copy()
    original_sample = cell.sample

    def sample(servo):
        actual, obs = original_sample(servo)
        obs[1][0, 3] = 0.
        return actual, obs

    cell.sample = sample
    preview = SimpleNamespace(tag_counts=lambda: (int(cell.now * 30), int(cell.now * 27)))
    session = control.PickSession(preview, None, "fake", "", "rob1", ".")
    assert cell.run(monkeypatch, action="hover_plan", mode="fixed", session=session)["phase"] == "hover_ready"
    assert all(method == "RobotAlgorithm.validatePath1" for _, method, _ in cell.commands)
    cell.commands.clear()
    session.stop = control.Event()
    result = cell.run(monkeypatch, action="hover_test", mode="fixed", session=session)
    assert result["phase"] == "hover_done", result
    endpoint = cell.position[:3].copy()
    assert sum(method == "MotionControl.moveLine" for _, method, _ in cell.commands) == 1
    cell.commands.clear()
    session.stop = control.Event()
    result = cell.run(monkeypatch, action="hover_test", mode="github", session=session)
    assert result["phase"] == "fault" and not any("servoJoint" in cmd[1] for cmd in cell.commands)
    assert set(result["hover_results"]) == {"fixed"}
    cell.position = initial
    session.stop = control.Event()
    result = cell.run(monkeypatch, action="hover_test", mode="github", session=session)
    assert result["phase"] == "hover_done", result
    assert np.allclose(cell.position[:3], endpoint, atol=.003)
    assert set(result["hover_results"]) == {"fixed", "github"}
    assert result["hover_results"]["github"]["send_p95_ms"] == pytest.approx(60.)
    assert not any(method in ("IoControl.setStandardDigitalOutput", "MotionControl.moveLine")
                   for _, method, _ in cell.commands)
    assert cell.valves == [False, False]


def test_fixed_pick_waits_for_joint_speed_feedback_before_ending_the_segment(monkeypatch):
    cell = Cell(monkeypatch)
    original_rpc, original_sample = cell.rpc, cell.sample
    speed_checks = []

    def rpc(name, *args):
        if name == "rob1.RobotState.getJointSpeeds" and cell.position[2] > .065:
            speed_checks.append(cell.now)
            if len(speed_checks) <= 3:
                return [.040] + [0.] * 5
        return original_rpc(name, *args)

    def sample(servo):
        actual, observation = original_sample(servo)
        observation[1][0, 3] = 0.
        return actual, observation

    cell.rpc = rpc
    cell.sample = sample
    assert cell.run(monkeypatch, mode="fixed")["phase"] == "engaged"
    stop_time = next(stamp for stamp, method, _ in cell.commands if method == "IoControl.setStandardDigitalOutput")
    assert len(speed_checks) >= 6
    assert stop_time - speed_checks[3] >= control.SETTLE_TIME - 1e-8


def test_fixed_pick_keeps_both_valves_on_if_the_return_path_is_rejected(monkeypatch):
    cell = Cell(monkeypatch)
    original_rpc, original_sample = cell.rpc, cell.sample

    def rpc(name, *args):
        if name == "rob1.RobotAlgorithm.validatePath1" and all(cell.valves):
            return -24
        return original_rpc(name, *args)

    def sample(servo):
        actual, observation = original_sample(servo)
        observation[1][0, 3] = 0.
        return actual, observation

    cell.rpc, cell.sample = rpc, sample
    result = cell.run(monkeypatch, mode="fixed")
    assert result["phase"] == "fault" and "带载回位路线" in result["error"] and "-24" in result["error"]
    assert .065 < cell.position[2] < .070 and cell.valves == [True, True]
    valve_writes = [args for _, method, args in cell.commands if method == "IoControl.setStandardDigitalOutput"]
    assert valve_writes == [(0, True), (1, True)]


@pytest.mark.parametrize("servo_exits", [True, False])
def test_tracking_suction_requires_servo_exit_even_if_stop_commands_are_rejected(monkeypatch, servo_exits):
    cell = Cell(monkeypatch)
    original_rpc, original_sample = cell.rpc, cell.sample

    def rpc(name, *args):
        result = original_rpc(name, *args)
        if name == "rob1.MotionControl.stopJoint":
            return -4
        if name == "rob1.MotionControl.setServoMode" and args == (False,):
            cell.servo_mode = not servo_exits
            return -3
        return result

    def sample(servo):
        actual, observation = original_sample(servo)
        observation[1][0, 3] = 0.
        return actual, observation

    cell.rpc = rpc
    cell.sample = sample
    state = cell.run(monkeypatch)
    assert state["phase"] == ("engaged" if servo_exits else "fault"), state
    assert cell.valves == [servo_exits] * 2


def test_fixed_line_requests_stop_if_feedback_is_stale(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.090, 0., -.071]
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    assert cell.run(monkeypatch, action="plan", mode="fixed", session=session)["phase"] == "planned"
    session.stop = control.Event()
    feedback = cell.line_feedback()
    snapshot = feedback.snapshot

    def stale_while_moving(runtime):
        if cell.line is not None:
            raise RuntimeError("后台运动反馈已过期。")
        return snapshot(runtime)

    feedback.snapshot = stale_while_moving
    state = cell.run(monkeypatch, action="preposition", mode="fixed", session=session, feedback=feedback)
    assert state["phase"] == "fault" and "反馈已过期" in state["error"]
    assert any(method == "MotionControl.stopLine" for _, method, _ in cell.commands)
    assert all(method != "IoControl.setStandardDigitalOutput" for _, method, _ in cell.commands)


@pytest.mark.parametrize("label_shift", [.004, .009])
def test_github_control_reuses_preposition_handoff_and_rejects_label_drift(monkeypatch, label_shift):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.025, 0., -.065]
    original_sample = cell.sample
    offset = 0.

    def fixed_sample(servo):
        actual, observation = original_sample(servo)
        observation[1][0, 3] = offset
        return actual, observation

    cell.sample = fixed_sample
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    plan = cell.run(monkeypatch, action="plan", mode="github", session=session)
    assert plan["phase"] == "planned", plan
    assert np.linalg.norm(session.planned_pose[2][:3, 3] - [0., 0., .070]) <= control.FINE_ENTRY_DISTANCE
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)
    session.stop = control.Event()
    status = cell.run(monkeypatch, action="preposition", mode="github", session=session)
    assert status["phase"] == "prepositioned" and status["github_handoff_ready"], status
    handoff = session.github_handoff
    assert (handoff.start[:3, 3] - handoff.hover[:3, 3]) @ handoff.normal >= 0.

    follow = session.follow_github
    follow_calls = []

    def capture_follow(servo, images, start, hover, anchor, *args, **kwargs):
        follow_calls.append((hover, anchor))
        return follow(servo, images, start, hover, anchor, *args, **kwargs)

    monkeypatch.setattr(session, "follow_github", capture_follow)
    cell.commands.clear()
    offset = label_shift
    session.stop = control.Event()
    result = cell.run(monkeypatch, mode="github", session=session)
    if label_shift > .006:
        assert result["phase"] == "fault" and "标签位置变动" in result["error"], result
        assert not cell.commands and not follow_calls and cell.valves == [False, False]
        return
    assert result["phase"] == "engaged", result
    assert len(follow_calls) == 1
    assert np.array_equal(follow_calls[0][0], handoff.hover)
    assert np.array_equal(follow_calls[0][1], handoff.target)
    methods = [method for _, method, _ in cell.commands]
    assert methods.index("MotionControl.servoJoint") < methods.index("RuntimeMachine.stop")
    assert methods.index("RuntimeMachine.stop") < methods.index("MotionControl.moveLine")
    assert methods.index("MotionControl.moveLine") < methods.index("IoControl.setStandardDigitalOutput")
    valves = [i for i, method in enumerate(methods) if method == "IoControl.setStandardDigitalOutput"]
    assert methods[:valves[0]].count("MotionControl.moveLine") == 1
    assert methods[valves[-1] + 1:].count("MotionControl.moveLine") == 2
    assert result["returned_to_start"] and np.allclose(cell.position[:3], handoff.start[:3, 3])
    assert cell.valves == [True, True]


@pytest.mark.parametrize("native", [False, True])
def test_official_servo_mode_is_confirmed_and_exited_before_moveline(monkeypatch, native):
    cell = Cell(monkeypatch, modern_servo=True)
    cell.position[:3] = [-.025, 0., -.024]
    original_sample = cell.sample

    def fixed_sample(servo):
        actual, observation = original_sample(servo)
        observation[1][0, 3] = 0.
        return actual, observation

    cell.sample = fixed_sample
    sdk_calls = []

    def motion(name, *args):
        sdk_calls.append(name)
        return cell.rpc(f"rob1.MotionControl.{name}", *args)

    def runtime(name):
        sdk_calls.append(name)
        return cell.rpc(f"RuntimeMachine.{name}")

    sdk = SimpleNamespace(methods=control.AuboSdkMotion.methods, runtime_methods=control.AuboSdkMotion.runtime_methods,
                          call=motion, call_runtime=runtime, close=lambda: None) if native else None
    state = cell.run(monkeypatch, mode="github", sdk=sdk)
    assert state["phase"] == "engaged", state
    calls = [(method, args) for _, method, args in cell.commands]
    selected = [(index, args) for index, (method, args) in enumerate(calls)
                if method == "MotionControl.setServoModeSelect"]
    assert [args for _, args in selected] == [(1,), (0,)]
    assert selected[0][0] < next(i for i, (method, _) in enumerate(calls) if method == "MotionControl.servoJoint")
    assert selected[1][0] < next(i for i, (method, _) in enumerate(calls) if method == "MotionControl.moveLine")
    assert not any(method == "MotionControl.setServoMode" for method, _ in calls)
    if native:
        assert sdk_calls.index("start") < sdk_calls.index("servoJoint") < sdk_calls.index("stop")
        assert sdk_calls.index("stop") < sdk_calls.index("moveLine")


def test_moveline_acknowledgment_without_motion_never_enables_suction(monkeypatch):
    cell = Cell(monkeypatch)
    original_rpc = cell.rpc

    def rpc(name, *args):
        result = original_rpc(name, *args)
        if name == "rob1.MotionControl.moveLine":
            cell.line = None
        return result

    cell.rpc = rpc
    outcome = cell.run(monkeypatch, mode="fixed")
    assert outcome["phase"] == "fault" and "未确认启动" in outcome["error"]
    assert any(method == "MotionControl.stopLine" for _, method, _ in cell.commands)
    assert cell.valves == [False, False]


def test_github_lost_tag_stops_before_final_line(monkeypatch):
    cell = Cell(monkeypatch, loss_at=1.)
    cell.position[:3] = [-.025, 0., -.024]
    result = cell.run(monkeypatch, mode="github")
    assert result["phase"] == "fault" and "视觉反馈已过期" in result["error"], result
    methods = [method for _, method, _ in cell.commands]
    assert "MotionControl.stopJoint" in methods
    assert "MotionControl.moveLine" not in methods
    assert cell.valves == [False, False]


def test_github_reports_acknowledged_commands_separately_from_measured_motion(monkeypatch):
    cell = Cell(monkeypatch, loss_at=1.)
    cell.position[:3] = [-.025, 0., -.024]
    original_rpc = cell.rpc

    def rpc(name, *args):
        if name == "rob1.MotionControl.servoJoint":
            return 0
        return original_rpc(name, *args)

    cell.rpc = rpc
    result = cell.run(monkeypatch, mode="github")
    assert result["phase"] == "fault" and result["failed_stage"] == "github_follow"
    assert result["commands_sent"] > 0
    assert result["actual_motion"] is False and result["actual_shift_mm"] == 0.
    assert cell.valves == [False, False]


def test_github_joint_discontinuity_in_preflight_blocks_motion(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[:3] = [-.025, 0., -.024]
    original_rpc = cell.rpc

    def rpc(name, *args):
        if name == "rob1.RobotAlgorithm.inverseKinematics" and args[1][2] > -.018:
            solution = list(args[1])
            solution[2] += np.deg2rad(4.77)
            return [solution, 0]
        return original_rpc(name, *args)

    cell.rpc = rpc
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    plan = cell.run(monkeypatch, action="hover_plan", mode="fixed", session=session)
    assert plan["phase"] == "hover_ready" and "J3 关节跳变" in plan["hover_github_error"]
    status = cell.run(monkeypatch, mode="github")
    assert status["phase"] == "fault" and status["control_mode"] == "github"
    assert "关节连续性预检" in status["error"] and "J3 关节跳变" in status["error"]
    assert all(method == "RobotAlgorithm.validatePath1" for _, method, _ in cell.commands)
    assert cell.valves == [False, False]


def test_github_handoff_tries_a_different_hover_after_ik_rejection():
    start, target = np.eye(4), np.eye(4)
    start[2, 3], target[2, 3] = -.020, .070
    normal = np.array([0., 0., -1.])
    checked = []

    def check_joints(_, hover):
        checked.append(hover[2, 3])
        if hover[2, 3] < -.005:
            raise control.JointTargetRejected("J3 关节跳变", 3)

    servo = SimpleNamespace(validate_path=lambda *_: None, check_github_joint_route=check_joints)
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    handoff = session.make_github_handoff(servo, start, (0., target, normal, .19), .007)
    assert checked[0] == pytest.approx(-.010)
    assert handoff.hover[2, 3] == pytest.approx(0.)


def test_preposition_rejects_mode_change_after_planning():
    live = SimpleNamespace(state=lambda: {"phase": "live"})
    session = control.PickSession(live, live, "fake", "", "rob1", ".")
    session.planned_pose = object()
    session.planned_mode = "fixed"
    session.status = {"phase": "planned"}
    with pytest.raises(ValueError, match="控制模式已切换"):
        session.action("preposition", "github")
    assert session.worker is None


@pytest.mark.parametrize("position", [(0., 0., .061), (.006, 0., .067), (0., 0., .075)])
def test_fixed_suction_remains_off_outside_the_near_window(monkeypatch, position):
    cell = Cell(monkeypatch)
    cell.position[:3] = position
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    session.stop = SimpleNamespace(wait=cell.wait, is_set=lambda: False)
    images = SimpleNamespace(calibration=cell.calibration, sample=lambda _: (None, None))
    servo = control.Servo(cell.rpc, "rob1", session.cancelled)
    contact = np.eye(4)
    contact[2, 3] = .070
    with pytest.raises(RuntimeError, match="超出静态吸取范围"):
        session.engage_fixed(servo, images, contact, np.array([0., 0., -1.]))
    assert not any(cell.valves)


def test_singular_hover_is_replaced_and_rechecked_before_pick(monkeypatch):
    cell = Cell(monkeypatch)
    original_rpc = cell.rpc
    first = True

    def rpc(name, *args):
        nonlocal first
        result = original_rpc(name, *args)
        if name == "rob1.RobotAlgorithm.validatePath1" and first:
            first = False
            return -24
        return result

    cell.rpc = rpc
    outcome = cell.run(monkeypatch)
    assert outcome["phase"] == "engaged", outcome
    methods = [name for _, name, _ in cell.commands]
    starts = [i for i, name in enumerate(methods) if name == "RuntimeMachine.start"]
    assert len(starts) == 2
    assert "MotionControl.stopJoint" in methods[starts[0]:starts[1]]
    assert "RobotAlgorithm.validatePath1" in methods[starts[0]:starts[1]]
    assert methods.index("IoControl.setStandardDigitalOutput") > starts[1]


def test_persistent_singular_path_names_the_rejected_segment(monkeypatch):
    cell = Cell(monkeypatch)
    cell.position[0] = .030
    original_rpc = cell.rpc

    def rpc(name, *args):
        result = original_rpc(name, *args)
        return -24 if name == "rob1.RobotAlgorithm.validatePath1" else result

    cell.rpc = rpc
    state = cell.run(monkeypatch)
    assert state["phase"] == "fault"
    assert "移动到抓取悬停点" in state["error"] and "-24" in state["error"]
    assert all(name == "RobotAlgorithm.validatePath1" for _, name, _ in cell.commands)


def test_automatic_binding_of_do01_blocks_all_commands(monkeypatch):
    cell = Cell(monkeypatch)
    cell.assignments[1] = "HighWhenRunning"
    state = cell.run(monkeypatch)
    assert state["phase"] == "fault" and "DO01" in state["error"]
    assert cell.commands == []


GOOD_FINAL_FRAME = (.006, .001, 2.5, .025)
FINAL_JITTER_FRAME = (.009, .005, 4., .025)


@pytest.mark.parametrize("frames, expected_error", [
    ([GOOD_FINAL_FRAME, FINAL_JITTER_FRAME, GOOD_FINAL_FRAME, GOOD_FINAL_FRAME], None),
    ([GOOD_FINAL_FRAME, FINAL_JITTER_FRAME, GOOD_FINAL_FRAME, FINAL_JITTER_FRAME], "视觉复查未通过"),
    ([FINAL_JITTER_FRAME] * 4, "视觉复查未通过"),
    ([(.012, .001, 2.5, .025)], "视觉偏差过大"),
    ([GOOD_FINAL_FRAME, GOOD_FINAL_FRAME, (.006, .001, 2.5, .100)], "未取得足够的新画面"),
])
def test_final_suction_requires_three_good_frames_including_the_latest(monkeypatch, frames, expected_error):
    cell = Cell(monkeypatch)
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    session.stop = SimpleNamespace(wait=cell.wait, is_set=lambda: False)
    servo = control.Servo(cell.rpc, "rob1", session.cancelled)
    samples = iter(frames)

    def sample(_):
        depth_error, displacement, angle, age = next(samples)
        goal = control.flange_transform([displacement, 0., 0., 0., 0., np.deg2rad(angle)])
        return np.eye(4), (control.time() - age, goal, [0., 0., -1.], cell.calibration.depth + depth_error)

    images = SimpleNamespace(calibration=cell.calibration, sample=sample)
    if expected_error is None:
        session.engage(servo, images)
        assert cell.valves == [True, True]
    else:
        with pytest.raises(RuntimeError, match=expected_error):
            session.engage(servo, images)
        assert not any(cell.valves)
        assert cell.commands == []


@pytest.mark.parametrize("reject, missing_readback", [(1, None), (None, 1)])
def test_second_valve_fault_reports_partial_state_without_rewriting(monkeypatch, reject, missing_readback):
    cell = Cell(monkeypatch, reject_output=reject, missing_readback=missing_readback)
    state = cell.run(monkeypatch)
    assert state["phase"] == "fault"
    assert "DO00 ON，DO01 OFF" in state["error"]
    assert cell.valves[0]
    assert [args for _, name, args in cell.commands if name == "IoControl.setStandardDigitalOutput"] == [
        (0, True), (1, True),
    ]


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


@pytest.mark.parametrize("delay,visible,valid", [(.017, True, True), (.050, True, False), (.017, False, False)])
def test_intercept_fallback_requires_unused_recent_frame_and_visible_tag(monkeypatch, delay, visible, valid):
    now = 125.
    monkeypatch.setattr(control, "time", lambda: now)
    k = np.array([[390., 0., 310.], [0., 390., 242.], [0., 0., 1.]])
    corners = np.array([[265.82, 211.415], [378.484, 209.638], [381.612, 323.293], [267.951, 325.32]])
    uv = np.array([(x, y) for x in np.linspace(290., 350., 10) for y in np.linspace(240., 300., 10)])
    support = np.column_stack((uv, np.full(len(uv), .206)))
    frames = [TagFrame(now - .01, "cam", k, corners if visible else None, .206),
              TagFrame(now - .01 - delay, "cam", k, corners, .206, support)]
    preview = SimpleNamespace(tag_before=lambda t: next((f for f in frames if f.stamp <= t), None))
    calibration = SimpleNamespace(serial="cam", tag_to_pick=lambda *_: np.eye(4), flange_camera=np.eye(4), size=.06)
    feedback = SimpleNamespace(snapshot=lambda: SimpleNamespace(flange=np.eye(4), stamp=now),
                               flange_at=lambda stamp: np.eye(4))
    images = control.PickObservations(preview, calibration, moving=True, follow_only=True)
    servo = SimpleNamespace(feedback=feedback)
    observation = images.sample(servo)[1]
    assert (observation is not None) == valid
    if valid:
        assert observation[0] == frames[1].stamp
    assert images.sample(servo)[1] is None


def test_depth_plane_pose_checks_metric_marker_geometry():
    k = np.array([[390., 0, 310.], [0, 390., 242.], [0, 0, 1.]])
    corners = np.array([[250., 182.], [370., 182.], [370., 302.], [250., 302.]])
    support = np.array([(u, v, .195) for u in np.linspace(270., 350., 9) for v in np.linspace(202., 282., 9)])
    normals = [np.array([.08, 0., .997]), np.array([-.08, 0., .997])]
    pose = depth_plane_pose(corners, .195, k, .060, support, normals)
    assert np.allclose(pose[:3, 3], [0., 0., .195], atol=1e-5)
    assert np.allclose(pose[:3, 1], [0., 0., 1.], atol=1e-5)
    assert depth_plane_pose(corners, .195, k, .080, support, normals) is None
