"""Adaptive MPC startup transport tests. No live RPC client or motion."""
from types import SimpleNamespace

import pytest

from capture_sim import pick_control as control
from test_adaptive_mpc import Immediate, MODE, commands
from test_hover_mpc import mpc_cell


class Transport:
    timeout = .14

    def __init__(self, cell, issue):
        self.cell = cell
        self.original = cell.rpc
        self.issue = issue
        self.calls = []

    def __call__(self, name, *args):
        name = name.removeprefix("rob1.")
        self.calls.append((name, self.timeout))
        if self.timeout == .5 and name == "RobotConfig.getLimitJointMaxPositions":
            count = self.calls.count((name, .5))
            if self.issue == "read_all" or (self.issue == "read_once" and count == 1):
                self.cell.wait(.5)
                raise TimeoutError("timed out")
        if name == "RuntimeMachine.start":
            if self.issue in ("lost", "offline", "unknown", "unsafe"):
                if self.issue != "offline":
                    self.original(name)
                self.cell.wait(.5)
                raise TimeoutError("timed out")
            if self.issue == "reject":
                return -24
            if self.issue == "slow":
                self.cell.wait(.29)
        if self.issue == "unknown" and name == "RuntimeMachine.getStatus" and self.timeout == .5:
            self.cell.wait(.5)
            raise TimeoutError("timed out")
        if self.issue == "servo_timeout" and name == "MotionControl.servoJoint":
            self.original("rob1." + name, *args)
            raise TimeoutError("timed out")
        return self.original(name if name.startswith("RuntimeMachine.") else "rob1."+name, *args)


def run_case(monkeypatch, issue):
    cell = mpc_cell(monkeypatch)
    rpc = cell.rpc = Transport(cell, issue)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    if issue == "unsafe":
        original = cell.line_feedback
        def feedback(**kwargs):
            f = original(**kwargs)
            read = f.snapshot
            def snapshot(*args):
                state = read(*args)
                state.line_idle = False
                return state
            f.snapshot = snapshot
            return f
        cell.line_feedback = feedback
    result = cell.run(monkeypatch, mode=MODE, cancel_at=2.2)
    assert not cell.servo_mode and cell.runtime == "Stopped", result
    assert not any(name.startswith("IoControl.set") for _, name, _ in cell.commands)
    assert rpc.calls.count(("RuntimeMachine.start", .5)) <= 1
    assert all(t == .5 for name, t in rpc.calls if name == "RuntimeMachine.start")
    assert all(t == .14 for name, t in rpc.calls if name in (
        "MotionControl.servoJoint", "MotionControl.setServoMode", "RuntimeMachine.stop"))
    return cell, result


@pytest.mark.parametrize("issue", ["read_once", "slow", "lost"])
def test_dual_start_recovers_without_replaying_writes(monkeypatch, issue):
    cell, result = run_case(monkeypatch, issue)
    assert result["phase"] == "stopped" and commands(cell), result
    assert cell.rpc.calls.count(("RuntimeMachine.start", .5)) == 1
    assert cell.rpc.calls.count(("RobotConfig.getLimitJointMaxPositions", .5)) == (2 if issue=="read_once" else 1)
    if issue == "lost":
        assert ("RuntimeMachine.getStatus", .5) in cell.rpc.calls
        assert "未重复启动" in result["note"]
    if issue == "read_once":
        assert "重读成功" in result["note"]


@pytest.mark.parametrize("issue,message", [
    ("read_all", "RobotConfig.getLimitJointMaxPositions"), ("offline", "Stopped"),
    ("unknown", "无法确认运行时"), ("unsafe", "停稳和空队列"), ("reject", "-24")])
def test_dual_rejects_unconfirmed_start(monkeypatch, issue, message):
    cell, result = run_case(monkeypatch, issue)
    assert result["phase"] == "fault" and result["failed_stage"] == "mpc_runtime", result
    assert message in result["error"] and not commands(cell), result
    if issue == "read_all":
        assert "500 ms" in result["error"]
        assert cell.rpc.calls.count(("RobotConfig.getLimitJointMaxPositions", .5)) == 2
        assert ("RuntimeMachine.start", .5) not in cell.rpc.calls
    if issue == "unknown":
        assert cell.rpc.calls.count(("RuntimeMachine.getStatus", .5)) == 2
    assert not any(n == "MotionControl.setServoMode" and args[0] for _,n,args in cell.commands)


def test_dual_motion_timeout_never_replays(monkeypatch):
    cell, result = run_case(monkeypatch, "servo_timeout")
    assert result["phase"] == "fault" and "MotionControl.servoJoint" in result["error"], result
    assert len(commands(cell)) == 1
    assert any(n == "MotionControl.stopJoint" for _,n,_ in cell.commands)


def test_sdk_timeout_restored_before_first_motion(monkeypatch):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    events = []
    def runtime(name):
        events.append(name)
        return cell.rpc("RuntimeMachine."+name)
    sdk = SimpleNamespace(methods=(), runtime_methods={"start","stop"}, call_runtime=runtime,
                          set_timeout_ms=events.append, close=lambda: events.append("close"))
    result = cell.run(monkeypatch, mode=MODE, cancel_at=1.4, sdk=sdk)
    assert result["phase"] == "stopped" and commands(cell), result
    assert events == [500,"start",140,"stop","close"]
