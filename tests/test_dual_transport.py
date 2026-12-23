"""Offline regression tests for single-writer RPC and shutdown verification."""
from threading import Event, current_thread

import pytest

from capture_sim import pick_control as control
from capture_sim.aubo_rpc import AuboRpc
from test_adaptive_mpc import Immediate, commands
from test_hover_mpc import mpc_cell


@pytest.mark.parametrize("failure", ["first", "second", "none"])
def test_only_dual_setpoints_use_prepared_connections(monkeypatch, failure):
    cell = mpc_cell(monkeypatch)
    original = cell.rpc

    class Transport:
        closed = False
        prepared = sent = 0
        connect_ms = 12.

        def __call__(self, name, *args):
            assert not name.endswith("servoJoint")
            return original(name, *args)

        def preconnect(self):
            return self

        def wait_ready(self, timeout):
            if failure == "first":
                raise TimeoutError()

        def prepare(self, timeout):
            assert 0 < timeout <= .006001
            if failure == "second" and self.sent:
                raise TimeoutError()
            self.prepared += 1

        def call(self, name, *args):
            assert name == "rob1.MotionControl.servoJoint"
            self.sent += 1
            assert self.sent == self.prepared
            return original(name, *args)

        def close(self):
            self.closed = True

    transport = cell.rpc = Transport()
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    state = cell.run(monkeypatch, mode="mpc_adaptive", cancel_at=1.5)
    assert transport.closed and cell.runtime == "Stopped" and not cell.servo_mode
    assert len(commands(cell)) == transport.sent
    if failure == "none":
        assert state["phase"] == "stopped" and transport.sent > 10, state
    else:
        assert state["phase"] == "fault" and "建连" in state["error"], state
        assert transport.sent == (0 if failure == "first" else 1)


class Socket:
    def __init__(self):
        self.closed = Event()

    def connect(self):
        self.worker = current_thread()

    def close(self):
        self.closed.set()


def test_only_writer_sends_and_disconnect_never_replays(monkeypatch):
    rpc = AuboRpc("fake")
    sockets, writes = [], []

    def new():
        sockets.append(Socket())
        return sockets[-1]

    def exchange(conn, request):
        assert current_thread() is writer and conn.worker is not writer
        assert not conn.auto_open
        writes.append(request["id"])
        if len(writes) == 2:
            raise TimeoutError("lost acknowledgement")
        return {"id": request["id"], "result": 0}

    writer = current_thread()
    monkeypatch.setattr(rpc, "new_connection", new)
    monkeypatch.setattr(rpc, "exchange_on", exchange)
    stream = rpc.preconnect()
    try:
        stream.wait_ready(1)
        assert not writes
        stream.prepare(1)
        assert stream.call("test") == 0
        stream.prepare(1)
        with pytest.raises(TimeoutError):
            stream.call("test")
        with pytest.raises(RuntimeError, match="No prepared"):
            stream.call("test")
        stream.wait_ready(1)
    finally:
        stream.close()
    assert writes == [1, 2] and len(sockets) == 3
    assert all(s.closed.wait(1) for s in sockets)


def test_connect_deadline_no_delayed_send(monkeypatch):
    rpc = AuboRpc("fake")
    sock = Socket()
    gate = Event()
    sock.connect = lambda: gate.wait(1)
    monkeypatch.setattr(rpc, "new_connection", lambda: sock)
    monkeypatch.setattr(rpc, "exchange_on", lambda *_: pytest.fail("unexpected send"))
    servo = control.AdaptiveMpcServo(rpc, "rob1", lambda: None)
    servo.stream = rpc.preconnect()
    try:
        with pytest.raises(RuntimeError, match="建连未赶上"):
            servo.send_point(None, control.monotonic(), (), None)
    finally:
        servo.close()
        gate.set()
    assert sock.closed.wait(1) or servo.stream.pending.cancelled()


@pytest.mark.parametrize("issue", ["recover", "still_running", "timeout", "wrong_type", "stale"])
def test_stop_requires_fresh_complete_poll_without_write_retry(monkeypatch, issue):
    now = [0.]
    monkeypatch.setattr(control, "monotonic", lambda: now[0])
    monkeypatch.setattr(control, "sleep", lambda seconds: now.__setitem__(0, now[0]+seconds))
    writes, reads = [], []

    class Controller:
        def __call__(self, method, *args):
            writes.append((method, args))
            return -3 if method.endswith("setServoModeSelect") else 0

        def batch(self, methods):
            assert methods == ["RuntimeMachine.getStatus", "rob1.RobotState.isSteady",
                               "rob1.MotionControl.getQueueSize", "rob1.MotionControl.getExecId",
                               "rob1.MotionControl.getServoModeSelect"]
            reads.append(now[0])
            if len(reads) == 1 or issue == "timeout":
                now[0] += .14
                raise TimeoutError("read timeout")
            if issue == "stale":
                now[0] += 1.2
            if issue == "still_running":
                return ["Stopped", True, 0, -1, 1] if len(reads)%2 else ["Running", True, 0, -1, 0]
            return ["Stopped", True, 0, -1, False if issue == "wrong_type" else 0]

    servo = control.AdaptiveMpcServo(Controller(), "rob1", lambda: None)
    servo.runtime = servo.moving = True
    servo.servo_api = "select"
    if issue == "recover":
        servo.close()
        assert "复核通过" in servo.stop_note and not servo.moving and len(reads) == 2
    else:
        with pytest.raises(RuntimeError, match="停机未完全确认.*-3"):
            servo.close()
        assert not servo.stop_note and now[0] >= 1.2
    assert all(t < 1.2 for t in reads)
    assert writes == [("rob1.MotionControl.stopJoint", (.8,)),
                      ("rob1.MotionControl.setServoModeSelect", (0,)), ("RuntimeMachine.stop", ())]
