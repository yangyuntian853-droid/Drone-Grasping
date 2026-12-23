"""Deterministic exposure and send deadlines. No robot or camera connection."""
from types import SimpleNamespace

import numpy as np
import pytest

from capture_sim import d405_viewer as viewer, pick_control as control
from capture_sim.moving_board import MovingBoard
from test_adaptive_mpc import Immediate, commands
from test_hover_mpc import mpc_cell


def frame(stamp):
    return stamp, np.eye(4), np.array([0., 0., 1.]), .175


def run_span(patch, new_at, *, age=.078, elapsed=0.):
    session = control.PickSession(None, None, "fake", "", "rob1", ".")
    start = 30.
    clock = [start+elapsed]
    patch.setattr(control, "monotonic", lambda: clock[0])
    patch.setattr(control, "time", lambda: clock[0])
    patch.setattr(control, "sleep", lambda dt: clock.__setitem__(0, clock[0]+dt))
    moving = MovingBoard()
    for i in range(7, 0, -1):
        previous = frame(start-age-i*.04)
        moving.update(previous)
    samples = []
    pose = np.eye(4)
    pose[2, 3] = .080

    def sample(_):
        samples.append(clock[0])
        if len(samples) == 1:
            return pose, frame(start-age)
        if clock[0]-start >= new_at:
            return pose, frame(clock[0]-.028)
        return pose, None

    images = SimpleNamespace(sample=sample, last_issue="没有新鲜的同步图像",
                             waiting_sync=True,
                             calibration=SimpleNamespace(depth=.095))
    checked = []
    result = session.sample_dual_span(images, None, moving, previous, lambda _, o: checked.append(o[0]),
                                      start+.060, True)
    return result, checked, clock[0]


def test_new_sync_frame_replaces_one_that_would_expire_on_second_point(monkeypatch):
    (_, observed, accepted, waited), checked, now = run_span(monkeypatch, .012)
    assert accepted and .012 <= waited <= .0201
    assert len(checked) == 2 and checked[0] == pytest.approx(30.-.078)
    assert observed[0] == checked[-1] == pytest.approx(now-.028)
    assert 30.090-checked[0] > .160 and 30.090-observed[0] < .160


def test_good_frame_has_no_wait(monkeypatch):
    (_, observed, accepted, waited), checked, _ = run_span(monkeypatch, .012, age=.044)
    assert accepted and waited == 0 and checked == [observed[0]]


@pytest.mark.parametrize("recover", [True, False])
def test_planner_refresh_does_not_replay_or_move_send_grid(monkeypatch, recover):
    cell = mpc_cell(monkeypatch)
    monkeypatch.setattr(control, "ThreadPoolExecutor", Immediate)
    sample = cell.sample
    started = []

    def dropped_frame(servo):
        actual, observation = sample(servo)
        cell.waiting_sync = False
        if len(commands(cell)) == 63:
            if not started:
                started.append(cell.now)
            if not recover or cell.now-started[0] < .012:
                cell.waiting_sync = True
                return actual, None
        return actual, observation

    cell.sample = dropped_frame
    state = cell.run(monkeypatch, mode="mpc_rolling", cancel_at=3.4)
    sent = commands(cell)
    assert started and np.allclose(np.diff([t for t, _ in sent]), .030)
    if recover:
        assert state["phase"] == "stopped" and len(sent) > 70, state
    else:
        assert state["phase"] == "fault" and "末点过期" in state["error"], state
        assert len(sent) == 63
    assert cell.runtime == "Stopped" and not cell.servo_mode
    assert not any(n.startswith("IoControl.set") for _, n, _ in cell.commands)


@pytest.mark.parametrize("elapsed, new_at", [(0., .024), (.022, .031)])
def test_stale_frame_fails_even_when_refresh_would_arrive_after_budget(monkeypatch, elapsed, new_at):
    with pytest.raises(RuntimeError, match="末点过期"):
        run_span(monkeypatch, new_at, elapsed=elapsed)



def test_no_unsafe_or_expired_point_sends(monkeypatch):
    servo = control.AdaptiveMpcServo(None, "fake", lambda: None)
    servo.feedback = SimpleNamespace(snapshot=lambda: None)
    monkeypatch.setattr(control, "time", lambda: 20.)
    writes = []
    servo.command = lambda *args: writes.append(args)
    checked = ((np.eye(4), None, None), None)
    for age, remaining in [(.135, .030), (.161, 0.), (-.01, 0.)]:
        span = control.DualSpan(None, 20.-age, (), {})
        with pytest.raises(RuntimeError, match="轨迹关联图像已过期"):
            servo.send_point(None, control.monotonic(), [span], None, checked=checked, remaining=remaining)
    assert not writes


def test_preview_encoding_does_not_block_tags_or_mix_frames(monkeypatch):
    preview = viewer.Preview(None)
    preview.phase = "live"
    preview.frame = (1, "color", "depth", 50., .1, "depth", 172., "corners")
    marker = SimpleNamespace(stamp=1.)
    preview.tag_frames.append(marker)
    calls = []
    def encode(color, depth):
        assert not preview.changed._is_owned()
        assert preview.tag_before(2.) is marker
        calls.append((color, depth))
        return b"jpeg", .9
    monkeypatch.setattr(viewer, "preview_jpeg", encode)
    for _ in range(2):
        assert preview.frame_after(0) == (1, b"jpeg", 50., .9, .1, "depth", 172., "corners")
    assert calls == [("color", "depth")]
