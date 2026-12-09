from dataclasses import replace
from time import perf_counter

import numpy as np
import pytest

from capture_sim.aubo_feedback import FEEDBACK_MAX_AGE, GUARDS, MotionFeedback
from capture_sim.aubo_rpc import AuboRpc


def test_rpc_batch_keeps_request_order(monkeypatch):
    rpc = AuboRpc("fake")
    monkeypatch.setattr(rpc, "exchange", lambda batch: [
        {"id": request["id"], "result": request["method"]} for request in reversed(batch)
    ])
    assert rpc.batch(["readA", "readB"]) == ["readA", "readB"]


def test_motion_feedback_rejects_stale_data_and_fault_states():
    class Rpc:
        def batch(self, methods):
            assert methods[-1] == "RuntimeMachine.getStatus"
            return [[0.] * 6, [0.] * 6, [0.] * 6, *GUARDS.values(), 0, True, 0, -1, "Running"]

    feedback = MotionFeedback(Rpc(), "rob1")
    feedback.latest = feedback.collect(perf_counter())
    assert np.array_equal(feedback.snapshot().flange, np.eye(4))
    healthy = feedback.latest
    feedback.latest = replace(healthy, started=perf_counter() - FEEDBACK_MAX_AGE - .001)
    with pytest.raises(RuntimeError, match="反馈已过期"):
        feedback.snapshot()
    feedback.latest = replace(healthy, started=perf_counter(), issue="DO01 已开启")
    with pytest.raises(RuntimeError, match="DO01 已开启"):
        feedback.snapshot()


def test_loaded_return_requires_both_suction_outputs_in_motion_feedback():
    class Rpc:
        outputs = 3

        def batch(self, methods):
            return [[0.] * 6, [0.] * 6, [0.] * 6, *GUARDS.values(), self.outputs, True, 0, -1, "Stopped"]

    rpc = Rpc()
    feedback = MotionFeedback(rpc, "rob1", holding=True)
    feedback.latest = feedback.collect(perf_counter())
    assert feedback.snapshot("Stopped").line_idle
    rpc.outputs = 1
    feedback.latest = feedback.collect(perf_counter())
    with pytest.raises(RuntimeError, match="DO01 已关闭，回位已中止"):
        feedback.snapshot("Stopped")
