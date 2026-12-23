"""Batch read AUBO motion feedback independently of the ServoJ control loop."""

from dataclasses import dataclass
from http.client import HTTPException
from threading import Condition, Event, Thread
from time import perf_counter, time

import numpy as np

from .aubo_calibration import flange_transform
from .aubo_io import suction_output_states
from .handeye import FlangePoseBuffer


FEEDBACK_PERIOD = .025
FEEDBACK_MAX_AGE = .105
GUARDS = {
    "RobotState.getRobotModeType": "Running",
    "RobotState.getSafetyModeType": "Normal",
    "RobotState.isWithinSafetyLimits": True,
    "RobotState.isCollisionOccurred": False,
    "RobotManage.getOperationalMode": "Manual",
}


@dataclass(frozen=True)
class MotionSample:
    started: float
    stamp: float
    flange: np.ndarray
    joints: np.ndarray
    joint_speeds: np.ndarray
    steady: bool
    queue_size: int
    exec_id: int
    runtime: str
    issue: str | None

    @property
    def line_idle(self):
        return self.steady and self.queue_size == 0 and self.exec_id == -1


class MotionFeedback:
    def __init__(self, rpc, robot, *, holding=False):
        self.rpc = rpc
        self.holding = holding
        prefix = f"{robot}."
        self.methods = [prefix + name for name in (
            "RobotState.getToolPose", "RobotState.getJointPositions", "RobotState.getJointSpeeds", *GUARDS,
            "IoControl.getStandardDigitalOutputs", "RobotState.isSteady", "MotionControl.getQueueSize",
            "MotionControl.getExecId",
        )] + ["RuntimeMachine.getStatus"]
        self.clock_offset = time() - perf_counter()
        self.buffer = FlangePoseBuffer(max_gap=FEEDBACK_MAX_AGE, capacity=12)
        self.changed = Condition()
        self.stopped = Event()
        self.latest = None
        self.error = None
        self.worker = Thread(target=self.run, name="AUBO motion feedback", daemon=True)

    def start(self):
        self.worker.start()

    def stop(self):
        self.stopped.set()

    def close(self):
        self.stop()
        self.worker.join(timeout=.25)

    def collect(self, started):
        try:
            pose, joints, speeds, *values, outputs, steady, queued, exec_id, runtime = self.rpc.batch(self.methods)
        except TimeoutError as error:
            raise TimeoutError(f"运动状态批量查询超时，耗时 {(perf_counter()-started)*1000:.0f} ms。") from error
        finish = perf_counter()
        if abs((time() - finish) - self.clock_offset) > .035:
            raise RuntimeError("系统时钟变动，无法同步相机和机械臂。")
        if finish - started >= FEEDBACK_MAX_AGE:
            raise RuntimeError("控制柜返回的运动反馈已经过期。")
        flange = flange_transform(pose)
        joints = np.asarray(joints, dtype=float)
        speeds = np.asarray(speeds, dtype=float)
        if joints.shape != (6,) or speeds.shape != (6,) or not (np.isfinite(joints).all() and np.isfinite(speeds).all()):
            raise ValueError("控制柜返回无效关节反馈。")
        if (not isinstance(runtime, str) or type(steady) is not bool or type(queued) is not int
                or queued < 0 or type(exec_id) is not int or exec_id < -1):
            raise ValueError("控制柜返回无效运行时状态。")
        issue = None
        for (name, expected), actual in zip(GUARDS.items(), values, strict=True):
            if type(actual) is not type(expected) or actual != expected:
                issue = f"{name} 当前为 {actual!r}，要求 {expected!r}。"
                break
        mismatched = [name for name, on in suction_output_states(outputs).items() if on != self.holding]
        if mismatched:
            state = "已关闭，回位已中止。" if self.holding else "已开启，伺服已中止。"
            issue = f"{'、'.join(mismatched)} {state}"
        stamp = self.clock_offset + (started + finish) / 2
        return MotionSample(started, stamp, flange, joints, speeds, steady, queued, exec_id, runtime, issue)

    def run(self):
        while not self.stopped.is_set():
            started = perf_counter()
            try:
                sample = self.collect(started)
                with self.changed:
                    self.buffer.add(sample.stamp, sample.flange)
                    self.latest = sample
                    self.error = None
                    self.changed.notify_all()
            except (HTTPException, OSError, RuntimeError, ValueError, TypeError) as error:
                with self.changed:
                    self.error = str(error)
                    self.changed.notify_all()
            self.stopped.wait(max(0., FEEDBACK_PERIOD - (perf_counter() - started)))

    def wait_for_runtime(self, runtime, cancelled):
        deadline = perf_counter() + .75
        with self.changed:
            while perf_counter() < deadline:
                cancelled()
                if self.latest is not None and not self.error and self.latest.runtime == runtime:
                    return self.check_locked(runtime)
                self.changed.wait(.025)
        raise RuntimeError(f"未取得运行时 {runtime} 的有效运动反馈。" + (self.error or ""))

    def check_locked(self, runtime):
        if self.error:
            raise RuntimeError(f"后台运动反馈异常，伺服已中止。 {self.error}")
        sample = self.latest
        if self.stopped.is_set() or sample is None or perf_counter() - sample.started >= FEEDBACK_MAX_AGE:
            raise RuntimeError("机械臂状态反馈已过期，伺服已中止。")
        if sample.issue:
            raise RuntimeError(sample.issue)
        if sample.runtime != runtime:
            raise RuntimeError(f"控制柜运行时变为 {sample.runtime!r}，伺服已中止。")
        return sample

    def snapshot(self, runtime="Running"):
        with self.changed:
            return self.check_locked(runtime)

    def flange_at(self, capture_time):
        with self.changed:
            self.check_locked("Running")
            return self.buffer.at(capture_time)
