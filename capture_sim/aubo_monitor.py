"""Read-only AUBO telemetry for the local D405 dashboard."""

from http.client import HTTPException
from math import degrees, isfinite
from threading import Event, Lock, Thread
from time import monotonic

from .aubo_io import suction_output_states
from .aubo_rpc import AuboRpc


class RobotMonitor:
    def __init__(self, host, source_ip, robot):
        self.rpc = AuboRpc(host, source_ip, timeout=.75)
        self.robot = robot
        self.host = host
        self.snapshot = None
        self.last_sample = None
        self.error = None
        self.lock = Lock()
        self.stopped = Event()
        self.worker = Thread(target=self.run, name="AUBO telemetry", daemon=True)

    def state(self):
        with self.lock:
            state = {"host": self.host, "robot": self.robot}
            age = monotonic() - self.last_sample if self.last_sample is not None else None
            if self.error is not None or (age is not None and age > 1.5):
                return {**state, "phase": "offline", "error": self.error}
            if self.snapshot is None:
                return {**state, "phase": "starting"}
            return {**state, **self.snapshot, "phase": "live", "age_ms": round(age * 1000)}

    def run(self):
        model = None
        while not self.stopped.is_set():
            started = monotonic()
            try:
                if model is None:
                    if self.robot not in self.rpc("getRobotNames"):
                        raise RuntimeError("Configured robot name was not found.")
                    model = self.rpc(f"{self.robot}.RobotConfig.getRobotType")
                snapshot = self.read_snapshot(model)
            except (HTTPException, OSError, ValueError, RuntimeError) as error:
                model = None
                with self.lock:
                    self.error = str(error)
                self.stopped.wait(1.)
            else:
                with self.lock:
                    self.snapshot = snapshot
                    self.last_sample = started
                    self.error = None
                self.stopped.wait(max(0., .40 - (monotonic() - started)))

    def read_snapshot(self, model):
        prefix = self.robot
        fields = (
            ("mode", "RobotState.getRobotModeType"),
            ("operation", "RobotManage.getOperationalMode"),
            ("safety", "RobotState.getSafetyModeType"),
            ("steady", "RobotState.isSteady"),
            ("joints_deg", "RobotState.getJointPositions"),
            ("tcp", "RobotState.getTcpPose"),
        )
        methods = [f"{prefix}.{method}" for _, method in fields]
        *values, runtime, mask = self.rpc.batch([*methods, "RuntimeMachine.getStatus",
                                                  f"{prefix}.IoControl.getStandardDigitalOutputs"])
        snapshot = {key: value for (key, _), value in zip(fields, values, strict=True)}
        snapshot.update(model=model, runtime=runtime)
        outputs = suction_output_states(mask)
        snapshot.update({name.lower(): on for name, on in outputs.items()})
        for key in ("joints_deg", "tcp"):
            values = snapshot[key]
            if (not isinstance(values, list) or len(values) != 6 or
                    not all(type(value) in (int, float) and isfinite(value) for value in values)):
                raise ValueError(f"Invalid AUBO telemetry for {key}.")
        snapshot["joints_deg"] = [degrees(value) for value in snapshot["joints_deg"]]
        snapshot["tcp_mm"] = [1000 * value for value in snapshot.pop("tcp")[:3]]
        return snapshot

    def close(self):
        self.stopped.set()
        self.worker.join(timeout=2)
