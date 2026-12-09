"""Launch unmodified AUBO SDK examples against a local AuboSim instance."""

from http.client import HTTPException
from pathlib import Path
import socket
import subprocess
from threading import Lock
from time import monotonic, sleep

from .aubo_rpc import AuboRpc


EXAMPLES = {
    "moveline": ("example_movel_i5.exe", (30004,)),
    "servoj": ("example_servoj.exe", (30004, 30010, 30002)),
}
DEFAULT_DIR = Path("outputs/official-demos/bin")


class DemoSession:
    def __init__(self, directory=DEFAULT_DIR, rpc=None):
        self.directory = Path(directory).resolve()
        self.rpc = rpc if rpc is not None else AuboRpc("127.0.0.1", timeout=.35)
        self.lock = Lock()
        self.process = None
        self.log = None
        self.status = {"phase": "idle"}

    def simulator(self):
        try:
            names = self.rpc("getRobotNames")
            if not isinstance(names, list) or not names or not isinstance(names[0], str) or not names[0]:
                raise RuntimeError("本机服务未返回 AuboSim 机器人名称。")
            name = names[0]
            simulated = self.rpc(f"{name}.RobotManage.isSimulationEnabled")
        except (OSError, HTTPException) as error:
            raise RuntimeError("本机 AuboSim 未连接，请先启动监听 127.0.0.1 的仿真控制柜。") from error
        if simulated is not True:
            raise RuntimeError("本机控制柜未报告仿真模式，官方演示不可运行。")
        return name

    def check(self, example):
        filename, ports = EXAMPLES[example]
        executable = self.directory / filename
        if not executable.is_file():
            raise RuntimeError("未找到已编译的官方演示。请按项目 README 构建官方示例。")
        if example == "servoj" and not (self.directory.parent / "trajs" / "record6.offt").is_file():
            raise RuntimeError("官方 ServoJ 的 record6.offt 轨迹文件缺失。")
        name = self.simulator()
        for method, expected in (
            (f"{name}.RobotState.getRobotModeType", "Running"),
            (f"{name}.RobotState.getSafetyModeType", "Normal"),
            (f"{name}.RobotState.isSteady", True),
            ("RuntimeMachine.getStatus", "Stopped"),
        ):
            if self.rpc(method) != expected:
                raise RuntimeError("请先在 AuboSim 中使机器人进入正常、运行且停稳状态。")
        for port in ports:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=.3):
                    pass
            except OSError as error:
                raise RuntimeError(f"本机 AuboSim 的 {port} 端口未连接。") from error
        return executable

    def refresh(self):
        if self.process is None:
            return
        code = self.process.poll()
        if code is None:
            return
        self.process = None
        self.status.update(phase="finished" if code == 0 else "fault", exit_code=code)
        if code != 0:
            self.status["error"] = f"原版演示进程退出，返回码 {code}。"

    def snapshot(self):
        result = {**self.status, "active": self.process is not None}
        if self.log is not None:
            try:
                with self.log.open("rb") as stream:
                    stream.seek(max(0, self.log.stat().st_size - 3000))
                    lines = stream.read(3000).decode("utf-8", errors="replace").splitlines()
                result["log"] = "\n".join(lines[-10:])
            except OSError:
                result["log"] = ""
        return result

    def state(self):
        with self.lock:
            self.refresh()
            return self.snapshot()

    def action(self, action, example):
        if action not in ("check", "start", "stop"):
            raise ValueError("请选择检查、运行或停止官方演示。")
        if action != "stop" and (not isinstance(example, str) or example not in EXAMPLES):
            raise ValueError("请选择官方 MoveLine 或 ServoJ 演示。")
        with self.lock:
            self.refresh()
            if action != "stop" and self.process is not None:
                raise ValueError("官方演示正在运行。")
            try:
                if action == "stop":
                    self.stop()
                else:
                    self.log = None
                    self.status = {"phase": "ready", "example": example}
                    executable = self.check(example)
                    if action == "start":
                        self.start(executable)
            except (OSError, RuntimeError, HTTPException, subprocess.SubprocessError) as error:
                self.status.update(phase="fault", error=str(error))
            return self.snapshot()

    def start(self, executable):
        self.log = executable.parent.parent / f"{executable.stem}.log"
        with self.log.open("wb") as stream:
            self.process = subprocess.Popen(
                [str(executable)], cwd=executable.parent, stdin=subprocess.DEVNULL,
                stdout=stream, stderr=subprocess.STDOUT,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        self.status.update(phase="running")

    def stop(self):
        if self.process is None:
            return
        self.process.terminate()
        self.process.wait(timeout=1.)
        self.process = None
        name = self.simulator()
        if self.status["example"] == "moveline":
            self.rpc(f"{name}.MotionControl.stopLine", .08, .4)
        else:
            self.rpc(f"{name}.MotionControl.stopJoint", .8)
            self.rpc("RuntimeMachine.stop")
        deadline = monotonic() + 1.2
        while monotonic() < deadline:
            if (self.rpc(f"{name}.RobotState.isSteady") is True
                    and self.rpc(f"{name}.MotionControl.getExecId") == -1
                    and self.rpc("RuntimeMachine.getStatus") == "Stopped"):
                self.status = {"phase": "stopped", "example": self.status["example"]}
                return
            sleep(.05)
        raise RuntimeError("AuboSim 未确认停稳，请从仿真示教器结束演示。")

    def close(self):
        self.action("stop", None)
