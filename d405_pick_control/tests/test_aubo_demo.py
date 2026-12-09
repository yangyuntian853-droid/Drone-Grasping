from contextlib import nullcontext

from capture_sim import aubo_demo


def simulator_rpc(calls, *, simulated):
    def rpc(method, *args):
        calls.append((method, args))
        return {
            "getRobotNames": ["rob1"],
            "rob1.RobotManage.isSimulationEnabled": simulated,
            "rob1.RobotState.getRobotModeType": "Running",
            "rob1.RobotState.getSafetyModeType": "Normal",
            "rob1.RobotState.isSteady": True,
            "RuntimeMachine.getStatus": "Stopped",
            "rob1.MotionControl.stopJoint": 0,
            "RuntimeMachine.stop": 0,
            "rob1.MotionControl.getExecId": -1,
        }[method]

    return rpc


def test_official_demo_will_not_start_on_a_physical_controller(tmp_path, monkeypatch):
    (tmp_path / "example_movel_i5.exe").touch()
    calls = []
    launches = []
    monkeypatch.setattr(aubo_demo.subprocess, "Popen", lambda *args, **kwargs: launches.append(args))
    session = aubo_demo.DemoSession(tmp_path, simulator_rpc(calls, simulated=False))
    status = session.action("start", "moveline")
    assert status["phase"] == "fault" and "未报告仿真模式" in status["error"]
    assert not launches
    assert calls == [("getRobotNames", ()), ("rob1.RobotManage.isSimulationEnabled", ())]


def test_official_servoj_runs_original_binary_and_stops_simulator(tmp_path, monkeypatch):
    directory = tmp_path / "bin"
    directory.mkdir()
    example = directory / "example_servoj.exe"
    example.touch()
    trajectories = tmp_path / "trajs"
    trajectories.mkdir()
    (trajectories / "record6.offt").touch()
    calls, connections, launches = [], [], []

    class Process:
        def poll(self):
            return None

        def terminate(self):
            calls.append(("terminate", ()))

        def wait(self, timeout):
            return 0

    def launch(args, *, cwd, **kwargs):
        launches.append((args, cwd))
        return Process()

    def connect(address, *, timeout):
        connections.append(address)
        return nullcontext()

    monkeypatch.setattr(aubo_demo.subprocess, "Popen", launch)
    monkeypatch.setattr(aubo_demo.socket, "create_connection", connect)
    session = aubo_demo.DemoSession(directory, simulator_rpc(calls, simulated=True))
    assert session.action("check", "servoj")["phase"] == "ready"
    assert not launches
    assert session.action("start", "servoj")["active"]
    assert launches == [([str(example)], directory)]
    assert {port for host, port in connections if host == "127.0.0.1"} == {30004, 30010, 30002}
    assert session.action("stop", None)["phase"] == "stopped"
    assert ("rob1.MotionControl.stopJoint", (.8,)) in calls
    assert ("RuntimeMachine.stop", ()) in calls
