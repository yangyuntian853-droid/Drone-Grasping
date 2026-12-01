"""AUBO SDK 0.17.1: inspect stop state; explicitly reset ProtectiveStop only.

Never powers on, releases brakes, resumes programs, or changes safety IO.
"""
import argparse
import getpass
import sys
import time


def inspect(robot):
    state = robot.getRobotState()
    safety = state.getSafetyModeType().name
    mode = state.getRobotModeType().name
    print(f"安全状态: {safety}; 机械臂状态: {mode}")
    return safety, mode


def main():
    parser = argparse.ArgumentParser(description="AUBO 停机诊断 / 保护停机复位（不会上电）")
    parser.add_argument("--ip", required=True, help="控制柜 IP")
    parser.add_argument("--port", type=int, default=30004)
    parser.add_argument("--user", default="aubo")
    parser.add_argument("--robot", help="多机械臂时必须指定名称")
    parser.add_argument("--reset-protective-stop", action="store_true")
    args = parser.parse_args()
    try:
        import pyaubo_sdk
    except ImportError as exc:
        print(f"无法加载 pyaubo_sdk: {exc}\n请安装与控制器及 Python 版本匹配的厂家 Python SDK。", file=sys.stderr)
        return 1
    client = pyaubo_sdk.RpcClient()
    try:
        client.connect(args.ip, args.port)
        if not client.hasConnected():
            raise RuntimeError("连接失败，请检查控制柜供电、IP 和端口。")
        client.login(args.user, getpass.getpass("SDK 登录密码: "))
        if not client.hasLogined():
            raise RuntimeError("登录失败。")
        names = client.getRobotNames()
        print(f"控制器机械臂列表: {names}")
        if not names:
            raise RuntimeError("控制器未返回机械臂。")
        if args.robot:
            if args.robot not in names:
                raise RuntimeError("指定的机械臂名称不存在。")
            name = args.robot
        elif len(names) == 1:
            name = names[0]
        else:
            raise RuntimeError("存在多个机械臂，请用 --robot 指定。")
        robot = client.getRobotInterface(name)
        safety, mode = inspect(robot)
        guidance = {
            "RobotEmergencyStop": "检查并现场释放示教器/控制柜急停按钮，再按厂家流程复位。",
            "SystemEmergencyStop": "检查外部急停回路和安全设备，现场恢复后按厂家流程复位。",
            "SafeguardStop": "检查安全门、光栅及防护复位输入。",
            "Fault": "保留示教器报警码，排查硬件或系统故障。",
            "Violation": "检查安全限制及报警原因，按厂家恢复流程处理。",
            "Recovery": "按示教器恢复流程处理安全限位。",
            "Undefined": "安全状态未确定，停止操作并检查控制器。",
        }
        if safety in guidance:
            print(guidance[safety])
            return 2
        if not args.reset_protective_stop:
            print("仅诊断，未发送复位命令。")
            if safety == "ProtectiveStop":
                print("排除碰撞/超限等原因后，可加 --reset-protective-stop 进行单次复位。")
            return 0
        if safety != "ProtectiveStop":
            print("当前不是 ProtectiveStop，未发送复位命令。")
            return 0 if safety == "Normal" else 2
        print("确认碰撞/超限原因已排除，人员离开危险区域，原有运动程序已停止。")
        if input("现场确认后输入 RESET（其他输入取消）: ").strip() != "RESET":
            print("已取消。")
            return 2
        if inspect(robot)[0] != "ProtectiveStop":
            raise RuntimeError("状态已变化，取消复位，请重新诊断。")
        result = robot.getRobotManage().setUnlockProtectiveStop()
        print(f"setUnlockProtectiveStop 返回值: {result}")
        if result != 0:
            raise RuntimeError("复位请求失败，不自动重试；请查看示教器报警。")
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            safety, mode = inspect(robot)
            if safety == "Normal":
                print("保护停机已解除。未发送上电、松闸或程序恢复命令。")
                return 0
            if safety != "ProtectiveStop":
                raise RuntimeError("安全状态发生变化，停止等待；请查看示教器。")
            time.sleep(0.5)
        raise RuntimeError("复位后 10 秒内未恢复 Normal，请查看示教器；不自动重试。")
    finally:
        # Disconnect RPC only; this is not a robot stop or power-off command.
        try:
            if client.hasLogined():
                client.logout()
        finally:
            if client.hasConnected():
                client.disconnect()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print(f"已停止: {exc}", file=sys.stderr)
        sys.exit(1)
