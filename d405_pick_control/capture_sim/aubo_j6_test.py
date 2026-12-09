"""Preview or execute one slow joint move on the bench AUBO i16H."""

import argparse
from http.client import HTTPException
import math
import sys
import time

from .aubo_rpc import AuboRpc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument(
        "--degrees", type=float, default=1.0,
        help="Forward J6 rotation in degrees (over 0 and up to 5; default: 1).",
    )
    motion.add_argument(
        "--wrist", action="store_true",
        help="Preview J4 +20 deg, J5 -20 deg and J6 +30 deg as one move.",
    )
    parser.add_argument(
        "--execute", action="store_true",
        help="Send one motion command after the onsite operator has cleared the path.",
    )
    args = parser.parse_args()
    if not 0 < args.degrees <= 5:
        parser.error("--degrees must be over 0 and at most 5")

    try:
        offsets = {4: 20.0, 5: -20.0, 6: 30.0} if args.wrist else {6: args.degrees}
        run_test(offsets, args.execute)
    except (HTTPException, OSError, ValueError, RuntimeError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


def run_test(offsets, execute):
    rpc = AuboRpc("192.168.192.88")

    names = rpc("getRobotNames")
    if names != ["rob1"] or rpc("rob1.RobotConfig.getRobotType") != "aubo_i16H":
        raise RuntimeError("Expected one aubo_i16H named rob1.")

    required_state = {
        "rob1.RobotManage.isSimulationEnabled": False,
        "rob1.RobotManage.getOperationalMode": "Manual",
        "rob1.RobotState.getRobotModeType": "Running",
        "rob1.RobotState.getSafetyModeType": "Normal",
        "rob1.RobotState.isWithinSafetyLimits": True,
        "rob1.RobotState.isCollisionOccurred": False,
        "RuntimeMachine.getStatus": "Stopped",
        "rob1.MotionControl.getQueueSize": 0,
        "rob1.MotionControl.getExecId": -1,
        "rob1.RobotState.isSteady": True,
    }
    for method, expected in required_state.items():
        actual = rpc(method)
        if type(actual) is not type(expected) or actual != expected:
            raise RuntimeError(f"{method}: expected {expected!r}, got {actual!r}")

    wrist_move = len(offsets) > 1
    limit_prefix = "getLimitJoint" if wrist_move else "getJoint"
    minimum = joint_vector(rpc(f"rob1.RobotConfig.{limit_prefix}MinPositions"))
    maximum = joint_vector(rpc(f"rob1.RobotConfig.{limit_prefix}MaxPositions"))
    start = joint_vector(rpc("rob1.RobotState.getJointPositions"))
    target = start.copy()
    for joint, degrees in offsets.items():
        target[joint - 1] += math.radians(degrees)
    if not all(low < angle < high for low, angle, high in zip(minimum, target, maximum)):
        raise RuntimeError("The target is outside the reported joint limits.")
    if wrist_move:
        result = rpc("rob1.RobotAlgorithm.validatePath1", 0, start, 0.0, target, 0.0, 0.005, True)
        if type(result) is not int or result != 0:
            raise RuntimeError(f"Controller path validation returned {result!r}.")
        print("Controller path validation passed.")
    for joint in offsets:
        before, after = math.degrees(start[joint - 1]), math.degrees(target[joint - 1])
        print(f"J{joint} {before:.3f} -> {after:.3f} deg", flush=True)
    if not execute:
        print("Preview only.")
        return

    speed = 0.02
    try:
        result = rpc("rob1.MotionControl.moveJoint", target, 0.05, speed, 0.0, 0.0)
    except (HTTPException, OSError, ValueError, RuntimeError) as error:
        raise RuntimeError(f"Motion acceptance could not be confirmed: {error}") from error
    if type(result) is not int or result != 0:
        raise RuntimeError(f"moveJoint returned {result!r}.")

    travel_time = math.radians(max(abs(degrees) for degrees in offsets.values())) / speed
    deadline = time.monotonic() + max(12, 1.5 * travel_time + 3)
    while time.monotonic() < deadline:
        actual = joint_vector(rpc("rob1.RobotState.getJointPositions"))
        within_tolerance = max(abs(a - q) for a, q in zip(actual, target)) <= math.radians(0.1)
        if within_tolerance and rpc("rob1.RobotState.isSteady") is True:
            changes = [round(math.degrees(a - q), 3) for a, q in zip(actual, start)]
            print(f"Motion completed. Measured J1-J6 change (deg): {changes}")
            return
        time.sleep(0.1)
    raise RuntimeError("Controller accepted the move, but completion was not verified.")


def joint_vector(values):
    if (not isinstance(values, list) or len(values) != 6
            or not all(type(value) in (float, int) and math.isfinite(value) for value in values)):
        raise RuntimeError("Expected six finite joint values from the controller.")
    return values


if __name__ == "__main__":
    sys.exit(main())
