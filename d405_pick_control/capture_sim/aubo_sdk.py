"""Motion calls from the desktop AUBO SDK Windows C interface."""

import ctypes
import os
from pathlib import Path


_POINTER = ctypes.c_void_p
_INT = ctypes.c_int
_DOUBLE = ctypes.c_double
_VECTOR = ctypes.POINTER(_DOUBLE)
_BOOL = ctypes.c_uint8

_MOTION_CALLS = {
    "moveLine": (_INT, (_VECTOR, _DOUBLE, _DOUBLE, _DOUBLE, _DOUBLE)),
    "stopLine": (_INT, (_DOUBLE, _DOUBLE)),
    "servoJoint": (_INT, (_VECTOR, _DOUBLE, _DOUBLE, _DOUBLE, _DOUBLE, _DOUBLE)),
    "stopJoint": (_INT, (_DOUBLE,)),
    "getServoModeSelect": (_INT, ()),
    "setServoModeSelect": (_INT, (_INT,)),
    "isServoModeEnabled": (_BOOL, ()),
    "setServoMode": (_INT, (_BOOL,)),
}


def _sdk_library():
    configured = os.environ.get("AUBO_SDK_DIR")
    if configured:
        roots = (Path(configured),)
    else:
        desktop = Path.home() / "Desktop"
        name = "aubo_sdk-0.27.1-rc.4-Windows_AMD64+b46f170"
        outer = desktop / name
        roots = (outer, outer / name)
    for root in roots:
        library = root / "lib" / "aubo_sdk.dll"
        if library.is_file():
            return library.resolve()
    raise RuntimeError("找不到 AUBO SDK 的 lib/aubo_sdk.dll，请设置 AUBO_SDK_DIR。")


class AuboSdkMotion:
    """Own one official SDK RPC connection for one motion session."""

    methods = frozenset(_MOTION_CALLS)
    runtime_methods = frozenset(("start", "stop"))

    @classmethod
    def configured(cls, host, robot):
        user, password = os.environ.get("AUBO_USER"), os.environ.get("AUBO_PASSWORD")
        if not user and not password:
            return None
        if not user or not password:
            raise RuntimeError("请同时配置 AUBO_USER 和 AUBO_PASSWORD。")
        return cls(_sdk_library(), host, robot, user, password)

    def __init__(self, library, host, robot, user, password):
        with os.add_dll_directory(str(library.parent)):
            self.library = ctypes.CDLL(str(library))
        self.client = None
        self.logged_in = False
        self.destroy = self.bind("rpc_destroy_client", None, _POINTER)
        self.disconnect = self.bind("rpc_disconnect", _INT, _POINTER)
        self.logout = self.bind("rpc_logout", _INT, _POINTER)
        create = self.bind("rpc_create_client", _POINTER, _INT)
        self.client = create(0)
        if not self.client:
            raise RuntimeError("AUBO SDK 无法创建 RPC 客户端。")
        self.connected = False
        try:
            exception_free = self.bind("rpc_set_exception_free", _INT, _POINTER, ctypes.c_bool)
            self._set_timeout = self.bind("rpc_setRequestTimeout", _INT, _POINTER, _INT)
            connect = self.bind("rpc_connect", _INT, _POINTER, ctypes.c_char_p, _INT)
            login = self.bind("rpc_login", _INT, _POINTER, ctypes.c_char_p, ctypes.c_char_p)
            has_login = self.bind("rpc_hasLogined", ctypes.c_bool, _POINTER)
            self.check("设置错误处理", exception_free(self.client, True))
            self.check("设置连接超时", self._set_timeout(self.client, 1000))
            self.check("连接", connect(self.client, host.encode(), 30004))
            self.connected = True
            self.check("登录", login(self.client, user.encode(), password.encode()))
            self.logged_in = has_login(self.client)
            if not self.logged_in:
                raise RuntimeError("AUBO SDK 登录未确认。")
            get_robot = self.bind("rpc_getRobotInterface", _POINTER, _POINTER, ctypes.c_char_p)
            get_motion = self.bind("robot_getMotionControl", _POINTER, _POINTER)
            get_runtime = self.bind("rpc_getRuntimeMachine", _POINTER, _POINTER)
            interface = get_robot(self.client, robot.encode())
            self.motion = get_motion(interface) if interface else None
            self.runtime = get_runtime(self.client)
            if not self.motion or not self.runtime:
                raise RuntimeError("AUBO SDK 未取得指定机械臂的运动或运行时接口。")
            self.calls = {name: self.bind(name, result, _POINTER, *args)
                          for name, (result, args) in _MOTION_CALLS.items()}
            self.runtime_calls = {name: self.bind(name, _INT, _POINTER) for name in self.runtime_methods}
            self.set_timeout_ms(140)
        except BaseException:
            self.close()
            raise

    def set_timeout_ms(self, milliseconds):
        self.check("设置请求超时", self._set_timeout(self.client, milliseconds))

    def bind(self, name, result, *args):
        function = getattr(self.library, name)
        function.restype = result
        function.argtypes = args
        return function

    @staticmethod
    def check(action, code):
        if code != 0:
            raise RuntimeError(f"AUBO SDK {action}失败，返回 {code}。")

    def call(self, name, *args):
        call = self.calls[name]
        if name in ("moveLine", "servoJoint"):
            vector, *scalars = args
            return call(self.motion, (_DOUBLE * 6)(*vector), *scalars)
        result = call(self.motion, *args)
        return bool(result) if name == "isServoModeEnabled" else result

    def call_runtime(self, name):
        return self.runtime_calls[name](self.runtime)

    def close(self):
        client, self.client = self.client, None
        if client is None:
            return
        try:
            if self.logged_in:
                self.logout(client)
        finally:
            try:
                if self.connected:
                    self.disconnect(client)
            finally:
                self.destroy(client)
