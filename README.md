# AUBO i16 与 RealSense D405 实机监控

网页显示 AUBO 六轴关节角、基座坐标系下的 TCP 位置、机械臂模式、安全状态和标准数字输出 DO00。连接 RealSense D405 后，左侧同时显示 RGB、对齐深度图及 AprilTag 36h11 ID 0 的光轴深度。机械臂面板使用只读查询。

## Windows 网线直连

1. 用网线连接电脑的以太网口与 AUBO 控制柜的以太网口，确认控制柜已启动。
2. 在 Windows 的以太网适配器上配置静态 IPv4。若现场控制柜使用下面这组默认地址，电脑网口可按表配置。仅直连控制柜时，网关和 DNS 可留空。

   | 设备 | IPv4 地址 | 子网掩码 |
   | --- | --- | --- |
   | AUBO 控制柜 | `192.168.192.88` | `255.255.255.0` |
   | 电脑以太网口 | `192.168.192.55` | `255.255.255.0` |

3. 在 PowerShell 验证控制柜的 HTTP RPC 端口。看到 `TcpTestSucceeded : True` 表示 TCP 端口可达。

   ```powershell
   Test-NetConnection 192.168.192.88 -Port 9012
   ```

如果控制柜的 IP 或子网不同，按现场设置给电脑分配同网段、未占用的地址，并在下面的启动命令中替换两个 IP。机械臂名称默认是 `rob1`，可通过 `getRobotNames` 查询实际名称。

## 安装并打开监控页

在 PowerShell 中运行。示例使用 Python 3.12。

```powershell
git clone --branch software --single-branch https://github.com/yangyuntian853-droid/Drone-Grasping.git
cd Drone-Grasping
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-contrib-python
# 需要 D405 画面时安装相机 SDK 并通过 USB 连接相机
.\.venv\Scripts\python.exe -m pip install pyrealsense2==2.59.2.11152
.\.venv\Scripts\python.exe -m capture_sim.d405_viewer --robot-host 192.168.192.88 --robot-source-ip 192.168.192.55 --robot-name rob1
```

打开 [本机监控页](http://127.0.0.1:8766/)。HTML、CSS、JS 和数据接口由 Python 服务从同一个地址提供，因此应通过该地址打开网页。只读机械臂时可跳过相机 SDK 安装，D405 面板会报告相机不可用，机械臂线程仍会工作。相机接入后可在网页中独立停止或恢复预览。退出服务按 `Ctrl+C`。

`--robot-source-ip` 是电脑有线网口上已配置的 IPv4。省略参数时会使用项目默认值 `192.168.192.55`。如需让操作系统按路由选源地址，可将该参数写成 `--robot-source-ip=`。如遇本机端口占用，传入 `--port 8767` 并打开对应地址。

## 网页如何读取机械臂

浏览器调用本机的 **`GET /api/robot`**，Python 后台再通过有线网络查询控制柜。可在 PowerShell 直接查看完整快照。

```powershell
Invoke-RestMethod http://127.0.0.1:8766/api/robot | ConvertTo-Json
```

网页代码位于 [d405.js](capture_sim/web/d405.js)。在同一服务提供的网页里读取一次，可以这样写。

```javascript
async function readRobot() {
  const response = await fetch("/api/robot");
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const data = await response.json();
  if (data.phase !== "live") {
    throw new Error(data.error || `机械臂当前状态为 ${data.phase}`);
  }

  const [x, y, z] = data.tcp_mm;
  return { x, y, z, jointsDeg: data.joints_deg, do00: data.do00 };
}
```

| 返回字段 | 含义 |
| --- | --- |
| `phase` | `starting` 等待首帧，`live` 表示有新鲜快照，`offline` 表示读取失败或快照已过期 |
| `host` / `robot` / `model` | 控制柜地址、机械臂名称、型号 |
| `tcp_mm` | 当前 TCP 在机器人基座坐标系中的 `[X, Y, Z]`，单位 mm，包含控制柜当前配置的 TCP 偏移 |
| `joints_deg` | `[J1, J2, J3, J4, J5, J6]`，单位 ° |
| `mode` / `operation` / `safety` | 机械臂运行模式、操作模式、安全模式 |
| `steady` / `runtime` | 是否停稳、控制柜程序运行状态 |
| `do00` | 标准数字输出通道 0 的逻辑电平，`true` 为高电平。实际阀门或真空状态还需结合接线和传感器反馈 |
| `age_ms` / `error` | 在线时为快照年龄（ms），离线时为错误文本或 `null` |

只有 `phase === "live"` 时读取坐标和关节字段。离线状态也会返回 HTTP 200，因此前端需要检查 `phase`。采样逻辑在 [aubo_monitor.py](capture_sim/aubo_monitor.py)，正常时约每 400 ms 更新一次，超过 1.5 秒的快照会被视为过期。

## 直接调用 AUBO 控制柜

控制柜使用 **HTTP `POST http://192.168.192.88:9012/jsonrpc`**，请求头为 `Content-Type: application/json`。项目发送 JSON-RPC 2.0 请求，从响应的 `result` 读取数据，并检查 `id` 是否匹配以及是否存在 `error`。例如，读取 TCP 位姿的请求体如下。

```json
{"jsonrpc":"2.0","id":1,"method":"rob1.RobotState.getTcpPose","params":[]}
```

| JSON-RPC 方法 | 参数 | 返回内容 |
| --- | --- | --- |
| `getRobotNames` | `[]` | 控制柜上的机械臂名称 |
| `rob1.RobotState.getTcpPose` | `[]` | `[x, y, z, rx, ry, rz]`。前三项是基座坐标系下的 TCP 位置（m），后三项是 ZYX 欧拉角（rad）。网页只取前三项并乘以 1000 |
| `rob1.RobotState.getJointPositions` | `[]` | J1 至 J6 的当前关节角（rad），网页转换为 ° |
| `rob1.RobotConfig.getRobotType` | `[]` | 机械臂型号 |
| `rob1.RobotState.getRobotModeType` | `[]` | 机械臂运行模式 |
| `rob1.RobotManage.getOperationalMode` | `[]` | 操作模式 |
| `rob1.RobotState.getSafetyModeType` | `[]` | 安全模式 |
| `rob1.RobotState.isSteady` | `[]` | 是否停稳 |
| `RuntimeMachine.getStatus` | `[]` | 控制柜程序运行状态 |
| `rob1.IoControl.getStandardDigitalOutput` | `[0]` | 标准数字输出 DO00 的逻辑电平 |

在仓库根目录运行下面的 Python 示例可读取六维 TCP 位姿和关节角。它使用仓库自带的 [AuboRpc](capture_sim/aubo_rpc.py)，只需要 Python 标准库。

```python
from math import degrees

from capture_sim.aubo_rpc import AuboRpc

rpc = AuboRpc("192.168.192.88", source_ip="192.168.192.55")
robot = "rob1"
names = rpc("getRobotNames")
if robot not in names:
    raise RuntimeError(f"找不到 {robot}，控制柜报告的名称为 {names}")

x, y, z, rx, ry, rz = rpc(f"{robot}.RobotState.getTcpPose")
joints_rad = rpc(f"{robot}.RobotState.getJointPositions")
do00 = rpc(f"{robot}.IoControl.getStandardDigitalOutput", 0)

print("TCP XYZ (mm)", [1000 * value for value in (x, y, z)])
print("TCP 姿态 (rad)", [rx, ry, rz])
print("J1–J6 (°)", [degrees(value) for value in joints_rad])
print("DO00", do00)
```

如果网页显示机械臂离线，先检查网线、控制柜地址、电脑有线网口地址和 `9012` 端口，再查看 `/api/robot` 返回的 `error`。如果错误提示机械臂名称找不到，查询 `getRobotNames` 后用实际名称重新启动。

AUBO 官方文档可查阅 [JSON-RPC 协议](https://developer.aubo-robotics.cn/guide_lua/5_JSON_Remote_Procedure_Call%28JSON-RPC%29.html)、[RobotState 状态查询](https://docs.aubo-robotics.cn/arcs_api/zh/group__RobotState.html) 和 [IoControl 数字输出](https://docs.aubo-robotics.cn/arcs_api/en/group__IoControl.html)。
