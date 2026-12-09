# AUBO i16 与 RealSense D405 实机监控

网页显示 AUBO 六轴关节角、基座坐标系下的 TCP 位置、机械臂模式、安全状态和 DO00、DO01。连接 RealSense D405 后，页面同时显示 RGB、对齐深度图和 AprilTag 36h11 ID 0 的光轴深度。下方提供路径检查、预对位、抓取及 AuboSim 演示入口。

## 2026-12-09 更新监控页面与后端

- 替换 [监控页面](capture_sim/web/d405.html)和 [本地监控服务](capture_sim/d405_viewer.py)。机械臂面板新增 DO01 读回，控制区新增四种模式切换、预对位路线检查和悬停对照测试。
- 新增[抓取控制后端](capture_sim/pick_control.py)及相机、标定和控制柜反馈依赖。固定板模式支持中继观察与停稳复拍，移动板模式支持连续修正。
- 新增[依赖清单](requirements.txt)、[离线测试](tests/)与 [AuboSim 官方演示构建入口](tools/aubo-official-demos/CMakeLists.txt)。独立拉取本分支后，按[安装说明](#安装并打开监控页)运行。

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
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
# 需要 D405 画面时安装相机 SDK 并通过 USB 连接相机
.\.venv\Scripts\python.exe -m pip install pyrealsense2==2.59.2.11152
.\.venv\Scripts\python.exe -m capture_sim.d405_viewer --robot-host 192.168.192.88 --robot-source-ip 192.168.192.55 --robot-name rob1
```

打开 [本机监控页](http://127.0.0.1:8766/)。HTML、CSS、JS 和数据接口由 Python 服务从同一个地址提供，因此应通过该地址打开网页。只读机械臂时可跳过相机 SDK 安装，D405 面板会报告相机不可用，机械臂线程仍会工作。相机接入后可在网页中独立停止或恢复预览。退出服务按 `Ctrl+C`。

`--robot-source-ip` 是电脑有线网口上已配置的 IPv4。省略参数时会使用项目默认值 `192.168.192.55`。如需让操作系统按路由选源地址，可将该参数写成 `--robot-source-ip=`。如遇本机端口占用，传入 `--port 8767` 并打开对应地址。

## 网页控制模式

| 模式 | 执行方式 |
| --- | --- |
| GitHub 跟随抓取 · 固定板 | MoveLine 预对位、ServoJ 跟随到悬停点，停稳复拍后用 MoveLine 完成末段 |
| 官方流程抓取 · MoveLine | 由控制柜分段执行 MoveLine，悬停停稳后复核标签 |
| 静抓动 · 移动板 ServoJ | 根据新画面和法兰反馈估计板速，连续修正接近位姿 |
| 官方原版演示 · AuboSim | 执行本机 SDK 的原版 MoveLine 或 ServoJ 示例 |

静抓静时将 ID 0 固定在工件上，保持四角入画且中心深度有效。点击「检查预对位」只检查路线。若标签较远，网页会给出经过控制柜检查的中继观察位。点击「移到中继点」只执行当前线段，停稳复拍后显示下一段的检查结果。点击「移动到预对位」会到精抓起点并停住。这两个移动按钮执行前都要求控制柜停稳、运动队列为空、手动模式且两路阀为 OFF。

点击「开始抓取」执行完整流程。静抓静可先走一段中继，到中继点复拍后再进入精抓范围。满足吸取位姿检查后程序开启 DO00、DO01，静抓静再沿已检查的路线返回本轮起点，回位时保持两路开启。输出读回表示阀控信号，工件是否吸牢需要现场确认。移动板模式在抓取位停住。

悬停对照测试可在同一预检路线上对比 MoveLine 和 GitHub 跟随，到悬停点后停住且两路保持关闭。

## 相机和实机标定

释放网页相机预览后，从仓库根目录运行以下命令。将 60 改为实测黑框边长，单位 mm。手眼采样时保持板固定，用示教器改变机械臂的观察位置和姿态，每次停稳后采一组。另留几组姿态使用 `--holdout` 采集。

```powershell
.\.venv\Scripts\python.exe -m capture_sim.d405 marker
.\.venv\Scripts\python.exe -m capture_sim.d405 probe
.\.venv\Scripts\python.exe -m capture_sim.aubo_calibration capture --tag-mm 60
.\.venv\Scripts\python.exe -m capture_sim.aubo_calibration capture --tag-mm 60 --holdout
.\.venv\Scripts\python.exe -m capture_sim.aubo_calibration solve
```

抓取默认从 `outputs/d405/handeye/` 读取本机的 `calibration.json`、`pickup-in-tag-frame.json` 与匹配的 RGB-D 抓取参考图。已有标定可通过 `--calibration` 指定目录。抓取参考需对应当前相机、控制柜、标签尺寸及吸盘安装关系。实机标定和抓取参考文件保存在现场电脑。

## 官方原版演示

设置 `AUBO_SDK_DIR` 为本机 SDK 根目录，再从 Visual Studio Developer PowerShell 构建。

```powershell
cmake -S tools/aubo-official-demos -B outputs/official-demos -A x64 "-DAUBO_SDK_DIR=$env:AUBO_SDK_DIR"
cmake --build outputs/official-demos --config Release
```

本机启动 AuboSim 后，选择「官方原版演示 · AuboSim」，使用网页的检查、运行和停止按钮。默认从 `outputs/official-demos/bin` 加载已构建示例，可用 `--official-demo-dir` 指定其他目录。

归档入口见 [机械臂控制](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/aubo_control/d405_pick_control) 和 [D405 实机视觉](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/vision/d405_hardware_vision)。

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
  return { x, y, z, jointsDeg: data.joints_deg, do00: data.do00, do01: data.do01 };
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
| `do00` / `do01` | 标准数字输出通道 0 和 1 的逻辑电平，`true` 为高电平。实际阀门或真空状态还需结合接线和传感器反馈 |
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
| `rob1.IoControl.getStandardDigitalOutputs` | `[]` | 标准数字输出位图，最低两位为 DO00 和 DO01 |

在仓库根目录运行下面的 Python 示例可读取六维 TCP 位姿和关节角。它使用仓库自带的 [AuboRpc](capture_sim/aubo_rpc.py)，只需要 Python 标准库。

```python
from math import degrees

from capture_sim.aubo_io import suction_output_states
from capture_sim.aubo_rpc import AuboRpc

rpc = AuboRpc("192.168.192.88", source_ip="192.168.192.55")
robot = "rob1"
names = rpc("getRobotNames")
if robot not in names:
    raise RuntimeError(f"找不到 {robot}，控制柜报告的名称为 {names}")

x, y, z, rx, ry, rz = rpc(f"{robot}.RobotState.getTcpPose")
joints_rad = rpc(f"{robot}.RobotState.getJointPositions")
outputs = suction_output_states(rpc(f"{robot}.IoControl.getStandardDigitalOutputs"))

print("TCP XYZ (mm)", [1000 * value for value in (x, y, z)])
print("TCP 姿态 (rad)", [rx, ry, rz])
print("J1–J6 (°)", [degrees(value) for value in joints_rad])
print("DO00 / DO01", outputs)
```

如果网页显示机械臂离线，先检查网线、控制柜地址、电脑有线网口地址和 `9012` 端口，再查看 `/api/robot` 返回的 `error`。如果错误提示机械臂名称找不到，查询 `getRobotNames` 后用实际名称重新启动。

AUBO 官方文档可查阅 [JSON-RPC 协议](https://developer.aubo-robotics.cn/guide_lua/5_JSON_Remote_Procedure_Call%28JSON-RPC%29.html)、[RobotState 状态查询](https://docs.aubo-robotics.cn/arcs_api/zh/group__RobotState.html) 和 [IoControl 数字输出](https://docs.aubo-robotics.cn/arcs_api/en/group__IoControl.html)。
