# D405 实机视觉抓取控制

这里归档了 AUBO i16 与腕部 D405 联调时使用的 Python 控制代码。完整、可启动的实时监控和模式切换界面见 [`software` 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。

| 文件 | 用途 |
| --- | --- |
| `capture_sim/pick_control.py` | 静抓静的中继观察、预对位、精抓、双路吸盘和带载回位，及静抓动的 ServoJ 执行 |
| `capture_sim/github_follow.py`、`capture_sim/moving_board.py` | GitHub 粗细跟随逻辑及移动板位姿和板速估计 |
| `capture_sim/aubo_feedback.py`、`aubo_sdk.py`、`aubo_rpc.py`、`aubo_io.py` | 独立反馈采样、SDK/RPC 接口及 DO00/DO01 读回 |
| `capture_sim/aubo_j6_test.py` | 实机腕部单次运动诊断，默认预检 |
| `capture_sim/d405.py`、`pick_vision.py`、`aubo_calibration.py` | 控制测试所需的相机、位姿和标定依赖 |

## 连续滚动区域 MPC

连续滚动区域 MPC（`mpc_rolling`）只跟随移动板，目标间隙 80 mm，低于 55 mm 中断。程序不会进入吸取流程、写入 IO 或自动回位。既有固定板、移动板抓取是独立模式，可操作真实电磁阀。

- 使用 200 mm 方板和居中 60 mm 黑框的 AprilTag 36h11 ID 0。板面 40 × 40 mm 区域和 ±12° 板内转角容差用于减少追逐中心点造成的抖动。
- 每 60 ms 规划一次，每 30 ms 发送一个平滑插值点。根据视觉拟合、延迟和关节余量调速，保留关节跳变、加速度、加加速度、反馈过期和图像 160 ms 时限保护。
- 对新观测、估计和预测检查局部 45 mm / 14° 边界。仅在观测可信且机械臂跟上时更新参考。法兰相对本轮起点始终限制在 240 mm / 25°。边界余量不能代表无碰撞行程。

[目标预测](capture_sim/adaptive_mpc.py)按平移和转动分别估计置信度。[区域投影](capture_sim/zone_mpc.py)生成悬停参考，[动态限速](capture_sim/dynamic_mpc.py)给出速度预算，[关节优化器](capture_sim/hover_mpc.py)约束滚动时域内的轨迹。执行端用独立反馈复核每个发送点，超时停止，不补发。每轮最多 38 秒。

可在该目录运行 `python -m pytest -q tests/test_dynamic_mpc.py tests/test_zone_mpc.py tests/test_mpc_frame_age.py`，检查预检隔离、丢帧、边界和不写 IO。

## 原有移动板入口

- `intercept` 负责预测拦截和实时跟随。只检查通往悬停点的首段路线，启动时重新采样。保持约 80 mm 法向间隙，低于 55 mm 中断，单轮最多 38 秒。禁止写入 IO，结束后不自动回位。
- `moving` 负责移动板抓取。根据起点选择预对位或精跟随，复核低速吸取条件后可开启 DO00、DO01。仅跟随测试请使用 `intercept`。

[控制实现](capture_sim/pick_control.py)每 60 ms 检查并发送关节参考。仅跟随阶段在有效画面、间隙和关节余量允许时，平移前看量逐步增加最多 25%，含前馈总量最多 10 mm。撤销增量时丢弃旧目标。单轴逆解变化上限为 0.045 rad，设定点加速度上限为 0.65 rad/s²，加加速度上限为 11 rad/s³。

[离线测试](tests/test_pick_control.py)覆盖 J4 换向、关节限幅、丢帧、缩步、预对位与跟随误差。实际运行前仍需核对设备、现场净空及急停条件。

## 离线验证

在本目录从 Python 3.12 环境运行离线回归。测试使用模拟控制柜反馈。

```powershell
python -m pip install -r requirements.txt pytest==9.2.0
python -m pytest -q
```

实机标定和监控页启动方式见 [软件分支文档](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。早期 C++ 原型及仿真演示已清理，清理前版本可从 Git 历史提交 `78ae868` 查阅。
