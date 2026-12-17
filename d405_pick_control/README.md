# D405 实机视觉抓取控制

这里归档了 AUBO i16 与腕部 D405 联调时使用的 Python 控制代码。完整、可启动的实时监控和模式切换界面见 [`software` 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。

| 文件 | 用途 |
| --- | --- |
| `capture_sim/pick_control.py` | 静抓静的中继观察、预对位、精抓、双路吸盘和带载回位，及静抓动的 ServoJ 执行 |
| `capture_sim/github_follow.py`、`capture_sim/moving_board.py` | GitHub 粗细跟随逻辑及移动板位姿和板速估计 |
| `capture_sim/aubo_feedback.py`、`aubo_sdk.py`、`aubo_rpc.py`、`aubo_io.py` | 独立反馈采样、SDK/RPC 接口及 DO00/DO01 读回 |
| `capture_sim/aubo_demo.py`、`tools/aubo-official-demos/` | AuboSim 原版 MoveLine 与 ServoJ 示例封装和构建 |
| `capture_sim/aubo_j6_test.py` | 实机腕部单次运动诊断，默认预检 |
| `capture_sim/d405.py`、`pick_vision.py`、`aubo_calibration.py` | 控制测试所需的相机、位姿和标定依赖 |

## 静抓动的两个入口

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

实机标定和监控页启动方式见 [软件分支文档](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。原 C++ 实机工程在 [aubo_real_control](../aubo_real_control/README.md)。
