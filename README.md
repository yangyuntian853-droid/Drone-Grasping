# 摆动配重视觉预测与拦截实验室

当前交付是可在 Mac 上运行的研究原型：MuJoCo 配重动力学、通用三关节平面机械臂、合成相机图像检测、延迟补偿、运动预测、候选接触时刻选择，以及浏览器可视化。对应项目的悬挂配重台架阶段。

## 直接启动

首次下载后，请先按下方“环境重建”创建 `.venv` 并安装依赖。完成后可在 macOS Finder 中双击：

- `启动实验.command`：启动本地服务并打开 http://127.0.0.1:8765 。点击「开始」运行；修改参数后点击「应用并重置」。
- `启动三维仿真.command`：打开 MuJoCo 原生三维窗口，运行 30 秒仿真并保存日志。

浏览器面板默认显示与当前实验同步的三维视图，可切换 X–Z 二维投影。拖动旋转、滚轮缩放、右键平移，点击“复位视角”恢复观察位置。网页三维视图与曲线共用同一次实验，开始、暂停和重置同步生效。原生 MuJoCo 窗口仍可作为单独实验启动。停止网页服务可在启动它的终端按 Ctrl+C。若已有服务运行，直接打开上述地址，避免重复占用端口。

## 环境重建

需要 Python 3.11 或以上；本机虚拟环境使用 Python 3.12.14。`.venv` 不可直接复制到其他电脑。

```bash
# 先进入下载后的项目目录，再执行以下命令
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-lock.txt
chmod +x ./*.command
.venv/bin/python -m capture_sim serve --open-browser
```

`requirements-lock.txt` 固定本次测试的依赖版本；包含 pytest。新平台若某个锁定版本没有 wheel，需重新选择兼容依赖并执行测试。项目声明在 `pyproject.toml`；也可使用 `pip install -e '.[test]'` 安装。

## 项目目录

```text
capture_sim/             仿真、视觉、状态估计、控制与网页面板
tests/                   核心算法与腕部相机回归测试
benchmarks/              可复现对照实验脚本
benchmarks/legacy/       对照实验使用的历史算法快照
pyproject.toml          项目依赖与命令行入口
requirements-lock.txt   已验证环境的依赖版本
启动*.command            macOS 启动入口
outputs/                运行时生成的轨迹、图像和统计
```

代码上传包含源码、测试、实验脚本和启动说明。虚拟环境、缓存、生成的实验输出与独立 Word 文档保留在本机。文中 `outputs/` 下的结果路径可通过对应实验命令重新生成。

上传前回归验证通过 23 项测试，执行命令为 `.venv/bin/python -m pytest -q`。

## 常用命令

```bash
# 自动测试
.venv/bin/python -m pytest -q

# 完整图像链路，无窗口运行，保存结果
.venv/bin/python -m capture_sim run --observation image --output outputs/demo

# 只验证估计与控制，不经过图像检测
.venv/bin/python -m capture_sim run --observation position --output outputs/position

# 三种闭环方法 × 三个随机种子；真实接触会使目标轨迹分化
MPLCONFIGDIR=/tmp/capture-lab-mpl .venv/bin/python -m capture_sim benchmark --seeds 3 --output outputs/comparison

# macOS 原生三维交互查看器，必须使用 mjpython
.venv/bin/mjpython -m capture_sim viewer --duration 30 --output outputs/viewer

# 三维截图；需要有可访问的 macOS 图形会话
.venv/bin/python -m capture_sim render --duration 3 --output outputs/preview
```

面板可以设置摆长、摆幅、噪声尺度、观测延迟、随机丢帧、连续遮挡、算法、观测模式和随机种子。其他参数在 `capture_sim/config.py`；也可直接使用 `Simulation(Config(...))` 编写实验。

## 算法与数据流

1. **独立物理真值**：MuJoCo 计算重力及刚体接触下的摆动，包含杆与配重自身惯量；估计器采用近似点质量单摆模型，二者并非同一个积分器。悬点固定，运动限定在 X–Z 平面。
2. **图像观测**：已知标定的合成针孔相机渲染 18 cm AprilTag 图案，OpenCV ArUco 检测器使用 `DICT_APRILTAG_36h11` 字典，再通过 PnP 估计标记中心三维位置。相机外参把位置变换到基座坐标系。这里不是 AprilTag 3 原生检测实现。
3. **噪声与延迟**：图像模式将米尺度噪声换算成像素角点扰动；这不等同于真实传感器噪声。坐标模式直接叠加独立高斯位置噪声。图像采集时间和到达时间分别记录，按采集时刻滤波，向当前/未来时刻传播。
4. **三种方法**：`reactive` 保持最近观测位置；`cv` 为二维位置速度 KF；`ekf` 为摆角/角速度 EKF，使用非线性单摆模型、观测创新门控和位置协方差传播。长期观测失效或接触冲击后从视觉重新初始化，连续获得 4 帧后再规划。预测函数不修改历史后验。
5. **窗口选择**：对未来 120–700 ms 的候选时刻检查 IK、关节范围、必要运动学条件和两倍预测标准差；在可行候选中按时间、目标速度与不确定性评分。没有窗口时跟踪预备点；观测过期时减速保持命令。候选筛选不构成完整可达轨迹或碰撞证明。
6. **机械臂控制**：平面二连杆加腕关节，关节位置伺服；命令速度、加速度受限。实际关节响应由 MuJoCo 计算，电机力矩也受限。吸盘杯口距腕部 60 mm；控制目标为配重底面外侧 4 mm，而不是配重中心。机械臂所在平面向前错开 150 mm，通过刚性支架把吸盘接到配重所在平面；碰撞保持开启。每个控制步执行 10 个物理子步，并记录每个子步的穿透深度。姿态跟随使用已知平面摆动约束，未实现任意六自由度姿态滤波。
7. **接触条件评估**：独立真值检查杯口与配重底面距离 <35 mm、法向间隙在 −2 至 6 mm、数值穿透不超过 2 mm、相对速度 <0.30 m/s、平面姿态差 <12°，连续维持 100 ms，且观测新鲜、窗口可用。首次满足时记录事件。继续运行以完成同长度对照，不把配重焊接到吸盘上。

控制器不读取目标真值；真值仅参与生成合成观测、显示及离线评分。机器人自身关节状态是控制器可用的本体反馈。

## 输出与接口

每次 CLI 实验目录包含：

| 文件 | 内容 |
|---|---|
| `summary.json` | 完整配置、检测率、预测 RMSE/P95、样本数、首次满足接触条件时间 |
| `trajectory.csv` | 每观测周期的真值、末端、误差、速度、姿态误差、观测年龄和状态 |
| `observations.csv` | 到达滤波器的测量、采集/到达时间、协方差、重投影误差和接收标志 |
| `predictions.csv` | 预测发布时间、目标时间、实际评分时间、预测/真值和误差 |
| `camera.png` | 最后一帧输入检测器的合成图像；坐标模式下为空白占位 |
| `scene.png` | `render` 命令生成的 MuJoCo 三维截图 |

`benchmark` 另输出 `comparison.json` 和 `comparison.png`。浏览器可以导出当前会话轨迹与摘要。

`GET /api/state` 中的 `estimate` 给出 `t_capture`、`t_state`、`frame_id`、`p_m`、`v_mps`、`theta_rad`、`position_covariance_m2`、`valid`。位置数组顺序固定为 `[x,z]`，角度单位为弧度，时间为仿真启动后的秒数。`valid` 只代表观测未过期，不代表抓取可执行；还需查看窗口和预测不确定性。

所有接口仅监听 `127.0.0.1`。`POST /api/reset` 接受 Config 字段；`POST /api/step` 推进约 1/30 秒仿真。页面暂停后仿真时间不前进，不是物理硬件实时控制器。

## 已验证的结果（2026-10-29 碰撞修正版）

### 2026-11-01 算法优化

该轮版本通过 15 项测试。保留碰撞和接触判定阈值，改进了：

- **运动突变恢复**：先按已知摆长排除不合理观测；连续三帧被旧模型拒绝、但角度变化一致时，用视觉数据重新估计摆角和角速度。孤立异常不会触发恢复；恢复后仍须积累观测才能重新规划。
- **低速接触时机**：提高候选窗口评分中目标速度的权重，让多种可达窗口中的低速窗口优先，减少接触对运动模型的扰动。尚未实现完整的速度匹配轨迹控制。

对照均启用碰撞，每场景运行 12 秒。25°场景延迟 100 ms，50°场景延迟 150 ms；均使用种子 0、1、2、7、19，后两者用于额外验证。其余参数相同，下面为五次运行指标的平均值。

| 指标 | 25°：修改前 → 修改后 | 50°：修改前 → 修改后 |
|---|---|---|
| 同一观测回放的 200 ms 预测 RMSE | 112.37 → 100.95 mm | 104.62 → 102.90 mm |
| 完整闭环的 200 ms 预测 RMSE | 112.37 → 56.24 mm | 104.62 → 114.57 mm |
| 首次满足接触条件时间 | 7.89 → 2.47 s | 6.41 → 6.20 s |
| 满足接触条件的实验数 | 5/5 → 5/5 | 5/5 → 5/5 |

两版控制器会产生不同的接触力和目标运动，**闭环误差不能当作固定输入下滤波器性能**。固定输入回放使用相同的原始测量、预测发布时间和真值，不按新算法的拒绝结果删样本。新版本十场实验的最大数值穿透约 0.0191 mm。

大摆幅仍是限制：部分场景接触更慢，且 50°的平均闭环预测误差上升，不能声称所有条件都更优。此处仅为小规模合成验证；接触条件成立也不代表真空密封或承载成功。

可复现脚本和原算法快照保存在 `benchmarks/`：

```bash
.venv/bin/python benchmarks/compare_optimization.py
.venv/bin/python benchmarks/compare_optimization.py --seeds 7 19 --output outputs/optimization/holdout
```

结果及完整轨迹在 `outputs/optimization/final/` 和 `outputs/optimization/holdout/`。`benchmarks/legacy/` 用于比较，生产入口只使用 `capture_sim/`。

### 前次碰撞修正记录

- 13 项测试通过，包括碰撞开关、杯口/底面几何、10°/25°/50°/65°摆幅下逐物理子步的穿透检查。各测试运行 12 秒，最大数值穿透均小于 1 mm（MuJoCo 使用软接触，不承诺数学上的零穿透）。
- 当前碰撞回归的数据位于 `outputs/collision-regression/`；`audit.json` 记录完整配置、最大穿透、接触事件和预测指标。
- 旧版 `outputs/comparison/` 中约 4.43 mm 的预测结果属于关闭碰撞的早期模型，不能作为当前闭环版本的性能结论。
- 接触会改变配重运动，单摆预测在接触冲击期间会变差；不同控制器也会产生不同的真值轨迹。因此当前 `benchmark` 只用于比较完整闭环系统。独立比较预测器时应停放机械臂、共用原始观测；自动测试已包含这样的无接触对照。
- 预测评分从第 1 秒后开始，仅在新鲜观测下发布预测；报告有效样本数，实验结束前来不及评分的预测不计入。
- 合成结果不代表真实相机精度或实机吸附成功率，吸附判定仍需未来接入负压与接触传感器。

## 明确的模型边界与后续接入

本版不包含真实相机采集与标定程序、双目联合估计、目标自转/柔性机翼状态、自由飞行无人机模型、真实机械臂驱动、全局碰撞规划、急停控制或负压反馈。MuJoCo 中目标、机械臂、支架与地面的刚体碰撞开启，抓取参考点为配重底面，工具参考点为吸盘杯口；没有真空密封、剥离、载荷接管和回收动力学。因此不能将接触事件称为完整吸附回收成功。

接入实物时优先替换 `TagCamera` 的图像来源及标定参数，再把有时间戳的测量交给 `Estimator.update`。机械臂型号确定后替换 `World` 的机器人模型/控制接口，并重新验证实际速度、加速度、碰撞和工具坐标。窗口阈值与过程噪声要从独立台架数据确定。

## 代码索引

- `config.py`：配置与输入校验。
- `geometry.py`：坐标与平面 IK/FK。
- `handeye.py`：腕部相机坐标转换、协方差旋转与法兰位姿时间插值。
- `world.py`：MuJoCo 模型、关节伺服与真值读取。
- `vision.py`：图像生成、标签检测、PnP。
- `estimation.py`：KF/EKF、时间传播与异常门控。
- `simulation.py`：观测队列、候选窗口、状态机、评估与日志。
- `server.py`、`web/index.html`：本机交互面板。
- `__main__.py`：命令行、对照实验、图形查看与导出。

依赖参考：[MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html)、[OpenCV](https://github.com/opencv/opencv)、[AprilTag](https://github.com/AprilRobotics/apriltag)。本项目不声称已验证研究新颖性。

## D405 腕部相机 / AUBO i16 迁移试验（2026-11-04）

已确认选型为 **AUBO i16 + 腕部 RealSense D405**。新增模式仍使用原来的三关节平面物理台架，**未导入 i16 六轴运动学、动力学或控制器，也不会向机器人发送运动命令**。它用于检查腕部视觉与控制策略，不用于证明 i16 的可达性、负载能力或实机成功率。

- 双击 `启动D405腕部实验.command`：在 8766 端口打开腕部实验，当前启动器采用 EKF 与近距补偿控制。网页可切换相机、估计方法、运动状态和控制策略。
  再次双击会识别并关闭当前项目在 8766 端口上的旧服务，加载磁盘上的最新代码并打开三维网页，同时重置当前实验。需要保留的结果请先导出。
- 双击 `启动D405三维仿真.command`：查看带相机与支架碰撞几何的三维台架。
- 原来的两个启动文件和默认配置保持固定相机基线，方便比较。

```bash
.venv/bin/python -m capture_sim run --camera-profile d405_wrist --controller window --output outputs/d405-demo
.venv/bin/python -m capture_sim run --camera-profile d405_wrist --controller tracking --output outputs/d405-tracking
.venv/bin/python benchmarks/compare_wrist.py
```

### 本轮改动

1. **相机随腕部运动**：每帧使用采集时刻的机械臂反馈，先将测量变换至基座坐标系，再放入延迟队列。`handeye.py` 支持通用 4×4 刚体变换、协方差旋转，以及采集时刻的法兰位姿插值；不允许用无历史依据的外推或最新位姿代替采集时刻位姿。实机需先统一相机和机器人时钟。
2. **近距可见性约束**：腕部模式按 7–50 cm 深度范围和完整标签是否落在图像内筛选；相机、支架、吸盘和连杆参与碰撞与射线遮挡检查。控制器检查候选姿态下的标签视野，失去新鲜观测时撤销接触计划并减速保持。该检查不是完整的全路径避障规划。
3. **标签与深度配合**：腕部模式将标签从原来的 18 cm 改为配重前表面上的 6 cm 标签。用标签角点求姿态，并用对齐深度的小区域中值修正距离；有效深度比例不足、超量程或跨越明显深度边缘时拒帧。合成深度只包含平面和噪声，未模拟 D405 的真实双目匹配、反光、曝光或材质误差。
4. **安装偏置可配置**：`camera_lateral_offset`、`camera_up_offset` 是台架腕坐标系中的位置。当前试验默认 `[0, -0.27, 0.18] m`，加上台架本身 0.15 m 的层间偏置，相机到标签表面的光轴距离约 0.395 m。这个较长支架仅用于比较视野覆盖，**不是建议直接照搬到 i16 的安装尺寸**。真实支架需结合 TCP、载荷与视野重新确定。名义 87°×58° 视场构建的针孔内参也不能代替实机标定。
5. **局部预测跟踪可选**：`tracking` 将候选接触时刻与局部跟踪提前量分开，默认提前量 0.22 s；原 `window` 仍直接跟踪候选时刻目标。前馈速度试验未稳定改善结果，已撤除。局部跟踪也不是所有场景都更优，因此未设为默认。

### i16 实机接入需要的数据

使用机器人反馈的 `T_base_flange(t_capture)` 与实测手眼标定 `T_flange_camera`，计算 `T_base_camera = T_base_flange × T_flange_camera`。相机坐标采用 optical xyz，长度统一为米。D405 图像去畸变、深度对齐和内参必须来自同一个实际采集配置；深度原始值需乘设备查询得到的 depth scale。不能将该台架的三关节角发送给 i16。

实际六轴规划需使用对应硬件版本的官方模型、关节范围与限速，配置真实 TCP、相机/支架/吸盘的质量和碰撞体。还需读取负压/接触反馈确认吸附。本轮未实现这些硬件连接，不能把仿真中的 `capture_condition_met` 当成实机已完成抓取。

官方依据：[D405 工作范围](https://www.realsenseai.com/products/d405-series/)、[AUBO i 系列手册](https://developer.aubo-robotics.cn/hardware/user_manual/robot_arm_i_user_manual.html)、[AUBO 官方模型](https://github.com/AuboRobot/aubo_description)、[ServoJ 接口说明](https://docs.aubo-robotics.cn/aubo_sdk_docs/en/guide_sdk/7_servoj_func_test.html)。AUBO 文档建议实时伺服使用 Linux 与有线网络；当前 Mac 继续用于开发和离线仿真。

### 对照实验与限制

`benchmarks/compare_wrist.py` 在同一台架、相同初始姿态、标签、深度处理和名义传感器参数下比较三个变体：紧凑支架 + 窗口控制、扩大观察距离 + 窗口控制、扩大观察距离 + 局部跟踪。仅横向安装偏置/控制策略变化；每种摆幅使用相同随机种子，但闭环动作改变真实目标轨迹，因此不属于固定输入估计器对照。

默认 25°/100 ms 与 50°/150 ms，种子 0、1、2、7、19，每次 12 s；后两枚种子用于额外验证。保持噪声 3 mm、30 fps，不假定选用 D405 后延迟就会自动下降。结果写入 `outputs/wrist-optimization/final/comparison.json`，每次运行保存原始 CSV 和最后一帧。必须同时查看检测率、预测样本数、失败次数与穿透量，不能只看有输出时的低 RMSE。

本轮 30 次运行的汇总（每格 5 次；“成立”仍只是仿真接触条件）：

| 布置 / 策略 | 25° 成立次数 | 25° 平均检测率 | 50° 成立次数 | 50° 平均检测率 |
|---|---:|---:|---:|---:|
| 紧凑支架 / 窗口 | 0/5 | 1.44% | 0/5 | 10.67% |
| 扩大观察距离 / 窗口（默认） | 5/5 | 92.17% | 2/5 | 37.94% |
| 扩大观察距离 / 局部跟踪 | 4/5 | 78.06% | 2/5 | 38.72% |

默认方案 25° 下首次条件成立平均为 3.077 s；50° 只有成功的两次平均为 5.675 s，另外三次在 12 s 内未成立，不能将这个均值当作五次平均完成时间。30 次均未记录到负接触距离（`max_penetration_mm=0`）；这是当前软接触参数与有限子步采样下的统计，不是实机零碰撞保证。较大摆幅和较长延迟仍可能让目标离开视野，当前减速保持后不保证能自动重新看到目标。

因此本轮明确的收益主要是**修正腕部视觉建模、改善观察布置与测量链路**，尚不能声称 i16 已能稳定抓取 50° 摆动目标。局部跟踪在额外种子上有退化，保持为可选。安装偏置不是从真实 i16 手眼标定取得的，也没有统计置信区间或真实 D405 数据验证。

## Windows 下的 Gazebo / ROS 2 接口补充

本节按 Windows 11 + WSL2 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic 编写。Windows 通过 WSLg 显示 Linux 图形窗口，ROS 节点和 Gazebo 均在同一个 WSL 发行版中运行。Jazzy 与 Harmonic 的配套关系见 [Gazebo 安装说明](https://gazebosim.org/docs/harmonic/)；Windows 图形支持见 [Microsoft WSLg 文档](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps)。

本节提供环境准备、接口约定、控制器配置和可复制的控制示例。当前仓库可直接运行的物理后端为 MuJoCo，Gazebo 的 i16 场景、六轴规划和视觉 ROS 节点仍需按以下约定接入。示例代码仅完成 ROS 控制接口联调，Windows / WSL2 / Gazebo 联合运行待在目标电脑验证。

### 1. Windows 与 WSL 环境

在管理员 PowerShell 中执行，按安装提示重启并设置 Ubuntu 用户。

```powershell
wsl --install -d Ubuntu-24.04
wsl --update
wsl --list --verbose
```

检查 Ubuntu 的 VERSION 列为 2。安装命令与前置条件见 [Microsoft WSL 安装指南](https://learn.microsoft.com/en-us/windows/wsl/install)。

进入 Ubuntu 终端，按 [ROS 2 Jazzy Ubuntu 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 完成 locale、软件源和 `ros-jazzy-desktop` 安装，再执行以下命令。所有后续 Bash 命令均在 Ubuntu 中运行。

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro python3-venv python3-numpy
source /opt/ros/jazzy/setup.bash
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"
```

每个新终端都要加载 `/opt/ros/jazzy/setup.bash`。Gazebo 窗口成功打开后，再导入 i16 模型、配重、相机和吸盘。若图形启动失败，先检查 WSLg 与显卡驱动；可用 `gz sim -s -r empty.sdf` 单独验证服务端启动。空场景用于检查安装，不含机械臂。

需要在同一 Ubuntu 环境复用项目估计器时，在下载的项目根目录执行以下命令。ROS Python 使用 Ubuntu 系统 Python 对应的环境。

```bash
python3 -m venv --system-site-packages .venv-ros
source .venv-ros/bin/activate
python -m pip install -e .
python -c "import rclpy; from capture_sim.estimation import Estimator"
```

### 2. 模型与接口约定

Gazebo 场景需先准备对应 i16 的 URDF/Xacro、网格、惯量、碰撞体、关节限制及世界文件。模型来源可从 [AUBO 官方模型库](https://github.com/AuboRobot/aubo_description) 查起，并核对实际硬件版本及 i16 支持情况。当前 `capture_sim/geometry.py` 的 IK 面向三关节台架；i16 适配层需提供六轴 FK/IK、TCP 偏置和轨迹限速。

下表中的话题和坐标名称为本节约定。接入时让模型、控制器和节点统一使用这些名称，或明确配置重映射。

| 接口 | ROS 2 类型 | 用途 |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo 仿真时间 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 六轴关节反馈，按名称匹配 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 基座、法兰、TCP、相机的坐标链 |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 标签检测图像 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 深度图，适配层处理编码与米制换算 |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 与所用图像匹配的内参 |
| `/capture/target_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 视觉节点输出，采集时间戳，`frame_id=base_link` |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 六轴轨迹执行与结果反馈 |

Gazebo 传输中的相机和时钟话题由 `ros_gz_bridge` 映射到 ROS。先用 `gz topic -l` 确认实际名称，再配置桥接；图像、深度及 CameraInfo 的分辨率、坐标系和投影必须对应。`joint_states` 由关节状态广播器发布。`robot_state_publisher` 根据 URDF 与关节反馈发布 TF，并补齐安装外参。

例如，先检查 Gazebo 是否发布 `/clock`，若实际话题是 `/world/<世界名称>/clock`，将下列桥接的 Gazebo 侧名称替换为实际名称并重映射到 ROS `/clock`。

```bash
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

所有估计、TF 和控制节点启用 `use_sim_time:=true`。图像按采集时刻查询 `base_link → camera_optical_frame`；仿真时间回跳时重建估计器和观测队列。Gazebo 相机输出需要由视觉节点完成检测和坐标转换，仓库中的 `TagCamera.render()` 用于合成观测。桥接参数与支持类型见 [ros_gz_bridge 官方说明](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge)。

### 3. 关节控制器配置

在 i16 的模型中为六个受控关节配置 `ros2_control`，hardware plugin 使用 `gz_ros2_control/GazeboSimSystem`，每个关节提供 `position` 命令接口及 `position`、`velocity` 状态接口。模型还需加载 `gz_ros2_control::GazeboSimROS2ControlPlugin` 并通过 `parameters` 指向控制器 YAML 的绝对路径。插件示例与关节接口写法见 [gz_ros2_control 文档](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)。

将下面内容保存为 `controllers.yaml`。`joint1` 至 `joint6` 是示例名，使用前全部替换为所选 i16 URDF 中的真实关节名称，Python 示例中的顺序也要一致。

```yaml
controller_manager:
  ros__parameters:
    update_rate: 250
    use_sim_time: true
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

arm_controller:
  ros__parameters:
    joints: [joint1, joint2, joint3, joint4, joint5, joint6]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    allow_partial_joints_goal: false
```

250 Hz 是本节联调设置，需结合物理步长和 WSL 计算性能调整。启动包含模型和插件的场景后，在另一个 Ubuntu 终端激活控制器。若控制器管理器配置了命名空间，相应修改 `-c`。

```bash
source /opt/ros/jazzy/setup.bash
ros2 run controller_manager spawner joint_state_broadcaster -c /controller_manager
ros2 run controller_manager spawner arm_controller -c /controller_manager
ros2 control list_controllers -c /controller_manager
ros2 topic echo /joint_states --once
ros2 action list -t
```

检查两个控制器均为 `active`，且出现 `/arm_controller/follow_joint_trajectory`。

### 4. Python 轨迹控制示例

将以下代码保存为 `gazebo_joint_command.py`，在 ROS 已加载的 Ubuntu 终端运行。默认发送一次保持当前关节角的轨迹，用于联调控制接口。传入 `target_positions` 后发送六轴目标角度，单位为弧度，持续时间由 `duration_s` 指定。目标应来自已检查关节限制、速度、加速度及碰撞的六轴规划器。

```python
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GazeboJointCommand(Node):
    def __init__(self):
        super().__init__('gazebo_joint_command')
        self.names = list(self.declare_parameter(
            'joint_names', ['joint1', 'joint2', 'joint3',
                            'joint4', 'joint5', 'joint6']).value)
        self.target = list(self.declare_parameter('target_positions', [0.0] * 6).value)
        self.hold = self.declare_parameter('hold_current', True).value
        self.duration = float(self.declare_parameter('duration_s', 2.0).value)
        if (len(self.names) != 6 or len(set(self.names)) != 6
                or len(self.target) != 6
                or not all(math.isfinite(v) for v in self.target)
                or not math.isfinite(self.duration) or self.duration < 0.1):
            raise ValueError('Expected six unique joint names, six finite angles and duration >= 0.1 s')
        self.current = None
        self.received_at = None
        self.sub = self.create_subscription(
            JointState, '/joint_states', self.on_state, qos_profile_sensor_data)
        self.client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

    def on_state(self, msg):
        if len(msg.name) != len(msg.position):
            return
        values = dict(zip(msg.name, msg.position))
        if all(name in values and math.isfinite(values[name]) for name in self.names):
            self.current = [values[name] for name in self.names]
            self.received_at = time.monotonic()

    def execute_once(self):
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Trajectory action server unavailable')
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and self.current is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.current is None or time.monotonic() - self.received_at > 0.5:
            raise RuntimeError('Fresh complete joint feedback unavailable')
        point = JointTrajectoryPoint()
        point.positions = self.current if self.hold else self.target
        nanoseconds = round(self.duration * 1_000_000_000)
        point.time_from_start = Duration(
            sec=nanoseconds // 1_000_000_000,
            nanosec=nanoseconds % 1_000_000_000)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.names
        goal.trajectory.points = [point]
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError('Goal response timed out; inspect controller state')
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('Controller rejected trajectory')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=self.duration + 10.0)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=2.0)
            raise RuntimeError('Execution timed out; cancellation requested, inspect controller state')
        outcome = result.result()
        response = outcome.result
        if (outcome.status != GoalStatus.STATUS_SUCCEEDED
                or response.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f'Controller error {response.error_code}: {response.error_string}')
        self.get_logger().info('Trajectory completed')


def main():
    rclpy.init()
    node = None
    try:
        node = GazeboJointCommand()
        node.execute_once()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

```bash
# 默认保持当前角度，先验证控制链路。此时 Gazebo 应处于运行状态。
python3 gazebo_joint_command.py --ros-args -p use_sim_time:=true

# 发送规划得到的六轴角度时，增加以下 ROS 参数。
# -p hold_current:=false -p 'target_positions:=[q1, q2, q3, q4, q5, q6]'
# q1...q6 必须替换成实际数值；joint_names 参数同步替换为 URDF 关节名。
```

示例通过 action 接口读取控制器执行结果。关节顺序、时间点及控制接口要求见 [Joint Trajectory Controller 文档](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。Gazebo 暂停期间轨迹不会推进，超时后需检查控制器状态和取消结果。

### 5. 与当前预测抓取算法衔接

建议在 ROS 适配节点中按以下顺序组织闭环。

1. 同步图像、深度与内参，检测标签，计算目标中心和测量协方差。
2. 使用图像时间戳取得相机外参，将目标转换到基座坐标，并发布 `/capture/target_pose`。
3. 将采集时刻和基座 X–Z 位置送入 `Estimator.update(t_capture, p_xz, R_xz)`，使用 `Estimator.predict(t_now + horizon)` 获取未来状态。
4. 复用候选时间窗口与不确定度筛选逻辑，用 i16 六轴 IK、实际关节限制、碰撞检查和可执行轨迹替换台架 IK 与运动学筛选。
5. 将可执行的六轴轨迹发给 `FollowJointTrajectory`，用关节反馈和 action 状态更新执行进度。重新规划时处理现有目标的替换或取消，避免多个节点同时向同一控制器发送目标。

当前 EKF 使用 `PIVOT=[0, 1.7]`、已知摆长和 X–Z 平面约束。Gazebo 若沿用它，世界、基座、悬点与摆动平面必须与该约定一致；任意三维摆动需要扩展状态和观测模型。`Simulation.control()` 与 MuJoCo 状态读取耦合，迁移时需将 ROS 关节反馈接入规划层。

联调先检查 `/clock` 推进、相机 TF、关节名称与控制器状态，再验证静态轨迹，最后加入摆动目标、遮挡和延迟。抓取评估还需接入接触与吸附反馈。本节验证范围为文档代码语法和接口对照，Gazebo 场景加载、六轴运动与吸附闭环的运行结果待目标环境验证。

## 多运动状态与抓取微晃补偿

新增 `adaptive` 估计方法和 `compensated` 控制策略，可在网页选择，或通过下面命令运行。

```bash
.venv/bin/python -m capture_sim serve --camera-profile d405_wrist --method ekf --controller compensated --motion-profile mixed --port 8766 --open-browser
.venv/bin/python -m capture_sim run --method adaptive --controller compensated --motion-profile driven --initial-speed 0.2 --output outputs/disturbed-demo
.venv/bin/python benchmarks/compare_motion.py
```

### 运动状态

`motion_profile` 支持 `free` 自由摆动、`driven` 周期力矩、`mixed` 两种频率叠加的力矩，以及 `impulse` 在第 2 秒施加 0.1 秒力矩脉冲。扰动力矩施加在 MuJoCo 摆动关节上，由物理引擎积分，接触和碰撞继续参与计算。`initial_speed` 设置初始角速度，单位 rad/s。

通过 `Config` 或 `/api/reset` 可进一步设置 `disturbance_nm`（默认 0.12 N·m）和 `disturbance_hz`（默认 0.7 Hz）。这些设置描述平面悬挂配重的外力变化。三维侧摆、绳长变化和目标独立自转需要扩展物理模型、视觉姿态观测与运动学。

### 扰动估计

`adaptive` 将 EKF 状态扩展为 `[摆角, 角速度, 未建模角加速度]`。运动方程为 `theta_dot=omega`、`omega_dot=-g/L*sin(theta)-damping*omega+disturbance` 和 `disturbance_dot=-disturbance/0.5`。第三个状态通过视觉位置残差估计，预测中的扰动以 0.5 秒时间常数衰减。配置 `disturbance_noise` 控制该状态的过程噪声强度，默认 0.1，增大时响应更快，预测不确定度也会增加。

视觉采集时间、延迟传播、摆长检查、创新门控及失联后的重新捕获共同作用于扩展状态。控制器仍使用预测协方差筛选窗口。估计器只接收视觉测量，外力的真实数值用于物理仿真。

### 微晃补偿

`compensated` 在远距离使用候选窗口接近，在杯口距离预测接触点小于 `compensation_radius`（默认 0.08 m）且观测与不确定度合格时进入 `COMPENSATE`。

局部控制将视觉状态预测至当前时刻后 40 ms，再计算杯口对应的腕部目标。相邻 10 ms 预测姿态的 IK 差分给出关节速度前馈，命令由 `10*(q_target-q_command)+q_velocity_feedforward` 生成。现有速度、加速度和关节角限幅继续作用。提前量可通过 `compensation_lead` 调整，默认 0.04 秒。

补偿使用视觉预测和机械臂自身反馈，检查 IK、预测误差、前馈速度及候选腕部视野。观测过期会撤销接触计划并清空前馈。抓取事件仍按杯口距离、法向间隙、相对速度、姿态和持续时间判断。该模式需要结合相机延迟与执行器动态调参。

`benchmarks/compare_motion.py` 比较固定/腕部相机、四种运动、两枚随机种子以及四种估计/控制组合，每次运行 8 秒，结果写入 `outputs/motion-compensation/comparison.json`。其中 `near_speed` 是距离小于 8 cm 时的相对速度均值，需同时查看 `near_samples`，不同闭环的样本与目标轨迹会变化。

### 本轮验证结果

29 项回归测试通过，包含扩展滤波的协方差与重捕获、补偿切入与过期撤销、微幅周期运动跟踪、三种外力场景的限速与穿透检查。新增物理关节跟踪断言后，6 项运动与补偿测试再次通过。CLI 图像链路已运行验证。

64 次闭环实验覆盖每个相机/方法/控制组合下四种运动 × 两枚种子，每次 8 秒，均采用图像观测、25°初始摆幅、100 ms 延迟。表中计数表示满足仿真接触条件。

| 相机 | EKF + 窗口 | EKF + 补偿 | 扰动 EKF + 窗口 | 扰动 EKF + 补偿 |
|---|---:|---:|---:|---:|
| 固定相机 | 8/8 | 8/8 | 5/8 | 3/8 |
| 腕部相机 | 6/8 | 8/8 | 4/8 | 7/8 |

扰动 EKF 使用默认过程噪声 0.1。额外状态带来的不确定度会限制部分抓取窗口，当前作为实验选项供调参。D405 启动器采用 `ekf + compensated`，该组合在这组腕部实验中增加了满足接触条件的次数。固定相机下平均首次接触时间由 2.287 s 增至 3.106 s，表明补偿也可能延长接近过程。

独立微幅周期跟踪检查使用第一个关节 0.015 rad 振幅、4 rad/s 角频率的目标，运行 4 秒，统计第 1 秒之后的实际关节角误差向量。速度前馈使其 RMSE 从 0.00752 rad 降至 0.00411 rad，约降低 45%。该指标衡量已知小幅目标下的关节跟随，实际视觉抓取还受到测量误差、延迟及视野限制。

腕部闭环实验的近距相对速度均值由约 0.1780 变为 0.1788 m/s，各实验近距样本不同，当前数据不能支持总体相对速度下降的结论。64 次实验均记录最大数值穿透为 0 mm，适用范围为当前软接触模型与采样精度。实机微晃补偿需结合 D405 时间戳、标定和 i16 六轴控制响应进一步验证。

## 网页同步三维视图

通过 `启动D405腕部实验.command` 或 `python -m capture_sim serve` 启动网页，即可查看三维机械臂、配重、吸盘和腕部相机支架。点击“三维 / 二维 X–Z”切换观察方式。暂停实验后仍可旋转、缩放观察场景。

后端将每个 MuJoCo geom 的形状、尺寸、颜色、世界位置及旋转矩阵加入 `/api/state` 和 `/api/step` 返回值的 `scene_geometry`。前端据此绘制物理模型，并叠加预测轨迹、历史轨迹、视觉测量与候选接触点。修改摆长或相机布置后，重置会更新三维几何。

渲染使用本地打包的 Three.js 0.180.0 与 OrbitControls，许可证在 `capture_sim/web/vendor/THREE-LICENSE.txt`。运行时从本机服务加载资源。浏览器需要支持 WebGL，加载失败时页面会显示原因并切换二维视图。
