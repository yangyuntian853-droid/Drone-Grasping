# AUBO i16 与 RealSense D405 实机监控

网页显示 AUBO 六轴关节角、基座坐标系下的 TCP 位置、机械臂模式、安全状态和 DO00、DO01。连接 RealSense D405 后，页面同时显示 RGB、对齐深度图和 AprilTag 36h11 ID 0 的光轴深度。下方提供路径检查、预对位、抓取及 AuboSim 演示入口。

## 移动板仅跟随

按下方安装说明启动本地监控，打开[连续滚动区域 MPC](http://127.0.0.1:8766/?mode=mpc_rolling)。先点「检查 MPC 路线」。确认工件有支撑、运动区无人、线缆有余量、急停可用，且 DO00、DO01 关闭并未绑定自动功能，再由现场操作者点击「启动滚动跟随（不开阀）」。启动会让实机运动，每轮最多 38 秒。切换 MPC 档位须重新预检。

连续滚动区域 MPC（`mpc_rolling`）只跟随移动板，目标间隙 80 mm，低于 55 mm 中断。程序不会进入吸取流程、写入 IO 或自动回位。既有固定板、移动板抓取是独立模式，可操作真实电磁阀。

- 使用 200 mm 方板和居中 60 mm 黑框的 AprilTag 36h11 ID 0。板面 40 × 40 mm 区域和 ±12° 板内转角容差用于减少追逐中心点造成的抖动。
- 每 60 ms 规划一次，每 30 ms 发送一个平滑插值点。根据视觉拟合、延迟和关节余量调速，保留关节跳变、加速度、加加速度、反馈过期和图像 160 ms 时限保护。
- 对新观测、估计和预测检查局部 45 mm / 14° 边界。仅在观测可信且机械臂跟上时更新参考。法兰相对本轮起点始终限制在 240 mm / 25°。边界余量不能代表无碰撞行程。

可用 `python -m capture_sim.mpc_replay` 和 `python -m capture_sim.mpc_compare` 生成离线对照数据。工作台显示规划速度、帧龄、发送周期、通信延迟和参考点更新次数。预检只检查当前起点和初始路线，不能验证后续所有动态修正。

## 2026-12-17 静抓动与监控台更新

[监控台](capture_sim/web/d405.html)默认进入「预测拦截＋实时跟随 · 不抓取」，可查看预测提前量、法向间隙、跟随偏差和估速失败原因。原有抓取和仿真入口保留。更新后重启本地监控服务并刷新网页即可使用。

本分支提供完整可运行版本。对应的[控制代码](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/aubo_control/d405_pick_control)和[视觉代码及标定](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/vision/d405_hardware_vision)也可单独查阅。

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

## 首次跟随测试

先确认标定与当前设备一致，机械臂处于手动、运行、正常且停稳状态，运行时已停止，DO00、DO01 均为 OFF 且未绑定自动功能。保持 ID 0 四角和中心深度有效。检查工具、线缆和运动范围，确保人员已离开运动区且急停可用。网页「停止」用于结束本轮，现场急停使用示教器或物理按钮。

从本分支根目录执行 `python -m pytest -q tests` 可运行离线测试，需另装 pytest。测试使用模拟反馈，不启动实机。

## 网页控制模式

| 模式 | 执行方式 |
| --- | --- |
| 预测拦截＋实时跟随 · 不抓取（默认） | 预检悬停路线，在线预测并修正，禁止写入 IO |
| 连续滚动区域 MPC · 仅悬停 | 动态限速、双频执行，只更新标定板参考，保留法兰起点保护 |
| 标准、提速、自适应、区域及动态速度 MPC | 仅悬停对照，各档独立预检 |
| GitHub 跟随抓取 · 固定板 | MoveLine 预对位、ServoJ 跟随到悬停点，停稳复拍后用 MoveLine 完成末段 |
| 官方流程抓取 · MoveLine | 由控制柜分段执行 MoveLine，悬停停稳后复核标签 |
| 静抓动 · 移动板 ServoJ | 根据新画面和法兰反馈估计板速，连续修正接近位姿 |
| 官方原版演示 · AuboSim | 执行本机 SDK 的原版 MoveLine 或 ServoJ 示例 |

静抓静时将 ID 0 固定在工件上，保持四角入画且中心深度有效。点击「检查预对位」只检查路线。若标签较远，网页会给出经过控制柜检查的中继观察位。点击「移到中继点」只执行当前线段，停稳复拍后显示下一段的检查结果。点击「移动到预对位」会到精抓起点并停住。这两个移动按钮执行前都要求控制柜停稳、运动队列为空、手动模式且两路阀为 OFF。

点击「开始抓取」执行完整流程。静抓静可先走一段中继，到中继点复拍后再进入精抓范围。满足吸取位姿检查后程序开启 DO00、DO01，静抓静再沿已检查的路线返回本轮起点，回位时保持两路开启。输出读回表示阀控信号，工件是否吸牢需要现场确认。移动板模式在抓取位停住。

悬停对照测试可在同一预检路线上对比 MoveLine 和 GitHub 跟随，到悬停点后停住且两路保持关闭。

### 预测拦截＋实时跟随 · 不抓取

打开 [仅跟随测试页](http://127.0.0.1:8766/?mode=intercept)，确认模式和按钮写着「开始跟随（不开阀）」。保持 ID 0 四角和深度有效，DO00、DO01 关闭且未绑定自动功能。「检查跟随路线」只读取状态、采样并预检到悬停点的路线。确认运动区无人、线缆有余量和急停可用后，按「开始跟随（不开阀）」重新预检并运行。首次可用滑台小幅往返，避免人员手持标靶进入运动区。

间隙以标定的吸取位为零，沿板面法线计量，与相机显示的标签深度不同。初始悬停路线最多 240 mm、转腕最多 25°。程序先向悬停点对位，按估计速度和角速度预测未来 120、180、250、350、500、700 ms 的悬停点，筛选满足笛卡尔速度预算和视野要求的候选点。接近后改用板速前馈与实测偏差修正。预测提前量为 0 时，仍在按新图像修正。预测只用于控制目标，不能延长观测有效期。

单轮最长 38 秒。实测或指令间隙小于 55 mm、板相对初始位置偏移超过 45 mm 或 14°、末端离起点超过 240 mm、图像超过 160 ms、反馈过期或关节检查失败都会中断。板速上限为 35 mm/s，法向分量上限为 20 mm/s，板转速上限为 12°/s。这些是中断阈值，末端速度请求仍限制在 25 mm/s，不能保证追上所有未超限的目标。初始直线路线预检不覆盖后续所有动态修正，测试中保持整段运动范围净空。点「停止」结束本轮，程序不会吸取或自动回位。

#### 跟随中的关节加速度保护

仅跟随模式在预对位和实时跟随时按可用余量增加平移前看量，每个周期最多增加原值的 5%，累计最多增加 25%。远处静止板的平移前看量通常由 6 mm 增到 7.5 mm，含移动板速度前馈时总前看量最多 10 mm。这是送入逆解的目标偏移，实际发给关节的设定点仍需经过滤波和逐周期检查。腕部转角请求和目标速度上限保持原值。

上一关节目标相对当前参考的最大差值达到单步上限的 65% 后，程序逐渐减少额外平移量，达到 90% 时完全撤销。间隙从 80 mm 降到 65 mm 时也会撤销增量。当前帧未采纳、曝光距当前超过 60 ms 或逆解仍处于缩步状态时使用原始平移量。减小增量时丢弃旧的逆解目标，防止沿用较大的步幅。

仅跟随模式使用 5.3 s⁻¹ 的三阶临界阻尼关节参考滤波器，六轴共用同一响应速率。60 ms 的发送周期保持不变。目标换向时，上一周期的速度和加速度会影响下一条指令，单独缩短当前笛卡尔步长仍可能造成急减速。较平缓的滤波器会延长对位时间，并减少连续设定点的速度突变。其他抓取模式沿用各自的滤波参数。

程序继续检查单轴逆解变化 0.045 rad、指令速度 0.20 rad/s、加速度 0.65 rad/s² 和加加速度 11 rad/s³。差分检查基于给定的 60 ms 控制周期。测试覆盖换向、缓存逆解和整轮有界关节输入下的指令差分，实机效果仍需结合实际反馈判断。

#### 网页能看到标签，但初始估速失败

网页的深度读数只能说明标签中心有深度。控制程序还要把每帧角点、深度和曝光时刻的机械臂位姿配对，取得至少 350 ms 的连续拟合窗口。仅跟随模式会对有歧义的两个姿态候选分别做角点优化，两个结果足够接近且通过深度校验时，采用优化后的朝向。最近一帧姿态解算失败时，最多补查前 45 ms 内两张未使用的同步帧。标签消失或中心深度无效时不补查。

如果 5 秒内仍无法估速，网页会列出采纳帧数、最长窗口和主要原因。提示跳变过多时，先固定板子，检查四角清晰度、反光和遮挡。提示缺少曝光时刻的法兰位姿时，检查相机时间戳和控制柜反馈延迟。可先单独使用「检查跟随路线」验证，无需启动运动。

### 静抓动 · 移动板 ServoJ

保持 ID 0 四角入画和中心深度有效。选择「静抓动 · 移动板 ServoJ」，点「检查移动板路线」。程序在机械臂静止时采集至少 350 ms 的连续画面来估计板速。页面会显示可以直接精跟随，或给出预计的预对位行程。检查不会移动机械臂或操作吸盘。确认现场具备运行条件后点「开始抓取」，程序会根据当时的画面重新检查。

- **预对位（按需）**　直线距离超过 240 mm、横向偏差超过 70 mm 或腕部角度不合适时，尝试一次低速预对位。沿用静抓静的四角投影、视角、行程和控制柜路径检查，优先选居中的观察点。远距离时，候选点的法向间隙为 190 或 220 mm。当前间隙低于 55 mm 时不尝试横移补救。找不到合适路线就停。
- **监测与复拍**　ServoJ 沿检查过的线段移动，规划速度上限 15 mm/s，转速上限 0.08 rad/s。途中监测目标和末端，当前位置或预对位终点对板的法向间隙低于 45 mm 就中止。到位后停稳，用停稳后曝光的新画面重估板速和抓取位置，重新检查精跟随路线。复检失败不会再走第二段预对位。
- **精跟随与吸取**　用约 420 ms 的观测窗口拟合位置和姿态变化，用 Huber 权重减小单帧异常值的影响。按曝光时间外推最多 100 ms，连续修正末端。开阀前还会核对普通最小二乘拟合，两种估计都满足低速条件、拟合误差合格并持续至少 180 ms 后，才允许收小最后的跟随间隙。开阀仍需通过深度、位姿和停稳复查。

**关节连续性与规划频率**

- 每段起步前沿当前名义路线按最多 3 mm、约 1.03° 的间隔检查逆解，以上一组关节值作为下一次求解的初值。若步幅太大，最多对该小段二分两次。仍不连续就拒绝起步。移动中目标变化后，运行时仍要重新检查每个关节目标。
- 精跟随通常每 120 ms 求一次逆解，关节参考轨迹每 60 ms 更新并发送一次。视觉、实际关节反馈、指令速度、加速度、加加速度和超时每 60 ms 检查。目标突变、控制阶段变化或旧解不再适用时提前重算。预对位有固定线段，仍按 60 ms 步进。
- 对运动请求平滑后，近处的平移修正前看量最多 3 mm，远处逐步放到 6 mm。横向运动另有速度前馈。腕部前看转角最多约 1.03°。逆解相对当前关节参考的单轴差值超过 0.045 rad（约 2.58°）时按超限幅度缩短笛卡尔步长并重新求解，成功后缓慢恢复步长。持续跳变或超过发送期限会中断。
- 网页的「逆解 / 伺服发送」统计当前精跟随段的求解尝试和已发指令，不含启动前的路线预检。平稳时通常接近 1:2，频繁缩步或重算会使比例升高。

网页显示的是标定所得抓取点在基座坐标系中的速度和板的角速度。板转动时，即使标签中心没动，偏离旋转中心的抓取点也会移动。超限时页面会分别提示抓取点速度、法向速度或转速及对应上限。

| 条件 | 抓取点速度上限 | 板转速上限 | 行为 |
|---|---:|---:|---|
| 法向间隙至少 45 mm | 35 mm/s | 12°/s | 法向分量仍限制在 20 mm/s。精跟随超出近距离限值时保持间隙，等待减速 |
| 法向间隙小于 45 mm | 20 mm/s | 8°/s | 超限中止，避免近距离追赶 |
| 吸取窗口 | 4 mm/s | 2°/s | 复查通过才开启 DO00 和 DO01 |

精跟随的末端平移速度参考仍限制在 25 mm/s，角速度参考限制在 0.14 rad/s。未进入吸取窗口时，根据目标速度将期望间隙从 12 mm 逐步提高至 60 mm。快速跟随时若当前间隙更大，保留更大的间隙。35 mm/s 是允许的短时目标速度，持续同向运动可能超出机械臂的跟随能力。

移动板模式在深度大于 180 mm 且标签内部深度点充足时，按板面倾角把各点换算到标签中心，取中位数减小测距波动。180 至 250 mm 之间平滑过渡，近距离保留原始中心深度。多点深度分散过大或与中心读数明显冲突的帧会被拒绝。

预对位和精跟随各段的目标偏移限制为 45 mm，转动限制为 14°，运动中连续视觉反馈过期（160 ms）就中止。预对位结束复拍时仍检查上一段的偏移。精跟随时，若目标持续向外横移、偏移达到 26 mm、末端已同向跟进超过 10 mm 且间隙至少 55 mm，最多允许停稳复检一次。新画面必须仍在上一段范围内，控制柜路线复检通过且间隙至少 45 mm，才更新横向基准。原始法向、转角、机械臂总位移和 38 秒精跟随时限不重置。复检失败时不开阀。

准备开阀时，机械臂停稳并重新核对新画面。板在此期间移出吸取窗口会重新定位并跟随一次，在本轮原有对位范围内重新尝试。两路开启并回读后，移动板模式保持在抓取位。固定板模式的带载回位流程单独执行。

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
