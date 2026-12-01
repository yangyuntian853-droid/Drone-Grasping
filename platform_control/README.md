# MOTUS 六自由度平台海浪控制

已根据本文件夹的设备操作手册及快捷方式指向的 MotusDofController 1.5.5.3 编写 Python 控制代码。

文件包括 `motus_wave.py`、协议和回环测试 `test_motus_wave.py`，以及可导入软件的 `examples/wave_6dof_30s.txt`。Python 只使用标准库，Windows 和 Linux 均可运行。

## 坐标、单位与设备边界

全程按物理轴命名，顺序固定为 RX、RY、RZ、TX、TY、TZ。手册将 RX 称为俯仰、RY 称为横摇，与常见 ROS 的 roll/pitch 名称不同。只有在坐标轴对齐时，ROS 绕 X 的 roll 才对应 RX、绕 Y 的 pitch 才对应 RY。实际安装还需要确认轴向和外参，不能直接按中文名称交换两列。

| 轴 | 脚本/命令行单位 | UDP 随动数据单位 | 手册单轴位移边界 | 手册单轴速度边界 |
|---|---|---|---:|---:|
| RX | 度 | 度 | ±12° | 20°/s |
| RY | 度 | 度 | ±12° | 20°/s |
| RZ | 度 | 度 | ±14° | 20°/s |
| TX | mm | m | ±100 mm | 200 mm/s |
| TY | mm | m | ±100 mm | 200 mm/s |
| TZ | mm | m | ±80 mm | 200 mm/s |

手册旋转加速度边界为 30°/s²，平移加速度为 0.3g。代码检查六轴目标的位移、离散速度和加速度，超过边界时拒绝生成或发送，保留原波形以便调整幅度与周期。设备六轴组合运动的可达空间还受电缸行程约束，独立轴检查不能证明任意组合姿态可执行。控制软件当前配置使用自动读取平台参数，实机参数应与这份手册核对。

此前 Gazebo 中单边升沉 20 cm 等于 200 mm，超过本手册的 TZ ±80 mm 范围。导出的默认样例使用 RX/RY 2°、RZ 1°、TX/TY 10 mm、TZ 20 mm 的幅度上界。

## 生成海浪脚本

在仓库根目录打开 PowerShell。

```powershell
python .\platform_control\motus_wave.py generate --output .\platform_control\examples\wave_6dof_30s.txt
```

自定义六轴参数使用以下形式，幅度顺序为 RX RY RZ TX TY TZ。

```powershell
python .\platform_control\motus_wave.py generate `
  --amplitudes 2 2 1 10 10 20 --period 6 --mode multisine `
  --duration 30 --entry 3 --exit 3 --seed 7 `
  --output .\platform_control\examples\my_wave.txt
```

`multisine` 使用频率比 1、1.73、2.91，权重 1、0.45、0.22，归一化后叠加；`irregular` 使用 32 个 Pierson–Moskowitz 形状谱分量。每轴有可复现的随机相位。正式波段的幅度参数保持固定。

默认样例为 30 秒正式波段，前后各附加 3 秒中位连接段，共 36 秒、3601 行。连接段用五次多项式匹配波段端点的位置、速度和加速度，使平台从中位进入正式波段并返回中位。连接段不是渐进机械臂补偿程序，机械臂的五秒渐进补偿继续由原 ROS 节点负责。

导出格式与手册 7.1.4 对应。

```
RX_deg,RY_deg,RZ_deg,TX_mm,TY_mm,TZ_mm,0
```

文件实际没有表头，每行 7 个逗号分隔值，第七列特效固定为 0，采样间隔 10 ms。旁边的 `.summary.json` 保存轨迹参数和各轴最大位移、速度、加速度。

先在厂家软件按操作手册完成初始化、寻底和到中位，再进入“脚本运行”，选取生成的 TXT，角度和位移缩放系数均设为 1。停止后按软件状态确认已回中位。尚未在实体设备上执行或验证导入效果。

```powershell
python .\platform_control\motus_wave.py check .\platform_control\examples\wave_6dof_30s.txt
```

## UDP 随动接口

手册 7.2 给出了 UDP 100 Hz 协议。安装目录 `Data/Setting.json` 与手册通信章节一致，PC 为 `192.168.0.131:10000`，控制器为 `192.168.0.125:5000`。读取配置用于核对，本次没有修改厂家软件、IP 或防火墙，也没有向控制器发包。

程序按以下结构编解码。

- 发送长度 180 字节，包含 8 字节头、DOFs/Amp/Fre/Pha/Pos/Spd 六组 float[6]、两组保留 float[3] 和 uint32 时间戳。
- 反馈长度 108 字节，包含 4 字节头、实际姿态/错误码/电机码值/力矩四组 float[6] 和两个 uint32。
- 随动指令使用 Cmd=9，DOFs 填六轴目标，其余数据清零。软件脚本的 mm 在打包时转换为 m。
- 中位反馈状态为 3，随动状态为 4。只有先收到来源地址匹配、状态为 3 且无错误的反馈，程序才开始发送。反馈超时、状态异常或调度落后超过 20 ms 时停止随动数据。
- 正常结束及异常退出后请求 Cmd=2 回中位。这个请求是尽力发送，程序没有等待回中完成确认，操作员仍需通过控制器反馈或厂家软件确认平台位置。

手册只写标识位“55”，此实现默认按十进制 55，即 0x37。可通过 `--packet-id 0x55` 修改，但需先与厂家或真实报文核对。手册没有明确 float/整数的字节序以及 Time 的时间基准和单位，因此实发必须显式填写 `--byte-order`、`--time-unit`。这些参数尚未经实机验证。当前支持 elapsed 毫秒、elapsed 微秒及递增计数三种时间戳，是否被固件接受需要厂家确认。

仅做检查的预览命令不会打开网络套接字。

```powershell
python .\platform_control\motus_wave.py stream .\platform_control\examples\wave_6dof_30s.txt
```

只有在厂商确认协议细节并完成中位准备后，才使用实发形式。下例的 little/ms 是示例参数，需按确认结果修改。

```powershell
python .\platform_control\motus_wave.py stream .\platform_control\examples\wave_6dof_30s.txt `
  --send --byte-order little --time-unit ms --packet-id 55
```

同一网卡、同一源端口应由一个控制程序独占。厂家软件与本程序同时绑定 10000 端口会冲突。如果关闭厂家软件后固件不再周期反馈，或必须先发送厂商握手才能建立连接，当前程序会在 3 秒内退出并保持未发出运动指令，需要补充厂商握手协议。

## 本机验证

```powershell
python .\platform_control\test_motus_wave.py
```

测试覆盖发送包偏移和米/毫米转换、108 字节反馈解析、无效报文、两种波形的导出回读和边界拒绝、连接段速度连续性，以及本机 127.0.0.1 模拟控制器的 100 Hz 随动收发。协议与调度测试用于软件验证，实体平台还需要单独联调。
