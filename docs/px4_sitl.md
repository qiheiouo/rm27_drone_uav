# Linux 仿真与 UAV-0 台架记录

| 查阅目的 | 入口 |
|---|---|
| 在电脑上阅读一组已有日志 | [离线回放](../README.md#离线回放) |
| 核对 Linux 仿真环境与历史结果 | [Linux 仿真主线](#linux-仿真主线) |
| 确认哪些会话有留存数据 | [可复核的会话](#可复核的会话) |
| 查看独立的台架记录 | [UAV-0 无桨台架遥测](#uav-0-无桨台架遥测) |

以下各节分别记录仿真、无桨台架和早期 C99 运行器。引用结果时注明日期和程序名。

## Linux 仿真主线

`nav_sitl` 使用 C++17、现有 MAVLink common 头文件和 C99 状态解码。飞控遥测从 `127.0.0.1:14540` 进入，模拟外部速度在 `127.0.0.1:14660` 接收。两种设定值只在本地 PX4 仿真入口发送。Linux 实体 UART 使用 [状态诊断探针](../tools/px4_uart_smoke/README.md)。

### 环境与运行

使用 Ubuntu 24.04、PX4 v1.17.0、Gazebo Harmonic、CMake、支持 C++17 的 GCC 和 Python 3。Tkinter 使用发行版的 `python3-tk`。已有 ROS 2 Jazzy 的环境可以复用其 Gazebo Harmonic，启动前确认 `gz sim --versions` 能找到 Sim 8。本机使用 Sim 8.10.0。全新安装参考 [PX4 v1.17 Ubuntu 开发环境](https://docs.px4.io/v1.17/en/dev_setup/dev_env_linux_ubuntu)。

PX4 源码需包含 `Tools/simulation/gz` 子模块。已有 `build/px4_sitl_default/bin/px4`、airframe、Gazebo 模型和插件时可直接启动。首次构建先运行 `make -C /absolute/path/to/PX4-Autopilot px4_sitl`。导航构建复用已有 MAVLink common 生成头文件。

```bash
cmake -S . -B build/nav-sitl -DNAV_ENABLE_PX4_MAVLINK=ON \
  -DMAVLINK_INCLUDE_DIR=/absolute/path/to/c_library_v2
cmake --build build/nav-sitl --target nav_sitl test_nav_sitl px4_uart_smoke
ctest --test-dir build/nav-sitl -R '^test_nav_sitl$' --output-on-failure

python3 tools/run_sitl.py --px4-dir /absolute/path/to/PX4-Autopilot
python3 tools/run_sitl.py --px4-dir /absolute/path/to/PX4-Autopilot \
  --profile arena --gz-target gz_x500_flow --scenario velocity \
  --waypoint 0.70 0 0.90 --waypoint 0.90 0.40 0.90
```

默认使用官方 X500 场景。`arena` 使用仓库的 28 m × 15 m 室内场景和带纹理的平坦起飞区。图形会话同时打开 Gazebo 和导航调试窗。`--headless` 只运行 Gazebo 服务端，`--no-gui` 关闭 Tkinter。使用光流或 GPU 测距模型时，Gazebo 服务端仍需可用的传感器渲染环境。QGroundControl 可独立连接本机 PX4 的 GCS UDP 端口 `14550`。导航接收端为 `14540`。

每个会话的 PX4 参数和 ULog 写在 `build/sitl-logs/<时间>/px4/`，同级保存 `nav.csv`、`truth.csv`、PX4、Gazebo 和 GUI 日志。`--log-dir` 可指定一个新目录。启动器在会话结束后关闭其子进程。仿真会话关闭 GCS 失联要求，以便单独运行导航 GUI。PX4 的 Offboard 失流降落仍生效。

PX4 仿真里的落地和解锁以 `HEARTBEAT`、`EXTENDED_SYS_STATE` 为依据。导航依赖新鲜的局部位置、姿态及 `ESTIMATOR_STATUS`，固定周期复用有效缓存。重复和倒序上报不会刷新数据年龄。无 GNSS 时，PX4 初始 Hold 模式的预检会因全球位置缺失而保持 `UNINIT`。本地仿真只在飞控未解锁、地面反馈新鲜且 EKF2 报告水平辅助时允许预发送当前位置，收到 Offboard 和 `STANDBY` 后才请求虚拟解锁。状态失效时停止发送设定值。直接运行 `nav_sitl` 默认观测。

### 速度测试接口

仿真用 UTF-8/ASCII UDP 数据报，单包最多 128 字节。格式为 `V1 <unix_ms> <valid> <vx> <vy> <vz>`。时间戳是同机 Unix 毫秒时间，必须严格递增。同一时间戳的重复包直接丢弃，接收时再用单调时钟计龄。时效是 300 ms。速度单位为 m/s，X 朝水平机头、Y 朝左、Z 竖直向上。导航根据 PX4 yaw 转到局部东、北、上。

- `valid=1` 且 XYZ 全零表示有效零速，仍显示外部速度来源。
- `valid=0` 表示来源主动放弃。断流由指令超时判断，两者各有事件。
- `velocity` 场景到达最后一个航点后才接收新指令。外部输出限幅并在接近仿真区域边界时压低向外速度。失效或超时锁存一次估计位置保持，固定测试窗口结束后进入降落。

位置设定值以起飞前读取的 PX4 局部位置为起点。重复的 `--waypoint E N U` 按顺序执行，单位为米。位置型控制使用 PX4 计算速度，导航 CSV 的期望速度字段在这一阶段留空。

### 无 GPS 配置与日志

`--profile arena --gz-target gz_x500_flow` 使用 PX4 官方下视摄像头和 GPU 测距模型。Gazebo 光流插件从相机图像计算角位移。PX4 接收光流、测距和 IMU，关闭 GNSS 与外部视觉融合。室内平地配置使用测距作为高度参考，使离地时的光流估计能继续使用有效离地高度。该高度参考适用于航点所在的平坦测试区。

GUI 的「光流输入」取自 `OPTICAL_FLOW_RAD`，展示最近样本的质量或接收超时。EKF2 的融合状态以 ULog 的 `estimator_status_flags`、`estimator_aid_src_optical_flow` 和测距融合数据为准。空中的 3D 场景、机体和光流传感器均运行在 Gazebo。支持 `sihsim_quadx_flow` 的 PX4 构建仍可使用 `--profile sih-flow` 运行 PX4 内部传感器仿真。[PX4 光流说明](https://docs.px4.io/v1.17/en/sensor/optical_flow)

Gazebo 观察程序从 `/world/<world>/pose/info` 写入独立的 `truth.csv`。GUI 按同机时间对齐首条有效导航样本与最近的真值样本，再显示相对轨迹。两条曲线仍受 EKF 局部坐标与 Gazebo 世界坐标的对齐精度影响。真值只流向 CSV 和 GUI。回放示例：

```bash
python3 tools/nav_debug.py --replay --log tests/data/sitl/nav.csv \
  --truth tests/data/sitl/truth.csv
```

### Ubuntu 仿真记录（2026-11-28）

2026-11-28 在 Ubuntu 24.04.4 x86-64、PX4 v1.17.0、Gazebo Sim 8.10.0 上完成两次室内无 GNSS 双航点会话。均完成虚拟起飞、航点、悬停和降落，最终收到 `armed=0`、`landed=1`，启动器退出码为 0。上方带外部速度测试的命令对应 `build/linux-arena-velocity/`，耗时 50.7 s。导航在悬停中收到 0.2 m/s 和有效零速，分别验证断流超时与显式失效后回到位置保持。GUI 实时展示轨迹、真值、三轴速度、状态和日志。三个速度相关按钮另用本机 UDP 接收端核对了发包。当时的输出路径属于验证主机，以下归档说明列出可复核的部分。

- PX4 ULog 记录 2142 条光流和 2142 条下视测距样本。测距约 0.17–0.91 m。光流融合标志出现在 96.1% 的 estimator flag 记录中，光流 aid-source 的 `fused` 占 92.2%。
- 原始模拟 GNSS 上报 `fix_type=0` 和零卫星。EKF2 的 GNSS 位置、GNSS 速度和外部视觉融合标志全程为零。测距用于高度参考，气压和 IMU 也进入估计器。
- 以起飞阶段的共同时间对齐两份 CSV，航段中估计与真值的最大水平轨迹差约为 0.59 m。这是显示数据得到的近似差值，说明无 GNSS 场景仍有可见漂移。
- Linux 主机的 UDP 回环实测可用。Codex 受限运行环境会在创建 IPv4 UDP socket 时返回 `EPERM`。旧室内场地缺少 Gazebo 球面坐标，造成 NavSat 和磁力计无更新，表现为收到 MAVLink 心跳但没有可用位置。现有 Windows 记录缺少数据报或 socket 错误证据，无法确认其历史故障与上述现象是否同源。
- 默认 X500 的遥测还复现了局部原点高于地面的位置样本。适配器保留有符号的 ENU 高度，并在高度为负时清除可选的非负高度有效位。修复后，官方 X500 默认场景通过无界面的单航点闭环，30.6 s 后收到落地和解除解锁反馈。
- 已完成导航状态机、MAVLink 适配器和 UART 诊断入口共四项针对性 CTest。QGroundControl Linux 端及 SIH 替代入口未在本轮运行。

### 可复核的会话

2026-12-11 留存的仿真归档中有三对 CSV。下表按同一目录配对，行数不含表头。末状态取自 `nav.csv` 的最后一条记录，只描述这次运行。

| 原会话目录 | 导航行数 | 真值行数 | 末状态 | 末行 elapsed_ms |
|---|---:|---:|---|---:|
| `linux-arena-closed-loop` | 368 | 504 | `fault` | 36387 |
| `linux-default-x500-fixed` | 309 | 437 | `done` | 30573 |
| `sitl-logs/20261202-075925-844676` | 487 | 693 | `done` | 48150 |

仓库仅附上第二组的精简教学样本，包含[导航记录](../tests/data/sitl/nav.csv)和[真值记录](../tests/data/sitl/truth.csv)。两份 CSV 各自从第一条数据开始，每十条保留一条，再补上末行，共 32 和 45 条。精简样本仅用于离线回放，不能用来计算完整会话的峰值。其余两组保留在原归档中。第一组记录了失败，不能根据目录名将它记为成功。上文引用的 `linux-arena-velocity` 没有同名归档，约 0.59 m 沿用当时的仿真记录，本次未独立重算。随附样本无法复现这个数字。

上文的光流和测距来自 Gazebo 模型。实体传感器的融合情况和定位精度尚无对应结论。

## UAV-0 无桨台架遥测

UAV-0 是第一架实机。其余三架预留名称 UAV-1、UAV-2、UAV-3，各自记录串口和标定配置。UAV-0 的项目编号是 `0`，已观测到的 PX4 `sysid` 和 `compid` 都是 `1`。

| 项目 | UAV-0 已确认配置 |
|---|---|
| 飞控 | MicoAir743v2-AIO-35A，PX4，正面 UART3 & I2C1，串口功能为 GPS1，PX4 设备 `/dev/ttyS2` |
| 上位机 | Orange Pi ARM64 Linux、8 GB，GPIO UART0 M2，设备树 `serial@fd890000`，Linux 设备 `/dev/ttyS0`，`orangepi` 用户属于 `dialout` |
| 信号 | Orange Pi 第 8 脚 TX 接飞控 UART3 RX，第 10 脚 RX 接飞控 UART3 TX，两侧 GND 共地。Orange Pi 单独供电 |
| 串口 | 115200 baud、8N1、关闭流控。解析器兼容 MAVLink 1 和 2，台架已收到 MAVLink 1 |
| PX4 参数记录 | `GPS_1_CONFIG=0`、`GPS_2_CONFIG=0`、`MAV_2_CONFIG=201`、`MAV_2_MODE=2`（Onboard）、`MAV_2_RATE=0`、`MAV_2_FLOW_CTRL=0`、`MAV_2_FORWARD=0`、`SER_GPS1_BAUD` 对应 115200 |
| 光流通信 | 飞控 UART4（TELEM2、飞控 `/dev/ttyS3`） |

已有台架记录中，Orange Pi 在 12 秒内接收 35,399 字节、849 个合法帧和 12 条 PX4 `HEARTBEAT`。此前发送的 3 条 MAVLink 1 `PING` 均有匹配响应，往返 5.54–7.97 ms，回环帧数为 0。当时记录的板端临时路径为 `/tmp/rm-drone-nav-uart-link.njmuVu`。未上电时曾观测到异常接收，内核 TX 计数曾额外增加 3 字节，原因待定。

在 Ubuntu/Debian 系 Orange Pi 上，从仓库根目录使用 CMake 3.16+、C/C++ 工具链和现有 `mavlink/c_library_v2` 头文件构建探针。发行版工具包为 `build-essential` 和 `cmake`。将第一行的路径换成板端已有的 MAVLink 头文件目录。

```bash
MAVLINK_HEADERS=/absolute/path/to/c_library_v2
cmake -S . -B build/uav0-telemetry -DCMAKE_BUILD_TYPE=Release \
  -DNAV_ENABLE_PX4_MAVLINK=ON -DMAVLINK_INCLUDE_DIR="$MAVLINK_HEADERS"
cmake --build build/uav0-telemetry --target px4_uart_smoke --parallel 4
mkdir -p build/uav0-telemetry/logs
set -o pipefail
./build/uav0-telemetry/px4_uart_smoke --device /dev/ttyS0 --baud 115200 \
  --duration 12 | tee "build/uav0-telemetry/logs/uav0-$(date +%Y%m%d-%H%M%S).log"
```

对照日志中的 `HEARTBEAT`、`TX frames=0`、`PX4 system_status`、`IMU` 和 `FLIGHT_STATE`。已有日志显示 PX4 可识别、IMU 有效、`FlightState` 有效样本为 0。适配器在飞控为 `UNINIT`（`system_status=0`）时将融合状态标记为不健康，IMU 另行判断。现有记录无法确定飞控处于 `UNINIT` 的原因。该命令只启动台架遥测探针，飞控保持未解锁。2026-12-09 的 SSH 连接被拒绝，更新后的探针还待板端构建与运行。UAV-0 尚未进行实体飞行测试。

## 历史 C99 运行器（2026-10-16）

以下记录保留 2026-10-16 的验证范围，适用于 `platform/host/px4_sitl_runner.c`。该运行器当时完成了主机离线协议与组合路径验证。当前 Linux `nav_sitl` 的真实软件在环结果见上文。

### 1. 选型与边界

飞控型号已核对为 **MicoAir743v2-AIO-35A**（STM32H743VIH6、35 A 四合一电调），厂商给出的 PX4 target 是 `micoair_h743-v2`，并说明从 PX4 1.16.0 起进入官方支持。机上实际固件版本、构建哈希、参数和端口配置尚未读取；PX4 文档当前稳定版本也不能代替实机版本证据。

本阶段选择 MAVLink common 消息和官方生成的 C 头文件，而不是 MAVSDK、ROS 2 或自定义 `RMFC`：

- 协议层继续使用 C99、固定内存，不依赖宿主线程模型；
- PC 运行入口只在 `platform/host/` 使用 UDP；未来串口、ARM Linux 或 MCU 传输只需替换收发层；
- `RMFC` 保留为已有参考字节流，不与 MAVLink 并列成为 PX4 的正式运动输出；
- 不修改 FlightState、FlightCommand、任务状态机、规划器、视觉和末端制导公共契约。

第三方依赖记录：

| 项目 | 记录 |
|---|---|
| 来源 | `https://github.com/mavlink/c_library_v2.git` |
| 验证版本 | commit `8c63a49fe35aead7f9ef14031381c5e076ff743a`（由 mavlink definitions `2e2b6af99084e4fde9bb304c84bb9253a1a98b6f` 生成） |
| 许可证 | 官方 MAVLink 开发文档声明生成的 C 头文件为 MIT；生成器本身为 LGPLv3 |
| 引入方式 | 不 vendoring；通过 `MAVLINK_INCLUDE_DIR` 指向独立 checkout，仅在 `NAV_ENABLE_PX4_MAVLINK=ON` 时参与构建 |
| 本地修改 | 无 |
| 移除方式 | 关闭 CMake 选项并删除本地 `build/deps/c_library_v2`；默认 84 项构建与测试不依赖它 |

### 2. 唯一数据与控制路径

状态路径：

```text
PX4 MAVLink UDP 字节流
  → 官方 mavlink_parse_char
  → px4_mavlink_ingest
  → FcuStateSnapshot（已完成 NED/FRD → 导航 z-up/FLU）
  → fcu_state_to_flight_state
  → nav_flight_state_read
  → NavApp / NavRuntimeConfig.flight_state_source=EXTERNAL
  → NavState（跳过内部惯性估计器）
```

控制路径：

```text
NavRuntime / CtrlOutput.velocity_cmd
  → NavApp::FcuMotionAuthorization（唯一最终主机授权）
  → FcuSetpoint（velocity + yaw 或 yaw-rate、local z-up、TTL）
  → nav_fcu_setpoint_write
  → px4_mavlink_make_velocity_setpoint
  → SET_POSITION_TARGET_LOCAL_NED
  → PX4 Offboard 接收端
```

适配器不生产第二条任务级速度，不递增 `motion_authorization_sequence`。运行器只把命令行中的一次明确授权决定在任务首次进入运动状态时提交；状态失效撤销后不会自动制造新序号。模式切换和解锁请求是 PX4 控制生命周期命令，不是另一条速度链。

### 3. 状态输入契约

适配器消费：

- `HEARTBEAT`：确认 `MAV_AUTOPILOT_PX4`，锁定首个匹配的 system ID（或配置的固定 ID），读取 armed 位、`custom_mode` 主模式和系统状态；同一进程不自动切换到第二个 PX4；
- `LOCAL_POSITION_NED`：PX4 EKF 局部位置与速度；
- `ATTITUDE_QUATERNION`：WXYZ、FRD body 到 NED earth 的姿态及体轴角速度；
- `HIGHRES_IMU`：仅在 X/Y/Z 加速度更新位齐全且数值有限时作为碰撞检测所需原始比力；
- `ESTIMATOR_STATUS`：一旦收到，就要求持续新鲜且姿态、水平/垂直速度、水平位置、高度有效；
- `EXTENDED_SYS_STATE`：记录 landed state；
- `COMMAND_ACK`：记录最近命令和结果，不能把“已发送”冒充“已接受”。

默认健康门限为 heartbeat 1500 ms、融合状态 200 ms、IMU 100 ms。状态有效还要求 heartbeat system status 为 `STANDBY` 或 `ACTIVE`。PX4 boot time 回退会按重启处理，清除已经拼装的状态，等待位置、姿态和 IMU 分别重新到达。非 PX4 heartbeat、错误 system ID、非有限向量、畸形四元数和缺少更新位的 IMU 均拒绝。

`FlightState.timestamp_ms` 使用导航主机的本地单调接收时间，取位置和姿态两项中较旧者，用于实际超时判断；PX4 `time_boot_ms` 保留在 `FcuStateSnapshot.source_timestamp_ms` 作来源诊断。当前没有 TIMESYNC，因此不伪装成已完成跨机时钟同步。

### 4. 坐标和航向

本阶段固定的 **SITL 配置** 为：

- PX4 local NED：+X 北、+Y 东、+Z 下；PX4 body 为 FRD；
- 导航 local z-up：+X 东、+Y 北、+Z 上；内部 body 为 FLU；
- `nav = (ned.y, ned.x, -ned.z)`；角速度和 IMU 由 FRD 转为 `(x, -y, -z)`；
- PX4 WXYZ `FRD→NED` 四元数与两个固定旋转复合，得到内部 WXYZ `FLU→nav`；
- 导航 yaw=0 指向东，对应 PX4 NED yaw=+π/2；z 轴 yaw-rate 符号反向。

导航原点直接等同 PX4 EKF local origin。这个选择只用于当前 SITL；它不证明真实场地东/北、起飞点、机头零向和任务 +X 已对齐。实机前必须标定场地到 PX4 local frame 的平移/偏航关系，不能只依据“都是 z-up”省略水平对齐。

### 5. 控制、Offboard 与失效

已授权速度包映射为 `SET_POSITION_TARGET_LOCAL_NED`：位置和加速度位忽略，速度三轴有效，yaw 与 yaw-rate 二选一。消息时间由最新 PX4 boot time 加本地接收后的经过时间估算，避免直接把 PC 启动时钟填成 PX4 boot clock。NaN/Inf、过期、错误 frame 或模式组合在编码前拒绝。

主机运行器按 100 Hz 调用 NavApp，并采用以下顺序：

1. 连续发送有效 setpoint 至少 1.1 s；
2. 请求 PX4 `OFFBOARD`，并从 heartbeat 确认主模式；
3. 只有显式给出 `--arm` 时才发送解锁请求；
4. 分别记录主机授权、setpoint 发送、Offboard heartbeat 和 armed heartbeat；
5. 授权撤销时停止发送运动 setpoint，并请求 `POSCTL` 退出 Offboard；链路已断时只能依赖以后实测和配置的 PX4 Offboard-loss 行为。

官方要求 MAVLink Offboard setpoint 持续高于 2 Hz，并在切入前持续发送至少 1 s；失流超过 `COM_OF_LOSS_T` 后的动作由 PX4 与 `COM_OBL_RC_ACT` 等参数决定。本代码的“禁用”表示主机协议层不再授权/发送运动目标，并主动请求退出模式；它不等于 PX4 已悬停、降落、停桨或执行 Failsafe。`COMMAND_ACK` 也只证明命令处理结果，不证明飞行器已经达到目标状态。

### 6. 构建和运行

默认构建不需要 MAVLink。可选构建示例：

```powershell
git clone https://github.com/mavlink/c_library_v2.git build/deps/c_library_v2
git -C build/deps/c_library_v2 checkout 8c63a49fe35aead7f9ef14031381c5e076ff743a
cmake -S . -B build/px4 -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug -DNAV_WARNINGS_AS_ERRORS=ON -DNAV_ENABLE_PX4_MAVLINK=ON -DMAVLINK_INCLUDE_DIR="$PWD/build/deps/c_library_v2"
cmake --build build/px4 --parallel 4
cmake -E chdir build/px4 ctest --output-on-failure
```

运行器硬编码只绑定/接受 IPv4 loopback，且必须同时给出三个显式安全开关；它不能用于实体飞控：

```powershell
.\build\px4\px4_sitl_runner.exe --sitl --authorize-motion --arm --duration-s 30 --log build\px4\px4_sitl.csv
```

PX4 SITL 应把 Offboard MAVLink UDP 数据发到 `127.0.0.1:14540`；端口被占用时可用 `--port`，并同步修改 SITL 端。运行器配置低速场景：起飞到 1.0 m，以不高于 0.5 m/s 前往导航坐标 `(1,0,1)`，随后在该点保持；不含目标观测或撞击动作。退出或授权丢失时发送一次/重试 POSCTL 请求，但必须从 heartbeat、ACK 和飞行日志确认 PX4 的真实结果。

Linux 可选构建还提供独立的 `px4_uart_smoke`。它默认只接收并统计真实串口上的 MAVLink 字节；只有显式给出 `--send-heartbeat` 或 `--send-ping` 时才发送对应的无运动语义消息。该工具不运行 NavRuntime/NavApp，也没有解锁、模式切换、COMMAND_LONG、setpoint、trajectory、actuator 或 motor 发送路径。使用前必须确认物理针脚、device-tree mux、Linux 设备、权限、波特率、PX4 MAVLink instance、共地和无桨状态，详见 [`tools/px4_uart_smoke/README.md`](../tools/px4_uart_smoke/README.md)。不同版本的测试清单以实际配置目录中的 `ctest -N` 为准。

CSV 以 100 Hz 记录状态年龄/采样时刻、主机授权、setpoint 计数、Offboard/armed 反馈、ACK、位置、实际速度、命令速度、航点误差和任务状态。状态接收频率可由 `state_sample_ms` 的变化计算，控制频率可由 `setpoints_sent` 计算，命令—速度响应延迟可从同一日志离线估计。

### 7. 已验证与未验证

主机离线测试已覆盖：

- NED→z-up、FRD→FLU、WXYZ 姿态、yaw/yaw-rate 符号；
- 非有限位置、畸形四元数、状态/IMU/heartbeat 过期、估计健康失效与 PX4 boot time 回退；
- velocity+yaw/yaw-rate type mask、命令 TTL、模式不匹配、禁用状态和 MAVLink 线格式解析；
- Offboard/POSCTL/arm/消息间隔命令及拒绝 ACK 记录；
- `PX4消息→FlightState→NavApp→授权门→FcuSetpoint→MAVLink` 组合路径；
- 定位失效撤权、恢复但旧授权序号仍无运动、新授权序号后非目标航点任务恢复；
- 原有 84 项默认 CTest 与 SIL 不依赖 MAVLink，构建默认行为不变。

尚未验证：

- PX4 SITL 是否接受本运行器的模式/解锁请求并实际起飞、悬停和到达航点；
- 实际状态/控制频率、跟踪误差、响应延迟、ACK 顺序、模式拒绝、通信中断和 Offboard-loss 行为；
- `ESTIMATOR_STATUS` 与 `HIGHRES_IMU` 在目标 PX4 版本/stream 配置中的可用性；
- 实机串口/USB、电平、波特率、MAVLink signing、时钟同步、飞控参数和 Failsafe；
- MicoAir743v2-AIO-35A 上的实际固件版本、板级端口映射和无桨/HIL/飞行行为。

### 8. 阶段判定和后续门槛

| 项目 | 判定 | 证据/缺口 |
|---|---|---|
| MAVLink C99 状态/指令适配 | `Go（L1）` | 严格警告构建、官方消息线格式和组合路径测试通过 |
| PC loopback SITL 运行入口 | `Implemented / 未验证` | 可编译且安全参数/loopback 门生效；没有 PX4 进程可连接 |
| PX4 SITL 最小飞行闭环 | `Modify` | 本机缺少 WSL/PX4/Docker，未产生 PX4 日志或飞行轨迹 |
| HIL/实体飞控 | `Stop` | 本阶段明确禁止；需先完成 SITL、参数审查和无桨台架 |

下一轮进入 TargetObservation 前，建议先保留本适配器的固定坐标/时间配置，取得一次真实 PX4 SITL 低速闭环日志，并确认视觉输出的坐标系能够转换到同一导航 local frame、采样时间可映射到主机单调时钟、丢失语义明确。固定目标真值只能作为 SITL 场景配置，不能冒充已经完成外部视觉协议。

### 9. 官方依据

- [PX4 Offboard Mode](https://docs.px4.io/main/en/flight_modes/offboard.html)
- [PX4 Windows/WSL 开发环境](https://docs.px4.io/main/en/dev_setup/dev_env_windows_wsl.html)
- [MAVLink Common Message Set](https://mavlink.io/en/messages/common.html)
- [MAVLink C generated headers](https://github.com/mavlink/c_library_v2)
- [MicoAir743v2-AIO-35A 官方手册](https://micoair.cn/en/docs/flight-controller/micoair743-aio-series/micoair743v2-aio-35a-manual)
