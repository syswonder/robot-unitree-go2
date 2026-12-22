# Go2 室内建图与多点导航

只需克隆 [robot-unitree-go2](https://github.com/syswonder/robot-unitree-go2)。在有 ROS 2 Humble 的电脑上运行 `./go2 setup`，即可准备配套的 Robonix、建图、导航和点云转换服务。先用 `./go2 demo` 走一遍室内示例，再接自己的机器狗。**不用另外写导航算法，也不用从别人电脑拷地图、工作区或启动脚本。**

| 现在想做什么 | 从哪里开始 |
| --- | --- |
| 没有机器狗，先验收整套软件 | [首次安装与示例](#首次安装与示例) |
| 用手柄从零建图，回退、续建或只重扫一块 | [实机建图](#实机建图) |
| 给自己的走廊取名、预览路线 | [记录目标与预览](#记录目标与预览) |
| 在现场监督下走多个目标点 | [执行与停车](#执行与停车) |
| 接任务系统，查版本或复现问题 | [服务与任务接口](#服务与任务接口) · [排查与证据](#排查与证据) |

## 首次安装与示例

使用普通用户和可写的本地目录。下列命令不连接实机。第一次构建需要访问 GitHub、Rust 和 Python 软件源。`setup` 不会用 sudo 改系统依赖、改网卡或启动底盘。

```bash
git clone https://github.com/syswonder/robot-unitree-go2.git
cd robot-unitree-go2
./go2 test
./go2 doctor
./go2 setup
./go2 demo
```

**验收方法**　示例在独立网络和 ROS 环境中生成房间、墙、隔断和柜子的合成传感器数据。实际运行点云转换、SLAM 建图、保存、重启定位、Nav2 规划和 Robonix 导航服务。顺序为入口 → 转角 → 房间。看到 `SIMULATION PASS` 后，打开终端里的 `file:///…/navigation/route.html`，点目标高亮路径，再点恢复全览。`navigation/events.jsonl` 保存每次请求和到达回执。预览长度是规划值，执行时会重算。底盘由进程内的仿真对象代替，整个示例不连接真机，不能据此验收实机。

### 主机准备

在 Ubuntu 22.04 x86_64、系统 Python 3.10、ROS 2 Humble 上验证。建议新开终端，避免叠加旧 ROS、Conda 和其他部署环境。请先安装 [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、[Rust stable](https://rustup.rs/) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，确保 `cargo`、`rustc`、`uv` 都在 PATH。`./go2 test` 只依赖系统 Python 和 PyYAML，缺 NumPy 时会跳过相应数据测试。

已配置 ROS 软件源的 Ubuntu 主机可按需补齐以下依赖。`doctor` 会列出主要缺项，首次运行提示尚未构建属正常。

```bash
sudo apt install git build-essential cmake pkg-config libssl-dev protobuf-compiler \
  python3-colcon-common-extensions python3-yaml python3-numpy python3-pil \
  libceres-dev libeigen3-dev libsuitesparse-dev liblapack-dev libboost-serialization-dev \
  libboost-thread-dev libboost-filesystem-dev libboost-system-dev libtbb-dev qtbase5-dev \
  bubblewrap ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan ros-humble-imu-filter-madgwick \
  ros-humble-rtabmap-ros ros-humble-tf2-sensor-msgs ros-humble-robot-state-publisher
```

- 地图服务的位姿图工具要求系统中的 `slam_toolbox` **2.6.10**。原生构建还会检查 RTAB-Map 等包，本配置选择 `slam_toolbox` 建图、AMCL 定位。无需 Docker、显卡或大模型密钥。实机校时另用 `ip`、`tcpdump` 和桌面授权工具 `pkexec`。
- `setup` 只初始化缺失的 Unitree 两个子模块。其他服务版本见 [sources.json](sources.json)。仅对私有构建副本应用 [适配补丁](patches/)，保留已有工作目录。若本地 Unitree 子模块版本不同，会提示实际版本，不会强行切换。建议用全新克隆复现实验。
- 修改代码或更新提交后，先停掉当前部署再运行 `./go2 setup`。默认使用 `~/.local/share/robonix/go2-indoor`。多个克隆可各自设置 `GO2_INDOOR_HOME` 为独立的绝对路径，两个终端保持一致。请放在家目录下，避免在 `/tmp`、只读目录或含空格的路径中构建。
- 已有本地镜像时可用 `./go2 setup --sources /path/to/mirrors`，镜像按 `sources.json` 的相对目录名存放并包含指定提交。仍需 Unitree 子模块和 Cargo、uv 依赖缓存。内存紧张可用 `CMAKE_BUILD_PARALLEL_LEVEL=2 ./go2 setup`。

### 复测地图功能

```bash
./go2 demo --full
```

完整示例比普通示例多运行几分钟。它使用相同的服务和网页接口，等自动检查点保存，再做一个较新的保存点，回退到先前的自动检查点。在入口重新定位后向拐角后方扩图，随后用多边形选择一块区域，在框外定位、进入选区重扫新增的柜子，最后在更新后的地图上跑同一条三点路线。原图、续建图和更新图分别保存为 `demo_room`、`demo_extended` 和 `demo_updated`。检查点编号、框内新扫描数及各点回执会打印在终端。仿真网络与宿主机隔离，运行时无需打开网页。

## 实机建图

[实机安全说明](../../docs/SAFETY.md) 适用于以下所有步骤。当前配置面向专网直连工作站、符合本仓库话题约定的 Go2、MID-360、雷达里程计和 SportModeState。先核实专网、传感器来源、安装位姿、坐标变换、控制权、手柄接管和急停。不同传感器、模式或固件要先做只读核对。启动不会让机器人起立或自动行走。

**终端 A**　进入仓库，选择已确认的 Go2 专用网卡。可用 `ip -br address` 查看网卡名称。只读检查需能收到机器人数据。

```bash
read -rp "Go2 专网网卡名 " GO2_NETWORK_INTERFACE
export GO2_NETWORK_INTERFACE
./go2 inspect
./go2 calibrate
```

`inspect` 读取约 8 秒，显示模式、原始状态标记、步态和样本数。`calibrate` 通过已有只读工具收集约 30 秒发布者身份和 75 秒时间样本，可能弹出系统抓包授权窗口。检查结果后按提示决定是否接受本次时间修正。它只修正私有数据副本，不修改系统时间、网络或运动许可。校时文件有效期一小时。更换机器人、重连后发布者变化或校时过期时重新执行。没有有效数据时先看终端指出的日志，避免使用别人的校时文件。

在终端 A 输入**本机只读核验过**的状态值。标记有多个时用英文逗号分开。手柄在站立和行走时可能出现不同的数值，未识别的标记需先核对固件与状态含义。特定机型的历史值不应作为通用默认值。

```bash
read -rp "本机核实的模式 " GO2_ALLOWED_MODES
read -rp "本机核实的状态标记 " GO2_ALLOWED_STATE_MARKERS
export GO2_ALLOWED_MODES GO2_ALLOWED_STATE_MARKERS
./go2 mapping
```

打开 [本机建图网页](http://127.0.0.1:8091)。确认扫描和位姿持续更新，用原厂手柄行走。保存前在拐角、门口核对墙线与走廊方向。完成后点 **Save**，输入新地图 ID，如 `floor1`，确认保存成功。用 Ctrl+C 结束终端 A 中的前台部署，等待关停完成再换模式。地图 ID 用英文字母或数字开头，可含 `-`、`_` 和 `.`，目标点名称可以使用中文。

| 目的 | 怎么操作 | 怎样确认 |
| --- | --- | --- |
| 从早先状态重新建 | 打开 **Checkpoints**，选较早的正常快照并回退。必要时切换到全部历史。把狗放在该快照已知的空地上，确认位置并点 **Robot ready: localize and resume mapping** | 预览期间没有经过验证的实时位姿。恢复到建图模式、激光对齐后再走。手动保存点用 **Save checkpoint now** |
| 从另一处续建 | 结束前一次部署。把狗放在已保存地图的已知区域，运行 `./go2 continue floor1` | 等全局重定位完成，核对位置和朝向，再进入未建区域。用新 ID 另存。无需选择检查点 |
| 局部更新 | 在手柄建图模式打开 **Maps → Local rebuild**，选源图，圈出局部并闭合，点 **Prepare local rebuild**。把狗放到选区外保留的已知空地，确认后点 **Localize and start rebuilding** | 先定位，再实际进入框内重扫，另存新图。框外的远距离观察可能无法保存。避免截断唯一走廊，若报图不连通则缩小或调整选区 |

默认每增加 30 m² 且距上次保存至少 25 秒时触发自动检查点，有覆盖数据时另有 60 秒周期策略。滚动保留 15 个。检查点用于恢复建图进度，导航请使用明确保存过的地图。参数见 [settings.yaml](settings.yaml)。

## 记录目标与预览

**终端 A**　手柄建图关停后，将 Go2 放在地图覆盖范围内，运行 `./go2 navigation floor1`。此时可以定位、记录目标、检查规划，底盘自动运动关闭。核对网页里激光是否贴合墙面，尤其注意相似走廊、掉头后的位置和朝向。若有多个可能位置，请在网页完成位置核对再继续。

**终端 B**　另开终端，进入同一克隆，用相同的 `GO2_INDOOR_HOME` 和专网网卡。以下三个名字仅作示例，每走到一个实际目标位置停稳后才执行对应的 `mark`，不要在原地一次录三个。

```bash
read -rp "与终端 A 相同的专网网卡名 " GO2_NETWORK_INTERFACE
export GO2_NETWORK_INTERFACE
./go2 status
./go2 mark floor1 入口
# 手柄移动到下一处，停稳后再记
./go2 mark floor1 转角
# 手柄移到房间并停稳
./go2 mark floor1 房间
./go2 list floor1
```

- 也可以在定位完成后用 `./go2 mark floor1 名称 X Y YAW` 记录核实过的地图坐标。`X Y` 单位为米，`YAW` 单位为弧度。参数相对 `map` 坐标系。重记同名点会保留历史，使用最后一条。
- `./go2 status` 应显示正确的地图、`localization` 为 `ready` 及可信的实时位姿。地图另存后，使用新 ID 并重新核对目标位置。
- 回到希望的出发点后，运行 `./go2 plan floor1 入口 转角 房间`。可调整顺序、重复地标、只选一站或最后再回入口。只规划时**不会使能底盘**。预览第一段从当前位置出发，之后从上一站规划到下一站。打开输出的 `route.html` 检查路线是否穿墙、走错走廊或经过临时封闭区域。

## 执行与停车

仅用于已按 [实机流程](../../docs/SAFETY.md) 完成适配的同型机器人。现场需要专人全程随行、可立即用原厂手柄接管和急停。确认无充电线、站稳、转弯及所选路线畅通。先选一个近点试走，确认到点停车后再测试多点。请勿把运动授权保存在启动文件中。

1. 终端 A 先用 Ctrl+C 结束只定位的部署。保留本次已核验的网卡、模式、状态标记和校时。当前受控多点配置使用一个实测模式及经典步态标记集合 `100,2010`，执行时要求 `2010`。这两个值只是该适配所支持的条件，遇到不同固件或未知值请查清后再适配，不能靠照抄数值放行。
2. 只有操作员完成上述确认后，才在终端 A 临时开启受监督的部署。按提示分别输入 `I_UNDERSTAND_GO2_CAN_MOVE` 和 `I_APPROVE_GO2_STAGED_NAV2_MOTION`。启动时底盘仍为 `DISARMED`。

```bash
(
  export GO2_OPERATOR_PRESENT=1 GO2_ALLOW_MOTION=1
  read -rp "确认理解底盘可能运动 " GO2_SAFETY_ACK
  read -rp "确认本次现场监督导航 " GO2_STAGED_NAV2_RUNTIME_ACK
  export GO2_SAFETY_ACK GO2_STAGED_NAV2_RUNTIME_ACK
  ./go2 navigation floor1 --supervised
)
```

3. 终端 B 再看一次 `./go2 status`，重新预览并核对现在的位置和路线。以下 **`--execute` 会请求底盘运动**，仅执行已现场确认的范围。假设第一个近点叫「入口」，单点命令为 `./go2 plan floor1 入口 --execute`。确认停车、步态和后段路况后，可用 `./go2 plan floor1 转角 房间 --execute` 串联余下两点。
4. 正常取消可在终端 B 输入 `stop` 后回车，或按 Ctrl+C。紧急时优先使用原厂急停，核对停稳并保留日志。结束后在终端 A 按 Ctrl+C 等待关停。不要在另一个终端手动发速度或并发下发其他导航任务。

每段从实际位姿重新规划，上一站收到对应任务的 `SUCCEEDED` 才继续。停止、取消、超时、定位丢失或换图会中止后续派发，并尝试解除本次控制和取消本次未完成的导航。默认每点 360 秒，可用 `--leg-timeout 秒数` 调整。状态不明时先现场确认，恢复后仅选择剩余点重新预览。

默认导航速度请求上限为 0.15 m/s（0.30 m/s 的 50%），底盘转速上限 0.40 rad/s。点间暂停仅在显式启用的受监督配置、控制有效且零速输入新鲜时保持经典步态。看门狗、故障、解除控制和退出仍走停止路径。激光参与避障，D435i 不参与本配置的代价地图。

## 服务与任务接口

| 层次 | 代码 | 做什么 |
| --- | --- | --- |
| 实机适配 | 本仓库 `go2_chassis`、`go2_sensors`、`go2_description` | 接入底盘、雷达、里程计和坐标系，保留手柄接管与看门狗 |
| 点云转换 | [service-pcld2lscan-rbnx](https://github.com/syswonder/service-pcld2lscan-rbnx) | 从校时后的点云生成激光扫描 |
| 建图定位 | [robonix.service.mapping](https://github.com/syswonder/service-map-rbnx)，实例 `mapping` | 建图、检查点、增量、局部重建、定位和网页 |
| 导航 | [robonix.service.navigation](https://github.com/syswonder/service-navigation-rbnx)，实例 `nav2` | Nav2 单目标规划与执行，提供开始、查询和取消接口 |
| 多点任务 | [route.py](route.py) 和 [staged_nav.py](staged_nav.py) | 目标名称转为本地图坐标，按顺序调用导航服务，逐点核对结果 |

同学做任务测试可以直接在已启动的部署上调用 `./go2 plan 地图ID 点1 点2 点3`。规划通过后按现场流程决定是否追加 `--execute`。进程返回 0 表示所请求的**规划或执行**完成，130 表示操作员中断，其他非零值表示未完成。以本次 `events.jsonl` 中的 `route_complete` 核对实际执行，`preview_complete` 只表示规划完成。需要接已有任务框架时，应保留单一派发者，参考 `staged_nav.py` 中的 Atlas 服务发现、任务 ID 和取消处理。预览调用 Nav2 规划动作，不下发运动。

这条坐标路线无需单独安装语义导航技能或 Robonix Client。原有的 `semantic_navigation` 用于将中文语义任务对应到已验证地标，有独立的地标和语音配置，见[根目录说明](../../README.md)。新配置提供本机 `client_gateway`，没有打开网页底盘遥控。`mark` 的点表只供当前路线工具使用。

## 排查与证据

- `./go2 versions` 打印当前 Go2 提交及配套源码的完整版本。`./go2 doctor` 只查主机工具与构建结果。`./go2 status` 查看运行中的地图、位姿、建图面积和最近的检查点。
- 首次编译失败先看最早的缺项。内存不足时降低并发。网络受限可用本地镜像。若系统不允许 Bubblewrap 创建命名空间，请使用支持用户命名空间的工作站，保留示例与实机的隔离。
- 网页没有数据时，检查终端 A 打印的目录中的 `identity.log`、`stamp.log`、`state.log`、`cloud.log`、`rbnx.log`。校时证据在本仓库 `logs/go2-readonly/`。不要同时运行两个部署占用相同的网页、Atlas 或 ROS 资源。
- 位置异常时停下，核对网页激光与墙线、地图 ID、定位状态和实际朝向。路线中断后不要盲目重试。若某段走廊已弯曲，可先回到形变之前的检查点，或从正常源图选择局部重建。
- 默认数据目录下，`state/maps/` 保存地图，`state/checkpoints/` 保存检查点，`state/waypoints/` 保存各图点表，`runs/` 保存启动清单和日志，`routes/` 保存路线记录和预览，`demos/` 保存隔离示例。地图、点表、预览、网络证据和运行清单可能包含现场信息，请勿直接上传。
- [适配补丁](patches/) 针对 [固定提交](sources.json) 生成，修改日期 2026-12-22。修改包括原生服务启动关停、Go2 建图转向与续建参考匹配、扫描补充、导航栅格和受监督零速处理。只对建图补充近期扫描中的缺失方向，实时有效观测优先。导航的实时激光保持独立。补丁保留各上游文件的版权与许可证，建图服务为 MulanPSL-2.0，导航和点云转换服务为 Apache-2.0，slam_toolbox / Karto 参见[上游声明和各文件头](../../THIRD_PARTY.md#optional-indoor-profile)。全部在本机构建，不在此分发上游二进制。
