# Robonix deployment for Unitree Go2

This repository adapts a Unitree Go2 to Robonix and Nav2 using only the
high-level Unitree Sport service. It standardizes chassis odometry, IMU,
onboard lidar and video; supplies the Go2 model/TF tree; configures RTAB-Map
and Nav2; maps Chinese semantic landmark names to verified map poses; and
provides loopback-only Client, Scene, Mapping and dashboard operator pages.

All non-DDS control/capability/audio/dashboard listeners are loopback-only.
Scene and Mapping administration remain unavailable on public interfaces;
remote viewing uses an authenticated SSH tunnel.

## Indoor mapping and multi-goal navigation · 室内建图与多点导航

**[中文部署与实机操作指南](deploy/indoor/README.md)** · 克隆这个仓库即可准备配套服务。
先用隔离示例复现建图、自动检查点回退、换位置续建、局部重扫和多点导航，再连接自己的 Go2。

On an Ubuntu 22.04 workstation with ROS 2 Humble and the
[build prerequisites](deploy/indoor/README.md#主机准备), run from a fresh clone:

```bash
./go2 test
./go2 doctor
./go2 setup
./go2 demo           # Map, save, relocalize, preview and navigate to three stops
./go2 demo --full    # Also restore a checkpoint, extend and rebuild a region
```

The indoor profile stages pinned Robonix, scan conversion, **robonix.service.mapping**
and **robonix.service.navigation** sources in a private build. Both demos run the
real mapping and navigation services with synthetic observations in an isolated
network. No robot is needed. For your own site, see the
[hardware steps](deploy/indoor/README.md#实机建图) and [safety guide](docs/SAFETY.md).
Record named map poses with `./go2 mark`. Use `./go2 plan` to preview an ordered
route without enabling motion. This coordinate workflow does not require the
optional semantic skill.

### Robonix Client · 文字与语音导航

已按上面的命令部署过，可以继续使用原来的地图、目标点和命令行。需要在 Client 中说话或打字时，在同一个克隆中更新到最新 `main`，停止旧部署，再按[中文 Client 指南](deploy/indoor/README.md#用-client-说话或打字导航)开启可选组件。

```bash
./go2 doctor --client       # Also check Python 3.11+ and PortAudio
./go2 setup --client        # Includes the regular indoor setup
./go2 demo --interactive    # Open the two printed local URLs for chat and map
./go2 demo --full --client  # Optional automated end-to-end simulation
```

Try “去房间” for one destination, “依次去入口、转角和房间” for three
arrivals, or “经过入口和转角，最后到房间” for one continuous Nav2 action.
Text and voice use the same saved names as `./go2 mark`. Prefix a request with
“预览” to plan only. On the robot, `./go2 navigation MAP --client` starts in
preview mode. Use `./go2 client` in a second terminal. Only the existing
[attended procedure](deploy/indoor/README.md#执行与停车) enables execution.
The indoor Pilot is scoped to navigation and leaves the following standalone
semantic deployment unchanged.

受监督的室内导航默认[按需恢复经典步态](deploy/indoor/README.md#经典步态)。命令行、文字和语音共用同一套逻辑。只预览、手柄建图和启动服务都不会切换步态。升级后请重新构建底盘组件，原地图和点表可以继续用。

## Semantic voice navigation

The supported semantic task shape is:

> “请带我去<已验证地标>” / “请带我回到地图起点”

The production path is:

```text
Chinese speech -> Robonix ASR/Liaison/Pilot
-> semantic_navigation.navigate_landmark("<verified landmark>")
-> verified pose in the active saved map
-> Robonix navigation service -> Nav2 NavigateToPose
-> guarded /cmd_vel -> Go2 chassis adapter -> Unitree SportClient
```

Motion is **off by default** and boot never arms the chassis. No posture or
low-level motor API is implemented. Read [docs/SAFETY.md](docs/SAFETY.md)
before connecting hardware.

On 2026-07-31, the supervised reference deployment completed a real Chinese
Client voice request to a long-distance mapped target and a Client-dispatched
autonomous return. Stop, cancel, watchdog and remote takeover remained in the
control path. See the
[supervised full-stack validation note](docs/reports/2026-07-31/README.md).

Publisher ownership is explicit. `GO2_RUNTIME_PLACEMENT=workstation-local`
keeps the existing all-on-workstation behavior. The reviewed split profiles
are `workstation-full-nx-sensors` (NX runs `--sensors-only --camera`) and
`workstation-ui-nx-full` (NX runs its full read-only profile with `--camera`,
while the workstation starts only the telemetry UI). Every start performs a
bounded, read-only publisher-count preflight for camera, lidar/IMU, odometry
and `/tf_static`; a missing or duplicate owner stops startup.

An additional default-disabled
`workstation-full-nomotion-corrected` commissioning profile can qualify one
reviewed fixed source-clock offset and expose only private corrected state,
MID-360 IMU/cloud and lidar-odometry copies. It cannot authorize motion,
cannot satisfy canonical chassis `/odom`, and is not a navigation acceptance
result. A local generator derives the offset and four exact writer GIDs from
same-session read-only evidence; a long-lived graph monitor keeps those GIDs
bound throughout the run. See
[the no-motion timestamp correction contract](docs/WORKSTATION_NOMOTION_TIMESTAMP_CORRECTION.md).

## Clone and inspect safely

For Hub downloads and Console's “directory not found” diagnostics, see
[Console installation and portable paths](docs/CONSOLE_INSTALL.md).

```bash
git clone --recursive https://github.com/syswonder/robot-unitree-go2.git
cd robot-unitree-go2
git submodule update --init --recursive
./scripts/validate_offline.sh
```

The validation command is offline: it does not initialize ROS/DDS, start a
Unitree SDK client or contact hardware. See
[known upstream and commissioning limits](docs/KNOWN_LIMITATIONS.md) before
attempting a build or boot.

To inspect the deterministic Chinese voice-to-dashboard contract proof by
itself, run:

```bash
bash scripts/demo_offline_voice_e2e.sh
```

This command uses fixed in-memory ASR, Pilot and navigation fixtures together
with the real map-lifecycle guard, landmark resolver, semantic run registry and
dashboard state. It opens no ROS graph or network socket and has no publisher
or motion API. A pass proves interface wiring only, not physical navigation.

Gate 2 has a separate localhost-only rosbag harness:

```bash
bash scripts/gate2_replay_acceptance.sh
```

With no real capture/map or ROS navigation dependencies it deliberately
returns `SKIP` (exit 77). Its checked-in evaluator fixture deliberately returns
`FIXTURE_ONLY` (exit 77). A real `PASS` requires all measured Mapping/Nav2,
costmap, TF, cancel, sensor-loss stop and simultaneous UI checks described in
[the Gate 2 runbook](docs/GATE2_REPLAY_ACCEPTANCE.md); the harness never starts
the Unitree transport or connects to a physical Go2 interface.

## What is ready without hardware

- Deployment/Catalog manifests and Soma robot model.
- Pinned official `unitree_ros2` and `unitree_sdk2` git submodules; Unitree
  motion examples are never built or run by this repository.
- Official Go2 model assets with a `base_link` navigation root.
- Fail-closed chassis and sensor adapters with process isolation.
- Conservative RTAB-Map/Nav2 configuration and non-spinning recovery tree.
- Deterministic Chinese landmark resolver and exact-phrase tests.
- Read-only UI for image, lidar, map, pose, odometry and task state.
- Static and offline unit tests; no test publishes a velocity command.

## Hardware-dependent gates

The operator must identify the dedicated wired NIC, verify the real Go2 topic
names/QoS/frames, measure sensor extrinsics, create/load the laboratory map,
and save a verified approach pose in
`config/semantic_landmarks.local.yaml`, including the exact `(map_id,
generation)` from the mapping lifecycle while it is in localization mode.
Until those checks pass on a particular deployment, semantic navigation rejects
the target and motion remains disarmed. Passing them on the supervised reference
Go2 does not authorize another robot or site automatically.

See [docs/HARDWARE_CHECKLIST.md](docs/HARDWARE_CHECKLIST.md) for the exact
operator steps and [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) for build/start
commands.

## MuJoCo body onboarding resources

See [sim/onboarding](sim/onboarding/README.md) for pinned official Go2 model
downloads, asset/joint checks and the simulation handoff contract. These tools
do not start a robot or change the physical deployment. They are an onboarding
kit, not a completed walking simulator or a separately registered deployment.

## Go2 Client voice sport actions

The reusable [Go2 sport-action Skill](packages/go2_sport_actions/README.md)
registers seven independent Unitree-prefixed Skills in one package, with
execute/status/cancel capabilities: greeting, stretching, New Year greeting,
lie-down/stand-up, random dancing, handstand, and short handstand walking.
The dance Skill samples either of two physically observed routines; all eight
underlying motion plans retain their accepted parameters. Seven wrappers share
one action-runtime Service, not seven competing chassis controllers.
The [dedicated deployment](deploy/sport-actions/README.md) reuses the existing
chassis SDK daemon and runs separately from navigation/following. Normal boot
does not arm motion. The standalone skill package is published at
[syswonder/skill-unitree-go2-sport-actions-rbnx](https://github.com/syswonder/skill-unitree-go2-sport-actions-rbnx).

## Licenses

Integration code is Apache-2.0. The aggregate deployment also redistributes
BSD-3-Clause Unitree code/model assets, MIT dependencies and the private
CycloneDDS runtime under EPL-2.0 OR EDL-1.0. See [NOTICE](NOTICE),
[THIRD_PARTY.md](THIRD_PARTY.md), and the authoritative license files retained
in the pinned submodules.
