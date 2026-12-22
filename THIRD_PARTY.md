# Third-party software and redistribution notices

The repository's original integration code is Apache-2.0. The following
pinned upstream components retain their own licenses. This list is an
inventory, not legal advice; distributors remain responsible for satisfying
the applicable terms.

| Component | Use | License | Authoritative text |
|---|---|---|---|
| Unitree SDK2 | Statically linked into the isolated chassis and camera daemons | BSD-3-Clause | `third_party/unitree_sdk2/LICENSE` |
| Unitree ROS 2 | Go2 ROS message definitions | BSD-3-Clause | `third_party/unitree_ros2/LICENSE` |
| Eclipse CycloneDDS | Private `libddsc` runtime shipped beside the SDK daemons | EPL-2.0 OR EDL-1.0 | `third_party/unitree_sdk2/licenses/eclipse-cyclonedds/cyclonedds/LICENSE` |
| Eclipse CycloneDDS-CXX | Private `libddscxx` runtime shipped beside the SDK daemons | EPL-2.0 OR EDL-1.0 | `third_party/unitree_sdk2/licenses/eclipse-cyclonedds/cyclonedds-cxx/LICENSE` |
| Eclipse Iceoryx | Unitree SDK2 dependency | Apache-2.0 | `third_party/unitree_sdk2/licenses/eclipse-iceoryx/iceoryx/LICENSE` |
| RapidJSON and its listed third-party components | Unitree SDK2 dependency | MIT and the notices in the upstream license file | `third_party/unitree_sdk2/licenses/Tencent/rapidjson/LICENSE` |
| Unitree Go2 URDF/DAE assets | Robot model and TF geometry | BSD-3-Clause | `packages/go2_description/LICENSE.unitree` |
| Optional Unitree Go2 MJCF/OBJ assets | Source-only MuJoCo onboarding download, not vendored | BSD-3-Clause | `unitreerobotics/unitree_mujoco@1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/LICENSE`; locked in `sim/onboarding/upstream.lock.json`, copied to generated bundle `vendor/LICENSE` |

Both SDK-daemon CMake install rules copy these SDK/runtime license texts into
`share/licenses/unitree_sdk2/` beside the installed image. Do not distribute a
detached daemon binary or private DDS libraries without their corresponding
license directory and this repository's `NOTICE`.

## Optional indoor profile

[Source pins](deploy/indoor/sources.json) identify each Git tree, including
the Robonix IDL submodules. The [diffs](deploy/indoor/patches/) are Go2
modifications dated 2026-12-22. Setup applies them only to private build
trees and retains the original upstream files and notices there. The profile
does not bundle compiled upstream services or SLAM libraries.

| Source | Local change | Upstream notice |
|---|---|---|
| syswonder/robonix | CLI, Atlas, Soma, Liaison, Vitals and IDL tools. Private through-poses contract and local voice profile | MulanPSL-2.0, upstream LICENSE |
| syswonder/robonix-client | Optional unmodified desktop UI downloaded at setup | Upstream source tree and contribution guidelines. No Client code or assets bundled here |
| syswonder/primitive-audio-client-bridge-rbnx | Optional unmodified audio provider | MulanPSL-2.0, package manifest |
| syswonder/service-map-rbnx | Host lifecycle, localization, web view and scan input | MulanPSL-2.0, package manifest and file headers |
| syswonder/service-navigation-rbnx | Native executor shutdown, staged Go2 idle handling and shared through-poses execution | Apache-2.0, package manifest |
| syswonder/service-pcld2lscan-rbnx | Converter lifecycle integration | Apache-2.0, package manifest |
| SteveMacenski/slam_toolbox | Rotation admission and local continuation matches | Upstream LICENSE (LGPL 2.1) and individual notices. Mapper.cpp carries the SRI International 2010 LGPL 3.0-or-later notice. slam_toolbox_common.cpp retains notices from Simbe Robotics and Samsung Research America and its original license header. |
