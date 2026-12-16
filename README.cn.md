# libfranka_for_diana

[English](README.md)

**libfranka_for_diana 是项目名称，编译出来的库叫 libdiana**
（`libdiana.so`、CMake 包 `Diana`、Debian 包 `libdiana`、Python 包 `pylibdiana`）。

**libdiana 是 Franka Robotics GmbH 的 [libfranka](https://github.com/frankarobotics/libfranka) `0.18.2` 的 fork**，
由 Agile Robots SE 适配 Diana 机械臂（Diana3、Diana7、Diana7G2）。版本 **1.0.0**。
本项目不是 Franka Robotics 的官方产品，原始代码仍遵循其 Apache-2.0 许可证和版权。

## 为什么 fork

Diana 机械臂与 libfranka 原本面向的 Franka Research 机器人使用相同的通信协议，但限幅不同（关节加速度/加加速度、
笛卡尔与肘部限制、力矩变化率），关节约定也不同（例如 4 轴方向相反）。在这次 fork 之前，我们是在上游 libfranka 上
为每种臂型打一个补丁：臂型在编译期就固定了，每种臂都要单独编译、安装，同一个进程也无法同时控制不同臂型的机械臂。

这些改动涉及核心库（`src/`、`include/`），所以改为维护一个 fork，而不是一组补丁。

## 我们改了什么

相对上游 libfranka 0.18.2：

**库（C++）**
- **臂型是运行时参数。** `franka::Robot` 必须传入 `franka::ArmType`（`kDiana3`、`kDiana7`、`kDiana7G2`），
  不带臂型的旧构造函数被有意删除。每个 `Robot` 持有自己的限幅，因此同一个进程里可以同时使用不同臂型。
- **按臂型的限幅。** `include/franka/rate_limiting.h` 里编译期的 Franka（FR3）限幅常量和已弃用的 FR3
  辅助函数被删除，改为 `include/franka/robot_limits.h` 中按臂型区分的表，通过 `RobotControl::rateLimits()`
  使用，控制循环用它代替全局常量。`JointVelocityLimitsConfig` 接收按臂型的容差。
- **臂型校验。** 连接时会把臂型与控制器上报的机器人类型（`getRobotModel()` 返回的 URDF 里 `<robot>` 元素的
  `name`，比较时不区分大小写、忽略前后空白）比对。不一致或 URDF 里没有名字会抛出新增的
  `ArmTypeMismatchException`，且不能跳过。
- **改名为 libdiana，以便与旧 libfranka 并存。** 库 `libdiana.so`，CMake 包 `Diana`（`Diana::Diana`），
  Debian 包 `libdiana`。头文件安装到 `<prefix>/include/libdiana/`（CMake 目标会自动加上这个路径），
  所以应用源码里仍然是 `#include <franka/robot.h>` 和 `franka::` 命名空间。
- **打包。** 版本 1.0.0（SOVERSION `1.0`），厂商 Agile Robots SE，`libfranka-common` 内置在 `common/`
  而不是 git 子模块，示例安装到 `<prefix>/bin/libdiana-examples/`，更新了 NOTICE 和 Apache-2.0 的声明
  （保留了 Franka 的版权行），原来的 README 移到 `docs/UPSTREAM_README.rst`。

**Python（`pylibdiana`）**
- 接口一致：`ArmType` 枚举、`Robot(ip, arm_type, realtime_config)`、`ArmTypeMismatchException`（已从包里导出，可以直接 `except pylibdiana.ArmTypeMismatchException`）。
- 发行名和导入名都是 `pylibdiana`（源码目录仍叫 `pylibfranka/`）。

**示例（C++ 和 Python）**
- 从命令行读取臂型，把所有与臂型相关的位姿和增益集中在 `ArmProfile`，并拒绝 Franka 风格的目标位姿
  （4 轴为负），因为 Diana 的关节约定与 Franka 不同（例如 4 轴方向相反，Diana7 的 6 轴也不同）。
- 默认加速度比上游更慢。
- 默认强制要求实时内核，加 `--ignore-realtime` 可以关掉实时内核检查。
- 上游碰撞示例里的 100 N 阈值保持不变。
- 文档里的快速入门示例 `docs/assets/example_main.cpp` 也改成了传入 `ArmType`。
- 删除了 `grasp_object` 和 `vacuum_object` 示例：它们控制的是 Franka 的夹爪和吸盘，Diana 没有这两种末端。Python 示例 `move_gripper.py` 也因同样原因删除。
- `async_position_control` 先（经确认后）回到准备位，不再从当前位姿直接开始。
- Python 的所有运动示例（`joint_position_example.py`、`joint_impedance_example.py` 等）也都先回准备位。关节位置示例里 4 轴的偏移按机型设置（Diana3 的 4 轴向 0° 方向走，远离 175° 上限）。
- `motion_with_control_external_control_loop`：4 轴的运动方向按机型处理。
- Python 示例与 C++ 对齐：`cartesian_pose_example.py` 运行 10 秒（回到起点），回准备位的速度因子为 0.5；`cartesian_velocity_example.py` 的 z 方向与 C++ 一致（向下），并改用关节阻抗控制器（笛卡尔阻抗控制器在 Diana3 上会震动）。

**测试、CI 和工具**
- 测试适配了新接口并做了扩充（`test/robot_limits_tests.cpp`：各臂型的限幅、所有组合的臂型校验、
  大小写不敏感的匹配），模拟服务器可以配置上报的机器人类型。
- GitHub：新增 `.github/workflows/ci.yml`（编译和 `Default` 测试）；Debian 包的
  workflow 不再使用子模块，只能手动触发，也不再创建 GitHub release；上游的文档 workflow 改成只能手动触发。
- `.ci/Dockerfile.focal` 改为下载经过校验的 Boost 压缩包，只编译 pinocchio 需要的 Boost 库并并行编译
  （比克隆整个 Boost 快得多）。镜像里还保存了 GoogleTest v1.15.2 的源码，`cmake/SetupGoogleTest.cmake`
  通过环境变量 `FETCHCONTENT_SOURCE_DIR_GTEST` 使用它，不再从 GitHub 克隆。镜像里还装了 numpy，
  所以 `python3 -m pip install . --no-build-isolation` 可以不联网编译安装 pylibdiana。
- devcontainer 关闭了 VS Code 的端口自动转发（测试里的模拟服务器会监听本地端口）。

通信协议实现、运动学/动力学模型等其余部分与上游一致。完整清单见 [CHANGELOG.md](CHANGELOG.md)。

## 用法

臂型是**运行时参数**：只需安装一份库，就能控制任意 Diana 臂，并且同一个进程里可以同时控制不同臂型的机械臂：

```cpp
franka::Robot left("192.168.1.10", franka::ArmType::kDiana3);
franka::Robot right("192.168.1.11", franka::ArmType::kDiana7);
```

```python
from pylibdiana import ArmType, Robot

left = Robot("192.168.1.10", ArmType.kDiana3)
right = Robot("192.168.1.11", ArmType.kDiana7)
```

臂型**没有默认值**，避免误用其他臂型的限幅。臂型决定启用 `limit_rate` 时使用的速率限制
（`include/franka/robot_limits.h`）。连接时会把它与控制器上报的机器人类型（其 URDF 里 `<robot>` 元素的 `name`，
例如 `diana7g2`，比较时不区分大小写）比对，不一致（或 URDF 里没有机器人名字）会抛出 `ArmTypeMismatchException`，所以传错臂型在连接时一定会被发现。
关节速度限制以及运动学/动力学模型来自控制器下发的 URDF，不需要臂型参数。

> Diana 的关节约定与 Franka 不同（例如 4 轴方向相反），不要把 Franka 的位姿发给 Diana。
> 示例中所有与臂型相关的位姿和增益都集中在 `ArmProfile`
> （`examples/examples_common.*`、`pylibfranka/examples/example_common.py`），并会拒绝 Franka 风格的目标位姿。

## 构建

在 VS Code 中打开仓库并选择 **Reopen in Container**，或在装好依赖的主机上：

```bash
cmake -S . -B build -DBUILD_EXAMPLES=ON
cmake --build build
```

C++ 示例：`./build/examples/generate_joint_position_motion diana7 <robot-hostname>`。
Python 示例：`python pylibfranka/examples/joint_position_example.py --arm diana7 --ip <robot-ip>`。

示例默认要求实时内核。命令行任意位置加上 `--ignore-realtime` 就可以在没有实时内核的机器上运行，例如
`./build/examples/echo_robot_state diana7 <robot-hostname> --ignore-realtime`。

从 libfranka 迁移应用时，只需改 CMake（`find_package(Franka REQUIRED)` → `find_package(Diana REQUIRED)`，
`Franka::Franka` → `Diana::Diana`），并给 `franka::Robot` 传入 `ArmType`；`#include <franka/...>` 和 `franka::` 命名空间不用改。
库文件是 `libdiana.so`（SOVERSION `1.0`）。

## 安装：与旧 libfranka 的关系

> **说明：libdiana 可以和旧 libfranka 并存，但不能把旧的当成它来用。** 现在没有任何文件与旧库同名
> （`libdiana.so`、`include/libdiana/`、`lib/cmake/Diana`、`pylibdiana`），所以不会互相覆盖。Debian 包为了简单起见仍声明与
> `libfranka` 冲突。旧 libfranka 的 API 与本库**不兼容**（例如 `Robot` 构造函数现在必须传入 `ArmType`）：请确认你的应用在
> CMake 里找到的是 `Diana` 而不是旧的 `Franka`，并重新编译。不再需要旧库时再卸载它。

检查系统里装了什么：

```bash
ldconfig -p | grep -iE "franka|diana"    # 链接器已知的动态库
dpkg -l | grep -iE "franka|diana"        # Debian 包
ls /usr/local/lib/cmake                  # Franka = 旧 libfranka，Diana = libdiana
pip list 2>/dev/null | grep -iE "pylibfranka|pylibdiana"
```

卸载旧 libfranka（可选）：

- Debian 包：`sudo apt remove libfranka 'ros-*-libfranka'`
- 源码 `make install` 安装的：在旧的构建目录里执行 `sudo xargs rm < install_manifest.txt`，或手动删除库目录里的
  `libfranka.so*`、头文件目录里的 `franka/` 和 `research_interface/`，以及 `lib/cmake/Franka/`
  （`/usr/local` 和 `/usr` 都要查），然后执行 `sudo ldconfig`。
- Python：`pip uninstall pylibfranka pylibfranka-diana`

之后请重新编译你自己的应用：针对旧 libfranka 编译出来的程序不能继续使用。

## 上游与许可证

基于 libfranka 0.18.2（上游提交 `b9091305`），改动见 [CHANGELOG.md](CHANGELOG.md)。`libfranka-common`
已内置在 `common/`。上游原 README 保存在 `docs/UPSTREAM_README.rst`。

许可证为 Apache License 2.0，与上游相同（见 [LICENSE](LICENSE)、[NOTICE](NOTICE)）。改动部分版权归
Agile Robots SE 所有（2026），原始代码的版权仍属于 Franka Robotics GmbH。
