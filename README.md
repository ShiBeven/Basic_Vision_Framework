# Basic Vision Framework

一个面向 RoboMaster 及类似机器人视觉任务的 C++ 底层框架。它把相机采集、云台串口通信、姿态时间同步与常用工具（数学变换、扩展卡尔曼滤波、CRC、日志、配置加载等）封装为可复用的基础库，让上层视觉算法可以直接在稳定的 I/O 与工具层之上开发。

框架本身不包含具体的识别或决策算法，`src/main.cpp` 是一个留有扩展点的主循环模板。它的目标是：**换一个新项目时，无需改动底层，即可复用整套采集—通信—滤波基础设施进行搭建和扩展。**

## 特性

- **统一相机抽象**：通过 `CameraBase` 接口屏蔽底层差异，运行时按 YAML 配置在 HikRobot 工业相机与 USB 免驱相机（V4L）之间切换。新增相机类型只需实现接口并在工厂中登记。
- **云台串口通信**：封装与下位机的双向协议（CRC16 校验、帧同步、断线自动重连），并提供基于时间戳的四元数姿态插值，使解算所用姿态与图像曝光时刻对齐。
- **通用扩展卡尔曼滤波**：支持自定义非线性状态转移与观测函数、自定义状态/观测的加减法（便于处理角度环绕），内置 NIS/NEES 卡方一致性检验，阈值按观测维度自适应。
- **工具库**：坐标系与姿态变换（欧拉角/四元数/旋转矩阵/球坐标互转及雅可比）、线程安全队列、线程池、PID、CRC8/16、spdlog 日志、运行时资源路径解析。
- **标定工具集**：相机内参标定、两种手眼标定、标定数据采集与录像裁剪，均为独立可执行文件。
- **可移植的构建**：HikRobot SDK 为可选依赖，CMake 自动探测；缺少 SDK 时自动禁用相关支持而不影响其余模块编译。

## 目录结构

```
Basic_Vision_Framework/
├── src/main.cpp        主程序模板，视觉算法在此接入
├── io/                 硬件 I/O 库
│   ├── camera.*        相机统一抽象与工厂
│   ├── hikrobot/       HikRobot 工业相机实现（含厂商 SDK）
│   ├── usbcamera/      V4L USB 相机实现
│   ├── gimbal/         云台串口通信与姿态插值
│   └── serial/         第三方串口库（wjwwood/serial）
├── tools/              通用工具库（数学 / 滤波 / CRC / 日志 / 路径 / 队列 / PID）
├── calibration/        标定与录像工具
├── configs/            运行时 YAML 配置
├── docs/               项目理解层文档
├── CMakeLists.txt
└── build.sh            便捷构建脚本
```

模块依赖自底向上为 `tools` → `io` → 可执行文件，无循环依赖。更详细的模块契约、数据流与设计说明见 [`docs/PROJECT_DOC.md`](docs/PROJECT_DOC.md)。

## 依赖

- C++17、CMake ≥ 3.16
- [OpenCV](https://opencv.org/)
- [Eigen3](https://eigen.tuxfamily.org/)
- [fmt](https://github.com/fmtlib/fmt)
- [spdlog](https://github.com/gabime/spdlog)
- [yaml-cpp](https://github.com/jbeder/yaml-cpp)
- [nlohmann/json](https://github.com/nlohmann/json)
- libusb-1.0（仅 HikRobot 相机需要）
- HikRobot MVS SDK（可选，用于工业相机）

以 Ubuntu 为例安装常用依赖：

```bash
sudo apt install build-essential cmake libopencv-dev libeigen3-dev \
                 libfmt-dev libspdlog-dev libyaml-cpp-dev \
                 nlohmann-json3-dev libusb-1.0-0-dev
```

> 若需要使用 HikRobot 工业相机，请另行安装其官方 MVS SDK，并将安装路径通过环境变量 `HIKROBOT_SDK_ROOT` 指定，或安装到 `/opt/MVS` 等 CMake 默认探测路径。缺少 SDK 时框架会在构建阶段给出提示并自动禁用该相机支持。

## 构建

```bash
git clone <your-repo-url>
cd Basic_Vision_Framework
./build.sh
```

`build.sh` 会自动依据 CPU 核心数与内存大小选择并行编译任务数。也可手动构建：

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

构建产物位于 `build/`，包含主程序 `main` 及各标定工具。

## 使用

### 配置

运行时参数集中在 `configs/` 下的 YAML 文件中。以相机配置 `configs/camera.yaml` 为例：

```yaml
camera_name: "hikrobot"   # hikrobot 或 usbcamera
exposure_ms: 3
gain: 10.0
vid_pid: "2bdf:0001"      # HikRobot 相机的 VID:PID
```

云台串口、标定板参数与相机内参见 `configs/calibration.yaml`。

### 运行主程序

```bash
./build/main --config-path configs/camera.yaml
```

主循环会持续取图，视觉处理逻辑在 `src/main.cpp` 标注处接入：

```cpp
while (!exiter.exit()) {
  camera.read(img, t);

  // ---- 在此处插入你的视觉处理逻辑 ----
}
```

### 在自己的项目中复用

框架不假设任何特定项目的名称或算法。将本仓库作为底层依赖后，典型的扩展方式是：

1. 通过 `io::Camera` 获取图像与时间戳；
2. 用 `gimbal.q(timestamp)` 取得与该帧对齐的云台姿态；
3. 在自己的模块中完成识别与解算，使用 `tools::ExtendedKalmanFilter`、`tools::PID` 等工具；
4. 通过 `gimbal.send(...)` 下发控制指令。

安装空间的资源路径解析基于 CMake 的 `PROJECT_NAME` 自动推导，因此更改顶层 `project(...)` 名称即可，底层无需改动。

## 标定工具

| 可执行文件 | 用途 |
|---|---|
| `capture` | 实时采集标定图与对应云台四元数 |
| `calibrate_camera` | 相机内参标定，输出内参矩阵与畸变系数 |
| `calibrate_handeye` | 手眼标定（`calibrateHandEye`） |
| `calibrate_robotworld_handeye` | 手眼标定（`calibrateRobotWorldHandEye`），附带标定板位姿 |
| `split_video` | 按帧区间裁剪录像及其配套姿态文本 |

各工具均支持 `--help` 查看参数说明。典型标定流程为：`capture` 采集数据 → `calibrate_camera` 求内参 → `calibrate_handeye` 求相机到云台的外参。

## 文档

[`docs/PROJECT_DOC.md`](docs/PROJECT_DOC.md) 是一份分层的项目理解文档，包含架构总览、各模块的公共接口契约与不变量、核心数据流、以及一份标注了置信度的风险图，适合在深入修改前快速掌握代码全貌。

## 贡献

欢迎通过 Issue 与 Pull Request 参与改进。提交代码前请遵循仓库根目录的 `.clang-format` 风格（2 空格缩进），并尽量保持底层库的通用性，避免将特定项目的假设写入 `tools` 或 `io`。

## 许可

本项目所使用的第三方串口库 `io/serial`（wjwwood/serial）遵循其原始的 MIT 许可。请在发布前为本仓库补充一份 `LICENSE` 文件，明确整体开源协议。

## 致谢

- 串口通信基于 [wjwwood/serial](https://github.com/wjwwood/serial)。
- 工业相机支持基于 HikRobot MVS SDK。
- 欧拉角转换参考 [quaternion_to_euler](https://github.com/evbernardes/quaternion_to_euler)。
