# Basic_Vision_Framework — 分层理解层文档

> 生成: 2026-07-11 | 基线 commit: 无 git 仓库 (工作区快照)
> 语言: C++17 | 自有源码文件: 33 | Tier A: 8 / B: 18 / C: 7 (另含厂商 SDK 头与 serial 库, 均按 C 处理)
> 自有源码行数: ~2,900 (非空非注释); 另有 vendored serial 库 ~2,900 行, 未深读。
> 本文档承载理解代码所需的语义 (契约/数据流/不变量/意图)。落地编辑时回源码确认行号。
> 每个模块段落带同步标记, 过时立即可见。本仓库无 git, 标记以文件快照日期表示。

---

## Layer 1: 架构总览

### 1.1 概要
- 技术栈: C++17 / CMake (≥3.16) / OpenCV / Eigen3 / fmt / spdlog / yaml-cpp / nlohmann_json / libusb-1.0。
- 硬件依赖: HikRobot 工业相机 SDK (MVS, 可选) + USB 免驱相机 (V4L) + 通过串口通信的云台 (Gimbal)。
- 一句话用途: 一个 RoboMaster 风格的视觉框架骨架 —— 提供相机取图、云台串口收发与姿态时间插值、以及相机内参/手眼标定工具, `src/main.cpp` 是留给用户填入视觉算法的模板主循环。

### 1.2 目录布局
```
Basic_Vision_Framework/
├── CMakeLists.txt        # 顶层构建: 定义 main + 5 个标定可执行文件
├── build.sh              # 便捷构建脚本 (按 CPU/内存自动定并行度, 仅 Linux)
├── configs/              # 运行时 YAML 配置 (相机/云台/标定参数)
├── src/main.cpp          # 主程序模板: 取图循环, 视觉逻辑留空
├── io/                   # 硬件 I/O 静态库 (相机 + 云台 + 串口)
│   ├── camera.*          #   相机统一抽象 + 工厂 (按配置选 hikrobot/usbcamera)
│   ├── hikrobot/         #   HikRobot 工业相机实现 (含厂商 SDK 头与 .so)
│   ├── usbcamera/        #   V4L USB 相机实现
│   ├── gimbal/           #   云台串口收发 + 姿态四元数时间插值
│   └── serial/           #   vendored 第三方串口库 (wjwwood/serial, 未深读)
├── tools/                # 通用工具 OBJECT 库 (数学/滤波/CRC/日志/路径/队列/PID)
└── calibration/          # 5 个独立标定/录像工具可执行文件
```

### 1.3 模块依赖拓扑
```
        ┌─────────────┐
        │  src/main   │
        └──────┬──────┘
               │ 依赖
        ┌──────▼──────┐        ┌──────────────┐
        │     io      │───────▶│    serial    │ (vendored)
        │ (相机+云台) │        └──────────────┘
        └──────┬──────┘
               │ 依赖 (crc/logger/math/yaml/path/队列)
        ┌──────▼──────┐
        │    tools    │───────▶ yaml-cpp / spdlog / Eigen / OpenCV
        └─────────────┘

  calibration/* ───▶ io (仅 capture) + tools + OpenCV
```
- 无循环依赖。`tools` 是最底层, 不反向依赖 `io`。
- `calibration` 下各可执行文件相互独立, 只有 `capture` 同时用到 `io`(相机+云台), 其余只用 `tools`。

### 1.4 核心数据流
1. **取图流 (main / capture)**: `Camera(config)` 依据 YAML 的 `camera_name` 构造具体相机 → 具体相机在后台线程持续抓帧, 推入容量为 1 的 `ThreadSafeQueue<CameraData>{img, timestamp}` → 主循环 `camera.read(img, t)` 从队列 `pop` 阻塞取出一帧 (BGR/灰度 `cv::Mat` + `steady_clock` 时间戳)。
2. **云台姿态流 (capture / 自瞄)**: 云台经串口以 `0x5A` 帧头发来 `GimbalToVision` (四元数 wxyz + yaw/pitch + 弹速等) → `Gimbal::read_thread` 校验 CRC16 后把 `(四元数, 时间戳)` 推入队列并更新 `state_` → 调用方以图像时间戳调 `gimbal.q(t)`, 在最近两帧姿态样本间做 **slerp 时间插值**, 得到与该帧曝光时刻对齐的姿态。
3. **控制回传流**: 视觉算法算出目标角度 → `gimbal.send(control, fire, yaw, ...)` 组包为 `VisionToGimbal` (帧头 `0xA5`), 追加 CRC16, 经串口下发给云台。

### 1.5 入口点
| 场景 | 文件 | 可执行 |
|---|---|---|
| 主程序模板 (视觉逻辑填这里) | `src/main.cpp` | `main` |
| 采集标定图 + 四元数 | `calibration/capture.cpp` | `capture` |
| 相机内参标定 | `calibration/calibrate_camera.cpp` | `calibrate_camera` |
| 手眼标定 (calibrateHandEye) | `calibration/calibrate_handeye.cpp` | `calibrate_handeye` |
| 手眼标定 (RobotWorldHandEye) | `calibration/calibrate_robotworld_handeye.cpp` | `calibrate_robotworld_handeye` |
| 录像裁剪 | `calibration/split_video.cpp` | `split_video` |
| 构建 | `build.sh` → `cmake -B build && cmake --build build` | — |

---

## 阅读路径
- **排查 Bug**: 先看 Layer 3 风险图定位可疑处, 再查附录符号索引跳到模块, 然后在 Layer 2 对应段落追调用链与契约。
- **修改功能**: 先看 1.4 核心数据流确认影响面, 再看 Layer 2 目标模块的"调用关系 / 被依赖", 评估改动波及范围。
- **新人上手**: 通读 Layer 1 → 看 `io/camera` 抽象与 `src/main` → 再看 `io/gimbal` 理解串口协议与姿态插值。

## 模块: io

> 同步: 文件快照 2026-07-11 | Tier 分布: A: 4 / B: 3 / C: 厂商 SDK 头 + serial 库另计

### 职责
硬件 I/O 静态库。统一相机抽象 (HikRobot 工业相机 / USB 免驱相机) 与云台串口通信。构建为静态库 `io`, 链接 `yaml-cpp` `serial`; HikRobot 支持由 CMake 探测 SDK 后条件编译 (`SP_VISION_HAS_HIKROBOT`), `usb-1.0` 随该条件一并链接 (仅 hikrobot.cpp 用到)。

### 关键文件
| 文件 | Tier | 职责 |
|---|---|---|
| io/camera.hpp | A | `CameraBase` 抽象基类 + `Camera` 工厂包装 |
| io/camera.cpp | A | 工厂: 按 YAML `camera_name` 构造 HikRobot 或 USBCamera |
| io/gimbal/gimbal.hpp | A | 云台协议结构体 + `Gimbal` 类声明 |
| io/gimbal/gimbal.cpp | A | 云台串口收发线程 + 姿态时间插值 + 断线重连 |
| io/hikrobot/hikrobot.cpp | B | HikRobot 相机: 守护线程 + 抓帧线程 + Bayer 转 RGB |
| io/usbcamera/usbcamera.cpp | B | V4L USB 相机: 守护线程 + 抓帧线程 |
| io/hikrobot/include/*.h | C | 厂商 MVS SDK 头文件 (未分析) |
| io/serial/** | C | vendored 第三方串口库 wjwwood/serial (未深读) |

### 公共 API 契约

**`io::Camera`** (相机统一入口, RAII)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| `Camera` | `Camera(const std::string & config_path)` | 按配置构造具体相机 | 读 YAML `camera_name`; 取值 `hikrobot`/`usbcamera`, 否则抛 `std::runtime_error`; 构造即启动后台抓帧线程 |
| `read` | `void read(cv::Mat & img, steady_clock::time_point & timestamp)` | 取一帧 | **阻塞**直到队列有帧 (队列容量 1); `img` 为队列内 `cv::Mat` 的浅拷贝 (共享像素缓冲, 勿跨帧持有并写) |
| `set_exposure` | `void set_exposure(double exposure_ms)` | 设曝光 | 单位 ms; 转发给具体相机 |
| `set_gain` | `void set_gain(double gain)` | 设增益 | 转发给具体相机 |
| `camera_fps` | `double camera_fps() const` | 实测帧率 | HikRobot 为滑窗实测值; USBCamera 返回 V4L 报告的 FPS 而非实测 |

**`io::CameraBase`** (纯虚基类): `read` / `set_exposure` / `set_gain` 为纯虚; `camera_fps()` 默认返回 0.0。新增相机类型须继承它并在 `Camera` 工厂里登记。

**`io::Gimbal`** (云台通信, RAII, 线程安全)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| `Gimbal` | `Gimbal(const std::string & config_path)` | 打开串口并启动读线程 | 读 YAML `com_port`; 波特率固定 921600, 8N1; 打开失败不抛异常, 由读线程自动重连 |
| `q` | `Eigen::Quaterniond q(steady_clock::time_point t)` | 取 t 时刻插值姿态 | **核心不变量**: 在最近两帧样本 `(t_a, t_b]` 间做 slerp; 若 `t<=t_a` 返回旧帧; 无新数据时**回退**到上次返回值而非无限阻塞; 返回值恒为归一化四元数 |
| `send` | `void send(bool control, bool fire, float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)` | 下发控制 | mode = control?(fire?2:1):0; 单位弧度/弧度每秒/弧度每二次方秒; 自动补 CRC16; 串口写失败仅 warn 不抛 |
| `send` | `void send(io::VisionToGimbal)` | 下发控制 (结构体版) | 同上; 直接用调用方填好的 mode 字段 |
| `mode` | `GimbalMode mode() const` | 当前工作模式 | 加锁读; 值来自云台上报的 rx mode |
| `state` | `GimbalState state() const` | 当前状态快照 | 加锁读; 含 yaw/pitch/速度/弹速/弹数 |
| `str` | `std::string str(GimbalMode) const` | 模式转字符串 | 用于日志 |

### 关键类型
| 类型 | 定义位置 | 用途 |
|---|---|---|
| `GimbalToVision` | gimbal.hpp:20 | **packed** 接收帧; head=0x5A, 四元数 wxyz, yaw/pitch/速度/弹速/弹数, crc16; `static_assert ≤64 字节` |
| `VisionToGimbal` | gimbal.hpp:38 | **packed** 发送帧; head=0xA5, 目标 yaw/pitch 及其速度/加速度, crc16; `static_assert ≤64 字节` |
| `GimbalMode` | gimbal.hpp:55 | 枚举: IDLE / AUTO_AIM / SMALL_BUFF / BIG_BUFF |
| `GimbalState` | gimbal.hpp:64 | 云台状态快照结构体 |

### 非显然意图 (改动前必读)
- **姿态时间插值**是本模块的核心价值: 相机曝光时刻与云台上报时刻不同步, `q(t)` 用图像时间戳在两帧云台姿态间 slerp, 使解算用的姿态与画面对齐。改动 `q()` 的插值/回退逻辑会直接影响自瞄精度。
- **帧率统计状态**从前是文件作用域全局变量, 现已收回为 `Gimbal` 成员 (见 gimbal.hpp:122-128 注释), 目的是支持多实例不串扰。勿再退回全局。
- **重连切口**: `resolve_desired_port()` 每次重连都重新读 YAML 的 `com_port`, 支持运行时改配置换串口; 重连后 `reset_sample_cache()` 清空旧样本避免新旧设备数据混用。
- USBCamera 的 `sharpness_==2/3` 用来区分 left/right 双目设备 (usbcamera.cpp:109-119), 是与具体硬件绑定的约定。

### 调用关系
依赖: `tools` (crc/logger/math_tools/yaml/path/thread_safe_queue), `serial` (串口), `yaml-cpp`, `libusb` (仅 HikRobot USB reset, 随 SDK 条件链接), OpenCV, Eigen。
被依赖: `src/main` (相机), `calibration/capture` (相机+云台)。

> **注意 (动态依赖 / R6):** `io/camera.cpp` 的相机类型由**运行时 YAML 字符串**决定 (`make_unique<HikRobot>` / `<USBCamera>`), 静态依赖图无法体现"main 实际用了哪种相机"。HikRobot 实现是否编入取决于 CMake 探测结果 (`SP_VISION_HAS_HIKROBOT` 条件编译)。
> **已修复 (2026-07-11):** 早前 `camera.cpp` 无条件 `#include "hikrobot/hikrobot.hpp"` 并 `make_unique<HikRobot>`, 缺 SDK 时会编译/链接失败 (详见风险图 #4)。现已用 `#ifdef SP_VISION_HAS_HIKROBOT` 包裹, 缺 SDK 且配置成 hikrobot 时改为抛出可读的 `runtime_error` 提示安装 SDK。评估构建问题时仍须查 `io/CMakeLists.txt` 的 SDK 探测分支。

---

## 模块: tools

> 同步: 文件快照 2026-07-11 | Tier 分布: A: 4 / B: 6 / C: 0

### 职责
通用工具库 (构建为 OBJECT 库 `tools`)。数学/坐标变换、扩展卡尔曼滤波、CRC 校验、日志、路径解析、线程安全队列/线程池、PID、图像绘制辅助。底层库, 不依赖 `io`。

### 关键文件
| 文件 | Tier | 职责 |
|---|---|---|
| tools/math_tools.cpp | A | 四元数/欧拉角/旋转矩阵/球坐标互转 + 雅可比 |
| tools/extended_kalman_filter.cpp | A | 通用 EKF (支持非线性 f/h + 卡方 NIS/NEES 检验) |
| tools/thread_safe_queue.hpp | A | 模板线程安全队列 (阻塞/超时/满时策略) |
| tools/path.cpp | A | 运行时资源路径解析 (兼容源码目录/安装空间) |
| tools/crc.cpp | B | CRC8 / CRC16 查表法校验 (RM 协议标准表) |
| tools/pid.cpp | B | 位置式 PID (支持角度环) |
| tools/thread_pool.hpp | B | 线程池 + 按 ID 有序输出队列 `OrderedQueue` |
| tools/logger.cpp | B | spdlog 单例 (控制台 + 文件双 sink) |
| tools/yaml.hpp | B | YAML 加载/读取模板 (读不到 key 直接 exit) |
| tools/img_tools.cpp | B | OpenCV 画点/画线/写字辅助 |
| tools/math_tools.hpp | — | 含 `square<T>` 模板 (头文件内联) |
| tools/exiter.cpp | C | SIGINT 捕获, 供主循环优雅退出 |

### 公共 API 契约 (Tier A 重点)

**math_tools** (坐标/姿态变换, 全部无副作用纯函数)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| `limit_rad` | `double limit_rad(double)` | 角度归一化 | 结果落在 `(-pi, pi]` |
| `eulers` | `Vector3d eulers(Quaterniond, int a0,a1,a2, bool extrinsic=false)` | 四元数转欧拉角 | 轴序 x=0/y=1/z=2; 参考 quaternion_to_euler; 处理万向锁奇异 |
| `eulers` | `Vector3d eulers(Matrix3d, ...)` | 旋转矩阵转欧拉角 | 内部转四元数后复用上者 |
| `rotation_matrix` | `Matrix3d rotation_matrix(const Vector3d & ypr)` | 欧拉角转旋转矩阵 | ypr = [yaw,pitch,roll], 内旋 zyx 序 |
| `xyz2ypd` / `ypd2xyz` | `Vector3d (const Vector3d &)` | 直角↔球坐标 | ypd=[yaw,pitch,distance]; 配套 `*_jacobian` 供 EKF 线性化 |
| `delta_time` | `double delta_time(a, b)` | 时间差 a-b | 单位秒 |
| `get_abs_angle` | `double(const Vector2d&, const Vector2d&)` | 向量夹角 | 返回 0~pi; 任一为零向量返回 0 |
| `square<T>` | `T square(const T&)` (模板, 头内联) | 平方 | — |

**ExtendedKalmanFilter** (通用 EKF)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| 构造 | `EKF(x0, P0, x_add=a+b)` | 初始化状态/协方差 | `x_add` 可自定义 (处理角度加法环绕); 默认普通相加 |
| `predict` | `VectorXd predict(F, Q [, f])` | 预测步 | 线性版 `f=F*x`; 非线性版传 `f`; **副作用: 就地更新成员 `x`, `P`** |
| `update` | `VectorXd update(z, H, R [, h], z_subtract=a-b)` | 更新步 | 用 Joseph 稳定式更新 P; **副作用: 更新 `x`,`P` 及 `data`/`last_nis`**; 自定义 `z_subtract` 处理角度残差 |
| 公开成员 | `x, P, data, last_nis, recent_nis_failures` | 状态与诊断 | `data` 存 NIS/NEES/残差供调试; 卡方阈值硬编码 0.711 (自由度 4, 见风险图) |

**ThreadSafeQueue<T, bool PopWhenFull=false>** (模板)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| 构造 | `ThreadSafeQueue(size_t max_size, full_handler=[]{})` | — | 队满时: `PopWhenFull=true` 丢最旧; `false` 调 `full_handler` 后丢新元素 |
| `push` | `void push(const T&)` | 入队 | 满时行为见上; 非阻塞 |
| `pop` | `void pop(T&)` / `T pop()` | 出队 | **阻塞**直到非空 |
| `pop_for`/`front_for` | `optional<T> (timeout)` | 超时出队/查看 | 超时返回 `nullopt` |
| `clear` | `void clear()` | 清空 | 会 notify 等待者 |

**path** (运行时资源路径解析)
| 符号 | 签名 | 用途 | 契约 / 不变量 |
|---|---|---|---|
| `source_root` | `fs::path source_root()` | 编译期源码根 | 值来自编译宏 `SP_VISION_SOURCE_DIR` (tools/CMakeLists.txt:14 注入) |
| `resolve_runtime_path` | `fs::path (const fs::path&)` | 解析资源路径 | 绝对路径原样返回; 相对路径依次在 cwd/源码根/安装空间 share 目录下找; 找不到返回原值 |
| `resolve_config_path` | 同上语义 | 配置文件路径 | 语义别名, 明确用途 |
| `resolve_path_from_config` | `(config_path, path)` | 相对配置文件解析模型路径 | 优先配置文件同级目录, 再配置父目录, 再退回 runtime 解析 |
| `*_string` | 上述各函数的 `std::string` 版 | 回填旧接口 | — |

### 非显然意图 (改动前必读)
- **path 模块**存在的原因: 支持"在任意目录启动 build 目录里的可执行文件", 兼容迁入 colcon/ROS2 工作区后无需 `cd` 到源码目录。改路径解析逻辑会影响所有依赖相对路径的 config/asset 加载。
- **CRC 表**是 RoboMaster 裁判系统标准表, 与下位机固件必须一致, 不可随意改动 (crc.cpp:4-46)。
- **EKF 卡方阈值 0.711** 注释写"自由度 4 置信 95%", 但该值与标准卡方分布表不符 —— 见风险图 #理解缺口。

### 调用关系
依赖: `yaml-cpp` (public), OpenCV (CV_PI / cv::Mat 绘制), Eigen, spdlog, fmt。
被依赖: `io` 全模块, `calibration` 全部可执行文件, `src/main`。是项目最底层高扇入模块。

---

## 模块: calibration

> 同步: 文件快照 2026-07-11 | Tier 分布: A: 0 / B: 5 / C: 0

### 职责
5 个相互独立的命令行工具, 覆盖标定数据采集、相机内参标定、两种手眼标定、录像裁剪。每个文件一个 `main`, 通过 `cv::CommandLineParser` 收参, 通过 `tools::resolve_*` 解析路径。

### 关键文件
| 文件 | Tier | 职责 / 关键契约 |
|---|---|---|
| calibration/capture.cpp | B | 实时显示相机画面+云台欧拉角, 按 `s` 存图与四元数(.jpg/.txt), 按 `q` 退出。四元数**输出顺序 wxyz**。默认标定板 10 列 7 行。是唯一同时用 `io` 相机+云台的标定工具 |
| calibration/calibrate_camera.cpp | B | `cv::calibrateCamera` 求内参; 迭代次数设 100 (默认 30 易发散); `CALIB_FIX_K3` (小视场不需 k3); 输出重投影误差与内参 YAML |
| calibration/calibrate_handeye.cpp | B | `cv::calibrateHandEye` 求 R/t_camera2gimbal; 圆点标定板原点在角点; 输出相机偏角 |
| calibration/calibrate_robotworld_handeye.cpp | B | `cv::calibrateRobotWorldHandEye`; 标定板 3D 点以板中心为原点 (与上者不同); 额外输出标定板到世界系距离与偏角 |
| calibration/split_video.cpp | B | 按起止帧裁剪 `.avi`+同名 `.txt` 姿态文件; 输出显式落到 cwd/绝对路径, 不写安装空间 |

### 非显然意图
- `calibrate_handeye` 与 `calibrate_robotworld_handeye` 的 `centers_3d()` **坐标系定义不同**: 前者原点在标定板角点 (z=0 平面), 后者原点在板中心 (x=0 平面, y/z 展开)。混用会导致标定结果错误。
- 两个手眼标定都把平移 `t /= 1e3` 从 mm 转 m; 输入图片与四元数由 `capture` 生成, 四元数文件是 wxyz 顺序 (与 Eigen `coeffs()` 的 xyzw 相反, 见 capture.cpp:22 与 read_q)。

### 调用关系
依赖: `tools`, OpenCV, Eigen, fmt, yaml-cpp; 仅 `capture` 依赖 `io`。
被依赖: 无 (均为终端可执行)。

---

## 模块: src (主程序模板)

> 同步: 文件快照 2026-07-11 | Tier 分布: A: 0 / B: 1 / C: 0

### 职责
`src/main.cpp` 是留给用户的主程序模板。构造 `Exiter` 与 `Camera`, 进入取图循环, 视觉处理逻辑留空 (注释 `// ---- 在此处插入你的视觉处理逻辑 ----`)。默认配置 `configs/camera.yaml`。

### 契约
- 依赖 `Exiter` 捕获 SIGINT 优雅退出 (Ctrl+C 后循环条件 `!exiter.exit()` 变假)。
- `camera.read()` 阻塞取帧; 未做显示/处理时循环空转 (含 imshow 示例被注释)。
- 这是框架使用者的**扩展点**, 不承载业务逻辑。

### 调用关系
依赖: `io` (Camera), `tools` (Exiter/logger/yaml)。

---

## 模块: config / 构建

> 同步: 文件快照 2026-07-11

### 职责
构建系统与运行时配置。

### 关键文件
| 文件 | 说明 |
|---|---|
| CMakeLists.txt | 顶层: C++17, 找 OpenCV/fmt/Eigen3/spdlog/yaml-cpp/nlohmann_json; 定义 `main` 及 5 个标定可执行文件 |
| io/CMakeLists.txt | HikRobot SDK 探测 (多路径 hint + 架构判定 x86_64/aarch64) → `SP_VISION_HAS_HIKROBOT` 条件编译; 静态库 `io`; `usb-1.0` 已随 HikRobot 条件链接 |
| tools/CMakeLists.txt | OBJECT 库 `tools`; 注入编译宏 `SP_VISION_SOURCE_DIR` (path 模块用) |
| io/serial/CMakeLists.txt | vendored serial 库构建 |
| build.sh | 按 CPU 核数/内存自动定 `-j` 并行度; 仅 Linux (`nproc`/`/proc/meminfo`) |
| configs/camera.yaml | 相机配置: camera_name/exposure_ms/gain/vid_pid |
| configs/calibration.yaml | 标定板参数 + 相机内参 + 云台串口 + `R_gimbal2imubody` |
| .clang-format | 代码风格 (2 空格缩进, 列宽等) |

### 非显然意图
- `build.sh` 依据内存进一步限制并行度以防 OOM/编译抖动 (build.sh:34-39)。
- HikRobot SDK 为**可选**依赖: CMake 探测失败会 warn 并禁用相关支持。`camera.cpp` 已用 `SP_VISION_HAS_HIKROBOT` 门控其 include 与构造分支 (2026-07-11 修复), 缺 SDK 时选 hikrobot 会抛可读异常而非编译失败。

---

## Layer 3: 风险图

> 以下标注基于代码的结构特征, 不断言"这是 bug", 每条需人工确认。
> 置信度: 高 = 可量化事实; 中 = 模式匹配需复核; 低 = 大概率无害但列出以求完整。
> 说明: LLM 静态阅读不执行代码, 不能证明正确性。

### 摘要
| 类别 | 数量 | 状态 |
|---|---|---|
| 编译/链接错误 | 3 | 全部已修复 (#4/#5/#26) |
| 内存/资源安全 (高危) | 3 | 全部已修复 (#13/#14/#15) |
| 数值/算法错误 (EKF/数学) | 4 | 全部已修复 (#16/#17/#18/#19) |
| 并发/数据竞争 | 4 | 全部已修复 (#20/#21/#22/#23) |
| 复用性硬编码 | 1 | 已修复 (#6, 旧项目名 sp_vision25) |
| 数据一致性 (标定) | 3 | 全部已修复 (#25a/b/c) |
| 构建便利 | 1 | 已修复 (#27) |
| 实时性/丢帧语义 | 1 | 保留 (设计选择, #24) |
| 线程池边界 | 1 | 保留待定 (未使用, #28) |
| 异常处理缺口 | 2 | 保留待定 (#7/#8) |
| 复杂度热点 / 高耦合 / 理解缺口 | 5 | 说明性, 非缺陷 |

> **全项目复查 + 修复 (2026-07-11)**: 前提是"这是可复用视觉底层框架", 判据为**换项目仍能直接复用**, 而非把每处填满。
> **本轮已修复 18 处**: 3 处构建失败、3 处 HikRobot 高危内存/资源、4 处 EKF/数学算法、4 处并发竞态、1 处旧项目名硬编码、3 处标定数据一致性。
> **有意保留 (非缺陷或属设计取舍, 不擅改)**:
> - #24 队列满时丢新帧: 是 `ThreadSafeQueue` 的**模板参数选择** (`PopWhenFull`), 由使用方按场景决定, 不在框架层写死。
> - #7 串口读写 catch 后仅 warn: 有意的容错设计, 配合自动重连。
> - #8 `yaml.hpp` 读取失败 `exit(1)`: 已知取舍; 若未来要做纯库分发可改抛异常, 目前不影响框架使用。
> - #28 `thread_pool.hpp`: 项目未使用, 属预留原语; 其行为取舍留待实际用到时定。
> **复用性关键修复 (#6)**: `path.cpp` 里写死的上一个项目包名 `sp_vision25` 改为由 CMake 的 `PROJECT_NAME` 注入 —— 换项目只需改顶层 `project(...)`, 底层框架零改动。
> 全部修复仅静态编写与人工核对, 本机无 C++ 工具链未实际编译; 落地前请在 Linux 构建环境实测。

### 注解
| # | 文件:行 | 类型 | 置信度 | 说明 / 建议 |
|---|---|---|---|---|
| 1 | io/gimbal/gimbal.cpp:62-114 | 复杂度热点 | 中 | `Gimbal::q()` 姿态插值: 多重嵌套锁+optional+分支+循环, 是自瞄精度关键路径。改动前建议补插值单元测试 (构造两帧样本验证 slerp 边界)。 |
| 2 | io/hikrobot/hikrobot.cpp:115-204 | 复杂度热点 | 中 | 抓帧线程 lambda ~90 行, 含像素类型映射表+FPS 滑窗。逻辑集中但可读; 若扩展像素格式建议拆出转换函数。 |
| 3 | tools (math_tools/thread_safe_queue/yaml/logger) | 高耦合 | 高 | `tools` 被 io/calibration/main 全量依赖。改公共签名波及全项目; 勿在此加业务逻辑, 改动后需全量重编译验证。 |
| 4 | io/camera.cpp:5,20 | 编译/链接错误 | 高 (**已修复**) | 原代码无条件 `#include "hikrobot/hikrobot.hpp"` (内含厂商 `MvCameraControl.h`) 并 `make_unique<HikRobot>`, 而该头与 hikrobot.cpp 均受 `SP_VISION_HAS_HIKROBOT` 门控。缺 SDK 时 camera.cpp **编译失败** (找不到头) 且 **链接失败** (HikRobot 未定义), 正好破坏 CMake 想支持的"SDK 可选"场景。**修复**: 用 `#ifdef SP_VISION_HAS_HIKROBOT` 包裹 include 与构造分支, `#else` 抛出可读 runtime_error。 |
| 5 | io/CMakeLists.txt:79 | 隐式依赖 | 中 (**已修复**) | `target_link_libraries(io usb-1.0)` 原本无条件链接 libusb, 而 libusb 仅被 hikrobot.cpp 使用。无 libusb 的环境即使禁用 HikRobot 也会构建失败。**修复**: 已移入 `if(SP_VISION_HAS_HIKROBOT)` 分支。 |
| 6 | tools/path.cpp:67 | 复用性硬编码 | 高 (**已修复**) | 安装空间路径写死上一个项目包名 `share/sp_vision25`, 换项目后运行时资源解析静默失效 —— 直接违背"可复用底层框架"前提。**修复**: 改为 `share/SP_VISION_PACKAGE_NAME`, 该宏由 tools/CMakeLists.txt 从顶层 `PROJECT_NAME` 注入。换项目只改 `project(...)` 即可。 |
| 7 | io/gimbal/gimbal.cpp:139-142,189-192 | 异常处理缺口 | 低 | 串口读写 catch 后仅 warn 不重抛 —— 对 I/O 属有意的容错设计 (配合重连), 建议补注释标明"best-effort, 由重连兜底"。 |
| 8 | tools/yaml.hpp:19,29 | 异常处理缺口 | 中 | `load`/`read` 读取失败直接 `exit(1)`。库代码内 `exit` 使调用方无法处理/清理 (RAII 析构被跳过)。若作为可复用库建议改抛异常由 main 决定。 |
| 9 | tools/thread_safe_queue.hpp:46-49 | 异常处理缺口 | 低 | `pop(T&)` 在 wait 返回后仍判空并 `cerr` 打印后**静默返回未修改的 value** —— 理论上 wait 谓词保证非空, 该分支应不可达, 但一旦触发调用方拿到未初始化值。可确认后移除死分支或改为断言。 |
| 10 | tools/extended_kalman_filter.cpp:66-67 | 数值/算法错误 | 高 (**已修复**, 见 #17) | 卡方阈值 `0.711` 是 df=4 的下 5% 分位, 应为上分位。**修复**: 见 #17, 阈值改为按自由度动态计算 `chi2_upper_95(dof)`。 |
| 11 | io/gimbal/gimbal.cpp:319-335 | 理解缺口 | 低 (复核后降级) | 接收 mode (GimbalToVision) 与发送 mode (VisionToGimbal) 是**方向相反的两个独立协议字段**, 语义不同属预期 (rx: 云台工作模式; tx: 控制/开火指令), 非笔误。保留说明以便新读者不误将两者对齐, 数值含义仍以下位机固件为准。 |
| 12 | io/usbcamera/usbcamera.cpp:184-188 | 理解缺口 | 低 | `camera_fps()` 返回 V4L `CAP_PROP_FPS` (设定值) 而非实测帧率, 与 HikRobot 的滑窗实测语义不一致。调用方若跨相机比较 FPS 需知晓差异。 |

#### 第二轮全项目复查 (#13~#28) — 状态标于每行

**内存/资源安全 (高危, 全部已修复)**
| # | 文件:行 | 类型 | 状态 | 说明 / 修复 |
|---|---|---|---|---|
| 13 | io/hikrobot/hikrobot.cpp:174 | 悬垂指针 | **已修复** | 非 Bayer 格式走 else 分支时 `img` 仍指向 SDK 缓冲 `raw.pBufAddr`, push 入队后 `MV_CC_FreeImageBuffer` 即释放 → 队列里悬垂 Mat。**修复**: else 分支加 `img = img.clone()` 再入队。 |
| 14 | io/hikrobot/hikrobot.cpp:12,96-106 | 未初始化指针 | **已修复** | `handle_` 构造未初始化, 无相机时 `capture_start` 提前 return 保留垃圾值, daemon 反复用它调 SDK → UB。**修复**: 构造初始化 `handle_(nullptr)`, `capture_stop` 开头判空即返回。 |
| 15 | io/hikrobot/hikrobot.cpp:224-247 | 资源泄漏 | **已修复** | `capture_stop` 前一步失败即 return 跳过后续清理 → 句柄泄漏。**修复**: 各清理步骤独立执行 (失败仅 warn 不 return), 结束置 `handle_=nullptr`; `capture_start` 中途失败路径也补齐 Destroy/Close 回滚。 |

**数值/算法错误 (EKF/数学, 全部已修复)**
| # | 文件:行 | 类型 | 状态 | 说明 / 修复 |
|---|---|---|---|---|
| 16 | tools/extended_kalman_filter.cpp:78-95 | 算法错误 | **已修复** | NIS 原用后验 x/P。**修复**: 改用先验新息 `innovation=z-h(x_prior)` 与先验 `S=H·P_prior·Hᵀ+R`, 同时 K/P 均基于 P_prior 计算。 |
| 17 | tools/extended_kalman_filter.cpp:98-102 | 数值错误 | **已修复** | 阈值 0.711 取成下分位。**修复**: 新增 `chi2_upper_95(dof)` (小自由度查表 + Wilson-Hilferty 近似), 阈值按**观测维度动态取**, 不写死 —— 换项目用不同量测模型也正确 (复用性)。 |
| 18 | tools/extended_kalman_filter.cpp:104-106 | 逻辑错误 | **已修复** | `nis_fail/nees_fail` 只置 1 不复位。**修复**: 每帧开头先置 0; 诊断残差键名通用化为 `residual_0/1/...`, 去掉绑定 RM 项目的 `residual_yaw/pitch/distance/angle`。 |
| 19 | tools/math_tools.cpp:113-121,186-194 | 边界/除零 | **已修复** | **修复**: `xyz2ypd_jacobian` 在 `x²+y²<1e-12` (目标在光轴) 时返回零矩阵; `get_abs_angle` 的 acos 参数 `std::clamp` 到 [-1,1] 防 NaN。 |

**并发 / 数据竞争 (全部已修复)**
| # | 文件:行 | 类型 | 状态 | 说明 / 修复 |
|---|---|---|---|---|
| 20 | io/usbcamera/usbcamera.hpp:42 | 数据竞争 | **已修复** | 裸 `bool quit_, ok_` 跨线程无同步。**修复**: 改 `std::atomic<bool>` (与 Gimbal/HikRobot 一致), 加 `<atomic>` 头。 |
| 21 | io/gimbal/gimbal.cpp (send/read/open/close) | 数据竞争 | **已修复** | `serial_` 被 send(用户线程)/read/重连并发访问无锁。**修复**: 新增 `serial_mutex_`, 在 `send`(两个重载)/`read`/`open_serial`/`close_serial` 处加锁; read 与 reconnect 不嵌套持锁, 无死锁。 |
| 22 | tools/logger.cpp:31-35 | 数据竞争 | **已修复** | 懒初始化无同步。**修复**: 改用 `std::call_once` + `std::once_flag`, 加 `<mutex>` 头。 |
| 23 | tools/exiter.cpp:8,16,18 | 未定义行为 | **已修复** | SIGINT handler 写裸 bool。**修复**: 改 `volatile std::sig_atomic_t exit_`, handler 写 1, `exit()` 判 `!=0`。 |

**标定数据一致性 (全部已修复)**
| # | 文件:行 | 类型 | 状态 | 说明 / 修复 |
|---|---|---|---|---|
| 25a | calibrate_handeye.cpp:30, robotworld:35 | 未初始化 | **已修复** | `read_q` 的 wxyz 未初始化。**修复**: 初始化为单位四元数 `w=1,x=y=z=0`, 提取失败打印 warning。 |
| 25b | calibration/capture.cpp:48 | 数据一致性 | **已修复** | 硬编码 `Size(10,7)` 与 yaml 7×7 冲突。**修复**: 从同一份 yaml 读 `pattern_cols/rows`, 与 calibrate_* 统一; 提示文案同步改。 |
| 25c | calibration/split_video.cpp:62 | 逻辑错误 | **已修复** | `>>` 跳行 + `getline` 混用致错位一行。**修复**: 跳行统一改 `getline`。 |

**构建/环境 (已修复 + 保留)**
| # | 文件:行 | 类型 | 状态 | 说明 / 修复 |
|---|---|---|---|---|
| 26 | tools/CMakeLists.txt:20 | 链接缺口 | **已修复** | spdlog 被 find_package 却无 target 链接。**修复**: `tools` 改为 PUBLIC 链接 `spdlog::spdlog fmt::fmt Eigen3::Eigen ${OpenCV_LIBS}` —— 任何复用 tools 的新项目自动继承, 无需重复 find_package。 |
| 27 | build.sh:35-37 | 逻辑错误 | **已修复** | 低内存分支绝对赋值抬高并行数。**修复**: 两个分支都加 `BUILD_JOBS > N` 条件, 取 min 语义。 |
| 28 | tools/thread_pool.hpp | 逻辑/资源 | 保留待定 | ThreadPool 析构丢弃未执行任务 / OrderedQueue id=0 丢弃 & 析构不 notify。**项目当前未使用该文件**, 属预留原语; 行为取舍 (是否排空、ID 起点) 留待实际用到时按需求定, 现在不擅改。 |

**保留 (设计取舍, 非缺陷)**
| # | 文件:行 | 类型 | 状态 | 理由 |
|---|---|---|---|---|
| 24 | tools/thread_safe_queue.hpp | 实时性 | 保留 | 满时丢新/丢旧由模板参数 `PopWhenFull` 控制, 是**使用方的场景选择**, 不应在框架层写死。相机/Gimbal 若需"丢旧留新"实例化时传 `true` 即可。属可配置行为, 非缺陷。 |
| 7 | io/gimbal/gimbal.cpp | 异常处理 | 保留 | 串口读写 catch 后仅 warn 是有意容错, 配合自动重连。 |
| 8 | tools/yaml.hpp | 异常处理 | 保留待定 | 读取失败 `exit(1)` 是已知取舍; 若未来做纯库分发可改抛异常, 目前不影响框架使用。 |

### 经复核非缺陷 (第二轮否掉的疑点)
- **两个 `centers_3d` 坐标系不同** (handeye 角点原点 z=0 / robotworld 板中心 x=0): 均为合法共面点集, `SOLVEPNP_IPPE` 会规范化任意平面; 两处对 OpenCV 手眼函数的参数顺序各自自洽, 结果与板系原点选择无关。有意设计, 非 bug。
- **findCirclesGrid 参数**: `CALIB_CB_SYMMETRIC_GRID` 就是默认值, calibrate_camera 显式传与其他文件用默认**等价**。
- **gimbal rx_data_ 锁**: `rx_data_` 只在 read_thread 内访问, 不跨线程; `state_/mode_` 读写均持 `mutex_`。锁保护完整。
- **camera.cpp 未判空 camera_**: 构造函数每条路径要么赋值要么抛异常, 不存在"构造成功但 camera_ 为空"。解引用安全。
- **thread_safe_queue pop 死分支** (原 #9): wait 谓词已保证非空, 判空分支不可达, 属冗余防御, 非真实风险。
- **crc16 字节序**: `(data[len-1]<<8)|data[len-2]` 对应小端追加约定, 与 get_crc16 产出一致 (前提: 发送端小端追加 CRC, RM 标准约定)。
- **PID 微分项符号**: `de=last_fdb_-fdb` 是 derivative-on-measurement 写法, 对恒定 set 符号正确, 且避免设定值突变的微分冲击。非缺陷 (首帧 last_fdb_=0 有一次初始冲击, 次要)。
- **usbcamera join 顺序/cap_mutex_**: 析构先 join daemon 再 join capture, 无并发 join 同一 thread 对象; close 与读帧均在 cap_mutex_ 下互斥。结构健壮 (唯一实际问题是 #20 的裸 bool)。

> 注: 原 #9 (pop 死分支) 经复核为非缺陷, 已移入本小节; 上方注解表保留其编号位置以便追溯。

### 未覆盖范围声明
- `io/serial/**` (vendored wjwwood/serial, ~2900 行) 与 `io/hikrobot/include/*.h` (厂商 SDK 头) 按 Tier C 处理, **未深读**。涉及串口底层或 MVS SDK 行为时请回这两处源码。
- 本仓库无 git, 无法提供精确 commit 基线; "理解缺口"类标注建议在有版本历史的上游仓库用 git blame 追溯作者意图。

---

## 附录: 符号索引

> 字母序。用 `grep <符号名>` 跳到对应模块段落或源文件。

| 符号 | 种类 | 文件 | 行 | 模块 |
|---|---|---|---|---|
| `Camera` | class | io/camera.hpp | 21 | io |
| `CameraBase` | class | io/camera.hpp | 11 | io |
| `check_crc16` | function | tools/crc.cpp | 85 | tools |
| `check_crc8` | function | tools/crc.cpp | 65 | tools |
| `delta_time` | function | tools/math_tools.cpp | 179 | tools |
| `draw_point` / `draw_points` / `draw_text` | function | tools/img_tools.cpp | 5/10/24 | tools |
| `ExtendedKalmanFilter` | class | tools/extended_kalman_filter.hpp | 11 | tools |
| `Exiter` | class | tools/exiter.hpp | 6 | tools |
| `eulers` | function | tools/math_tools.cpp | 15/76 | tools |
| `get_abs_angle` | function | tools/math_tools.cpp | 186 | tools |
| `get_crc16` | function | tools/crc.cpp | 70 | tools |
| `get_crc8` | function | tools/crc.cpp | 50 | tools |
| `Gimbal` | class | io/gimbal/gimbal.hpp | 75 | io |
| `GimbalMode` | enum | io/gimbal/gimbal.hpp | 55 | io |
| `GimbalState` | struct | io/gimbal/gimbal.hpp | 64 | io |
| `GimbalToVision` | struct | io/gimbal/gimbal.hpp | 20 | io |
| `HikRobot` | class | io/hikrobot/hikrobot.hpp | 17 | io |
| `limit_min_max` | function | tools/math_tools.cpp | 194 | tools |
| `limit_rad` | function | tools/math_tools.cpp | 8 | tools |
| `load` (yaml) | function | tools/yaml.hpp | 11 | tools |
| `logger` | function | tools/logger.cpp | 29 | tools |
| `OrderedQueue` | class | tools/thread_pool.hpp | 18 | tools |
| `PID` | class | tools/pid.hpp | 6 | tools |
| `read` / `read_or` (yaml) | function | tools/yaml.hpp | 25/33 | tools |
| `resolve_config_path` | function | tools/path.cpp | 110 | tools |
| `resolve_path_from_config` | function | tools/path.cpp | 115 | tools |
| `resolve_runtime_path` | function | tools/path.cpp | 80 | tools |
| `rotation_matrix` | function | tools/math_tools.cpp | 82 | tools |
| `source_root` | function | tools/path.cpp | 75 | tools |
| `square` | template fn | tools/math_tools.hpp | 50 | tools |
| `ThreadPool` | class | tools/thread_pool.hpp | 92 | tools |
| `ThreadSafeQueue` | class template | tools/thread_safe_queue.hpp | 14 | tools |
| `USBCamera` | class | io/usbcamera/usbcamera.hpp | 14 | io |
| `VisionToGimbal` | struct | io/gimbal/gimbal.hpp | 38 | io |
| `xyz2ypd` / `ypd2xyz` (+jacobian) | function | tools/math_tools.cpp | 103/139 | tools |

