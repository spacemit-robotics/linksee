# perceptive_grasp

Linksee 从 RGB-D 图像定位目标，选择顶抓或侧抓。云台负责找物，底盘按需转向和靠近。停车后重新定位，再由机械臂抓取、放置和归位。

首次使用请先准备环境并构建应用，再按[云台标定与移动抓取](#云台标定与移动抓取)配置设备。已完成标定可直接启动[移动抓取操作台](#移动抓取操作台)。

![perceptive_grasp 真机抓取链路](docs/assets/grasp-system-flow-v2.svg)

同一套抓取流程支持以下三种部署。真机相机可选 RealSense D435i 或 `spacemit_las2`。

| 部署方式 | 设备及执行后端 | 位置 |
| --- | --- | --- |
| Linksee 真机 | `manipulation` 控制 SO101 与夹爪；内置底盘驱动 | K3 |
| MuJoCo 同机 | UR5e + Robotiq 2F-85（`manipulation`） | 服务与 pipeline 同机 |
| MuJoCo 跨机 | 同上 | 服务在 PC，pipeline 在 K3 |

仿真部署分两个进程：服务端 `mujoco_grasp_sim_server` 读
`config/grasp_pipeline_manipulation_mujoco.yaml`；抓取端 `perceptive_grasp` 读
`config/grasp_pipeline_manipulation_remote.yaml`。同机连 `127.0.0.1:9090`，跨机走 SSH
端口转发，pipeline 仍用该回环地址。

## 1. 功能范围

- 真机 RGB-D 后端：RealSense D435i、`spacemit_las2`；另有本地和远程 MuJoCo 后端。
- YOLOv8-Seg 检测和分割目标，并在连续感知中关联目标实例。
- 由分割掩码和深度估计目标点云、桌面平面、三维尺寸和水平主轴。
- 按三维形状和候选可执行性选择顶抓或侧抓，生成对应路径。
- 按云台实测角度更新相机外参，底盘停稳后重新定位。
- 动作前验证工作空间、逆运动学、关节限制、桌面间隙和完整路径。
- 执行接近、夹取、抬升或退出、放置、归位和失败恢复。
- 可选本地语音桥：接收抓取、取消、结束命令并播报状态。

面向桌面或近距离单目标抓取。底盘辅助不含导航、避障和全局路径规划。

## 2. 系统组成

| 模块 | 实现 | 作用 |
|---|---|---|
| RGB-D 输入 | RealSense D435i / `spacemit_las2` / MuJoCo | 输出像素对齐的彩色图、深度图和内参 |
| 目标检测 | `vision_service` / OpenCV DNN | 运行 YOLOv8-Seg，输出类别、检测框和掩码 |
| 任务控制 | `grasp_pipeline` | 目标关联、策略锁定、动作后重感知、失败恢复 |
| 抓取规划 | `grasp_planner` / `grasp_geometry` | 估计点云和桌面平面，生成并验证候选 |
| 机械臂执行 | `manipulation` | 统一控制 SO101 或仿真机械臂与夹爪 |
| 手眼与云台标定 | `linksee-calibrate` / `manipulation` | 求解参考外参和俯仰转轴 |
| 底盘辅助 | `src/chassis/`（内置） | 转向、短步靠近、停车 |
| 操作台 | `linksee-console` | 视频、抓取、手动控制和恢复 |
| 语音交互 | `spacemit_audio` / VAD / ASR / TTS | 接收命令并播报状态 |
| MuJoCo 仿真 | UR5e / Robotiq 2F-85 场景 | 物理仿真、模拟 RGB-D 相机与执行器 |

仿真模式用仿真相机和执行器替代真实硬件，机械臂与夹爪分别用 `mujoco_ur5e` 和
`mujoco_robotiq_2f85` 驱动，与真机共用同一套设备接口。

## 3. 准备环境

真机部署按以下顺序准备；仅运行仿真时，直接按[仿真运行](#7-仿真运行)安装依赖和构建。

1. 按[方案依赖](docs/sdk_dependencies.md)下载源码，安装系统依赖，构建依赖组件，并获取视觉和语音模型。
2. 按[硬件部署](docs/hardware_setup.md)连接 RGB-D 相机、机械臂、底盘和音频设备。

## 4. 配置

首次部署先填写模板 [`config/grasp_pipeline.yaml`](config/grasp_pipeline.yaml)，安装应用后再标定。现场结果统一保存在当前目录的 `calibration/`。

**串口**：使用 `/dev/serial/by-id/` 下的稳定路径。机械臂与夹爪在 `config/devices/linksee_so101.yaml` 中共用串口，底盘和云台各用独立串口。底盘路径填入 `mobile_base.dev_path`。

**舵机校准**：按本台 SO101 的零位和行程标定，不复制其他设备的参数。

**手眼标定**：先固定云台，改变机械臂姿态采集 15 组样本；再固定标定板，改变云台角度拟合转轴。操作步骤见[标定指南](docs/hand_eye_calibration.md)。

**RGB-D**：选后端并填设备、模型、标定参数。LAS2 还须在 `camera.spacemit_las2.serial` 登记
本台相机序列号或固定资产编号。

各类配置的职责（路径相对各自配置文件解析）：

| 配置 | 内容 |
| --- | --- |
| 设备配置 | 驱动、连接、限位和夹爪端点 |
| `manipulator.model` | 关节链 |
| `manipulator.calibration_resources` | 标定采集绑定的校准文件 |

## 5. 构建、安装与检查

### 5.1 构建并安装 K3 程序

先按[方案依赖](docs/sdk_dependencies.md#4-构建-sdk-组件)安装视觉和 `manipulation` 组件。底盘驱动随应用构建。以下配置包含 RealSense 和本机、远程 MuJoCo：

```bash
cd ~/spacemit_robot
source build/envsetup.sh
cd application/ros2/linksee/perceptive_grasp
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PREFIX" \
  -DCMAKE_PREFIX_PATH="$PREFIX" \
  -DOpenCV_DIR=/usr/lib/riscv64-linux-gnu/cmake/opencv4 \
  -DX86_STANDALONE=OFF \
  -DUSE_OPENCV_DNN=OFF \
  -DUSE_MOCK_EXECUTOR=OFF \
  -DENABLE_MUJOCO_EXECUTOR=ON \
  -DENABLE_REMOTE_MUJOCO=ON \
  -DENABLE_LAS2_CAMERA=OFF \
  -DENABLE_WEBRTC_AEC=OFF \
  -DENABLE_ROS2_VOICE=OFF
cmake --build build -j2
cmake --install build
```

程序安装到 `$PREFIX/bin`，配置、URDF、场景和脚本安装到 `$PREFIX/share/perceptive_grasp`。`perceptive_grasp` 是结构化日志启动器，`perceptive_grasp_core` 是运行 pipeline 的 C++ 程序；正常运行使用启动器。`debug_grasp` 提供感知与规划诊断入口。

LAS2、WebRTC 软件回声消除和 ROS 2 语音话题桥是可选功能。准备对应依赖后，重新配置相应的 `ENABLE_*` 选项并构建安装。本地语音桥不依赖 ROS 2 语音话题桥；上述构建使用语音时，将配置中的 `voice.echo_cancellation.mode` 设为 `half_duplex`，或使用音频设备提供的 `hardware_aec`。

### 5.2 检查安装与配置

以下命令只显示帮助或检查配置，不初始化相机、机械臂或底盘：

```bash
"$PREFIX/bin/perceptive_grasp" --wrapper-help
"$PREFIX/bin/perceptive_grasp" \
  --config "$PREFIX/share/perceptive_grasp/config/grasp_pipeline.yaml" \
  --validate-config
"$PREFIX/bin/debug_grasp" --help
```

输出包含 `[Config] valid` 时，配置结构和字段取值通过检查。该检查不确认模型文件、设备连接或现场标定结果。

`config/` 提供模板，真机运行使用标定后生成的 `calibration/config/grasp_pipeline_mobile_pickup.yaml`。

### 5.3 检查真机运行环境

完成[云台标定与移动抓取配置](#云台标定与移动抓取)后，可只读查看运行环境：

```bash
source ~/.venv-grasp/bin/activate
python3 scripts/check_runtime_env.py \
  --config calibration/config/grasp_pipeline_mobile_pickup.yaml \
  --build-dir "$PREFIX/bin" \
  --no-fix
```

检查脚本会同时验证启动器和核心程序。环境可运行时，最后一行显示：

```text
[SUMMARY] ready
```

## 6. 运行抓取

**以下命令会驱动机械臂和底盘。启动前清理机器人工作空间，确认急停和断电装置可用，并保持人员远离运动范围。**

启动时会自动给机械臂和夹爪上扭矩。机械臂应处于空载、支撑可靠的状态。

首次使用先[生成操作台配置](#生成操作台配置)。命令行和操作台不能同时占用设备。以下示例抓取香蕉：

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
source ~/spacemit_robot/build/envsetup.sh
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana
```

只检查感知与路径时使用 `--plan-only`，该模式跳过使能，也不会发送机械臂、夹爪或底盘运动命令：

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana --plan-only
```

现场要求先手动使能机械臂和夹爪时，可在抓取命令中加 `--no-enable`。该参数只跳过启动使能。设备已经使能时，机械臂、夹爪和底盘仍可按任务移动。

### 云台标定与移动抓取

在应用目录按[标定指南](docs/hand_eye_calibration.md#6-so101-与俯仰云台重新标定)依次完成机械臂校准、云台示教、手眼标定和转轴拟合。随后在同一目录生成抓取配置。

#### 生成操作台配置

示例中的数字是云台位置（ticks），请换成本机标定值。第一档用于近抓，其余用于搜索。选取 2–8 档，距拟合区间端点至少 12 ticks，档间差值大于 24 ticks。

按需选择一条命令：

| 运行方式 | 生成命令 |
| --- | --- |
| 底盘保持静止，允许云台搜索 | `linksee-calibrate mobile 1710 1766 1820` |
| 允许底盘自动转向和前进 | `linksee-calibrate mobile 1710 1766 1820 --automatic` |

命令生成 `calibration/config/grasp_pipeline_mobile_pickup.yaml`，不覆盖已有文件。后续直接编辑这份配置。

**自动模式不避障，也不逐步询问。** 启动前确认底盘串口、速度和行程，清空转动范围、行驶路径和放置区，确保现场可急停。

生成的配置沿用本轮标定和抓取参数，启用直接顶抓和模型预热。使用三维截面选点时，将 `grasp.top.position_source` 设为 `point_cloud_sections`。开口、侧缘偏移和刹车余量见[抓取配置](docs/grasp_config.md)。

在工作目录先检查当前视角的规划。确认现场可运动后，去掉 `--plan-only` 执行抓取。`--live-view` 用于查看画面。

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana --plan-only
```

#### 搜索、靠近与选点

1. **搜索**：从当前视角开始，依次切换云台角度。所有视角都找不到目标时结束任务。
2. **靠近**：自动模式下，底盘按需转向、分段前进。每次停车后重新定位，结合里程和刹车距离决定下一步。无法确认停车或持续无进展时停止。
3. **选点**：顶抓沿物体长轴比较三维截面。排除深度不足、夹爪开口不够或路径不可达的截面，优先选中段，固定爪落在侧缘。
4. **抓放**：路径允许时直接顶抓，否则先到观察位。夹取后确认持物，再放置、归位。

规划图中的蓝线表示长轴，红线表示被排除的截面，绿线表示选中截面，十字表示固定爪落点。按实际夹爪开口核对可夹宽度。固定爪容易压到物体时，小幅增大 `grasp.top.fixed_jaw_edge_offset_m`，单位为米，并重新检查另一侧夹指的空间。

### 在浏览器监看相机

在 K3 上用抓取任务的配置启动相机预览。

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --camera-preview
```

在 K3 浏览器打开 [相机监看](http://127.0.0.1:8765/)。从另一台设备访问时，在命令中用 `--view-host` 指定 K3 的可达 IP，再用该地址访问端口 `8765`。网页并排显示彩色图和对齐后的深度图。

给预览命令加 `--target banana` 可在直播中标出香蕉的检测框。要查看抓取点，使用 `--plan-only --live-view` 生成一次抓取规划。

按 `Ctrl+C` 关闭相机预览。给抓取命令加 `--live-view`，可在任务运行时查看检测框和抓取点。最近一次规划保留规划时刻的彩色图与深度图，十字标记同一帧上的抓取点。单次抓取成功并归位后，程序自动退出并关闭视频流。抓取失败或用 `--plan-only --live-view` 查看规划结果时，按 `Ctrl+C` 结束查看。

使用三维截面顶抓时，十字标记固定爪落点。若固定爪下降时碰到物体，可在抓取配置中微调 `grasp.top.fixed_jaw_edge_offset_m`。Linksee 示例先按下探高度对照目标轮廓，最多向外修正 5 mm，再向外留 1 mm。详见[抓取配置](docs/grasp_config.md)。

### 移动抓取操作台

在 K3 的 `perceptive_grasp` 工作目录加载 SDK 环境后启动：

```bash
linksee-console
```

默认在 K3 本机监听端口 `8765`。远程访问时用 `--host` 指定可信网络上的 K3 地址。请妥善保管配对链接和密钥。切换到独立 CLI 前先退出操作台。

打开终端打印的配对链接，可同时查看彩色图和对齐深度图。点击 **接管控制** 后读取 SO101 五轴角度、夹爪开度、负载和扭矩状态。其他已配对页面可同时监看。操作台默认读取 `calibration/config/grasp_pipeline_mobile_pickup.yaml`，可用 `--config` 指定本站配置，用 `--target banana` 在预览上标出检测框。

RealSense 和 SO101 可启用 `mobile_pickup.fast_cycle`。操作台在预览时预热模型，连续任务复用相机和模型，每次重新读取设备状态和图像。取消或失败后重新启动预览。修改配置、设备计划、标定或模型后，停稳并重启操作台。

`CONSOLE_TASK` 从接收任务计时，直到程序交还设备。任务开始后等待模型就绪的时间也计入耗时。

固定配对密钥可保存在 K3 当前用户的 `~/.config/linksee-console/pairing-key` 中，每次启动操作台时读取。打开操作台地址后输入该密钥即可配对。

| 操作 | 设备行为 |
| --- | --- |
| 开始抓取 | 输入目标类别（如 `banana`、`carrot`），执行一次抓取。启用底盘联动时自动对齐。 |
| 只规划 | 使用当前相机画面验证目标与抓取路径，查看任务日志和规划图。 |
| 底盘控制 | 自动接近模式支持点动和长按。长按方向键行驶，松开请求停车。键盘可用空格或回车。 |
| 关节 ＋ / − | 每次点动一个关节（1°、3° 或 5°），受设备与应用关节行程限制。点击前请观察周边间隙。 |
| 开合与扭矩 | 张开至配置的 `place.release_open`，闭合目标为 0。机械臂与夹爪分别使能、卸力。机械臂卸力前应托住，夹爪卸力前应承接物体。 |
| 停止并保持 | 中断当前操作并请求设备保持，由设备反馈确认结果。现场紧急情况使用物理急停。 |
| 重新连接 | 现场排除异常后重新建立设备会话，读取最新反馈。使能与后续运动须另行选择。 |
| 空爪归位 | 确认夹爪已收空、机械臂静止后走已有的 Home 路径。 |
| 移至放置位并归位 | 抓取中断后，机械臂从当前姿态持物移至配置的放置位，核验到位后松爪、收爪并归位。已在放置位时可直接核验。须启用 `place.verify_wrist_by_pose`。 |

底盘启动前，机械臂须静止、夹爪须闭合且为空。长按期间，窗口失焦、触控取消或按住信号过期会触发刹车。操作台通过轮速确认停车后才接受下一次运动，视频预览在行驶中持续更新。

左右转使用 `mobile_base.angular_speed`（默认 1.2 rad/s），并受 `mobile_base.max_angular` 限制。点动每次最多 350 毫秒。需要连续转向时，选择「长按行驶」。

手动点动在预计动作时间内未到位时，操作台请求保持并读取关节反馈。关节已沿指令方向移动且剩余误差在 1° 以内时，页面显示实际移动量和剩余误差，可继续点动。若关节没有明显移动、其他关节偏移超过 1° 或停稳反馈异常，请核对现场状态，再点击 **重新连接**。

切换到后台或关闭控制页会释放控制权，控制链路超过 8 秒未续约也会中断操作。服务默认监听本机；远程使用时绑定 K3 的受信网络地址，连接链接仅交给现场操作者。抓取期间由任务独占设备，手动点动暂时锁定。点击 **中断任务并安全收尾** 会走 CLI 的中断流程，机械臂可能执行放置或归位。任务结束后页面恢复相机预览，可继续选择目标。按 `Ctrl+C` 退出操作台。


连续抓取：

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana --loop
```

连续抓取次数没有上限。每轮完成或失败恢复后，pipeline 返回观察位并立即检测下一轮目标。

- 指定 `--target` 时只处理该类别；省略该参数时选择画面中稳定的最佳候选。
- 循环模式不区分上一轮目标，视野内满足条件的目标可以再次被抓取。
- 按一次 `Ctrl+C` 后，程序停止启动下一轮，完成安全归位后退出。

排查 RGB-D 输入、OpenCL、机械臂、运动学或底盘驱动时增加 `--debug` 来查看更多日志：

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana --debug
```

启动本地语音控制前，按[语音控制](docs/voice_control.md)准备模型和音频设备，并选择与构建匹配的回声处理方式：

```bash
source ~/.venv-grasp/bin/activate
perceptive_grasp \
  --voice-control \
  --config calibration/config/grasp_pipeline_mobile_pickup.yaml
```

使用 Qwen3-ASR 后端启动真机语音抓取：

```bash
source ~/.venv-grasp/bin/activate
perceptive_grasp \
  --voice-control \
  --asr-backend qwen3_asr \
  --config calibration/config/grasp_pipeline_mobile_pickup.yaml
```

命令行参数只覆盖本次运行使用的 ASR 后端，不修改配置文件中的默认值。

## 7. 仿真运行

示例使用 UR5e、Robotiq 2F-85 和固定式 RGB-D 相机，将绿色区域内的物体搬运到红色区域。

- **部署方式**：仿真服务与 pipeline 在同一台 PC 或 K3 运行；跨机时由 PC 运行仿真服务，K3 运行 pipeline。
- **设备后端**：使用 `manipulation` 共享仿真，机械臂、夹爪和模拟 RGB-D 相机共用一个物理世界，不连接真实设备。

### 7.1 安装与构建

在 SDK 根目录执行。显示窗口和模拟相机均需要 X11 桌面会话；K3 使用带 EGL/GLES 图形驱动的桌面镜像，并先登录桌面。

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config git python3 ca-certificates libopencv-dev \
  libyaml-cpp-dev liburdfdom-dev libglfw3-dev libgl1-mesa-dev libx11-dev
cd application/ros2/linksee/perceptive_grasp
python3 scripts/run_manipulation_simulation.py build
```

构建自动获取缺失的 MuJoCo 和场景资源，构建产物放在 `build_manipulation/`，不覆盖真机安装。

K3 使用 X11/gl4es，PC 使用 GLFW/OpenGL。示例启用仿真颜色分割，未安装 YOLO 模型时也可运行；此设置不用于真机。

已按第 5 节安装 K3 程序时，可直接使用安装的仿真服务与客户端，无需另建示例目录。启动命令见[安装目录运行](docs/simulation.md#安装目录运行)。该构建使用 VisionService，需按[方案依赖](docs/sdk_dependencies.md#5-准备检测模型)准备 YOLO 模型和标签。

### 7.2 本机运行

同机部署在一台 PC 或 K3 上分别启动服务和 pipeline。`serve` 读取服务配置 `config/grasp_pipeline_manipulation_mujoco.yaml`：

```bash
python3 scripts/run_manipulation_simulation.py serve
```

保持服务运行，在同一目录的另一终端执行。`grasp` 读取客户端配置 `config/grasp_pipeline_manipulation_remote.yaml`，通过 `127.0.0.1:9090` 连接服务：

```bash
python3 scripts/run_manipulation_simulation.py grasp apple
```

目标可选 `apple`、`banana`、`cube`、`cup`；前三种使用顶抓，杯子使用侧抓。

- **窗口操作**：鼠标旋转、平移和缩放；`serve --no-viewer` 关闭窗口，但模拟相机仍需要图形上下文。
- **场景状态**：切换目标保留场景状态，重新启动服务恢复初始场景。

### 7.3 PC 显示、K3 远程抓取

跨机部署沿用同机部署的两份配置。PC 按第 7.2 节启动仿真服务；K3 运行 pipeline，通过 SSH 端口转发连接服务。在 K3 的 SDK 根目录执行：

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config python3 openssh-client \
  libopencv-dev libyaml-cpp-dev liburdfdom-dev
cd application/ros2/linksee/perceptive_grasp
python3 scripts/run_manipulation_simulation.py build --client-only
read -rp "PC SSH 地址（用户@主机）: " SIM_PC
ssh -N -L 9090:127.0.0.1:9090 "$SIM_PC"
```

保持 SSH 转发，在 K3 同一目录的另一终端执行：

```bash
python3 scripts/run_manipulation_simulation.py grasp apple --client-only
```

K3 客户端不需要本机显示器或 MuJoCo。服务仅监听回环地址；SSH 转发将 K3 的 `127.0.0.1:9090` 接到 PC 的同一端口，客户端配置无需改为 PC 的 IP 地址。

抓持在双指接触后建立约束，是仿真简化，不代表纯摩擦抓持或真机抓稳结果。

仿真服务统一使用 `manipulation` 的设备控制、物理世界与渲染接口。服务地址、场景配置和语音接入见[仿真运行](docs/simulation.md)。

## 8. 文档导航

- [方案依赖](docs/sdk_dependencies.md)（操作指南）：安装依赖、构建 SDK 组件、准备检测和语音模型。
- [硬件部署](docs/hardware_setup.md)（操作指南）：连接硬件、配置设备权限、验证 RGB-D 相机和串口。
- [抓取配置](docs/grasp_config.md)（参考）：说明配置文件字段、默认值、单位和约束。
- [手眼标定](docs/hand_eye_calibration.md)（操作指南）：生成标定板、采集数据、求解并写回标定结果。
- [语音控制](docs/voice_control.md)（操作指南）：配置 ASR/TTS 并启动本地语音桥。
- [仿真运行](docs/simulation.md)（操作指南）：将仿真服务与 pipeline 部署在同一台 PC 或 K3，或分别部署在 PC 和 K3。
- [故障诊断](docs/debugging.md)（操作指南）：定位感知、规划、执行、底盘和性能问题。
- [pipeline 状态机](docs/pipeline_state_machine.md)（说明）：介绍状态转换、异步动作、输出事件和失败终态。
- [抓取方案](docs/grasping_approaches.md)（说明）：介绍感知定位、抓取规划、底盘介入条件和方案边界。

## 9. 许可证与第三方资源

`perceptive_grasp` 使用 [Apache License 2.0](../LICENSE)。MuJoCo 模型、网格和纹理的来源、固定版本及许可证见[仿真资源声明](simulation/mujoco/LICENSES.md)。
