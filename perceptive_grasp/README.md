# perceptive_grasp

面向桌面场景的闭环视觉抓取方案：从 RGB-D 图像识别目标、恢复三维位置与形态，据此选择抓取
方式、验证运动路径并驱动机械臂完成抓取与放置。目标超出舒适抓取区时，底盘先短距离对齐，停
车后重新感知再规划。语音交互是可选入口。

安装俯仰云台时，先完成[云台标定与移动抓取](#云台标定与移动抓取)，再启动[浏览器操作台](#移动抓取操作台)。下图展示固定相机的基本流程。

![perceptive_grasp 真机抓取链路](docs/assets/grasp-system-flow-v2.svg)

同一套 pipeline 支持三种部署，共用感知、规划、任务控制和语音接口。固定相机使用
`config/grasp_pipeline.yaml`，RGB-D 输入可选 RealSense D435i 或 `spacemit_las2`。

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
- 规划阶段控制底盘短距离调整，停车后重感知重规划。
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
| 手眼标定 | `manipulation` 标定会话 | 采集静止姿态与图像，求解导出外参 |
| 底盘辅助 | `src/chassis/`（内置） | 调整机器人与目标的相对位置 |
| 语音交互 | `spacemit_audio` / VAD / ASR / TTS | 接收命令并播报状态 |
| MuJoCo 仿真 | UR5e / Robotiq 2F-85 场景 | 物理仿真、模拟 RGB-D 相机与执行器 |

仿真模式用仿真相机和执行器替代真实硬件，机械臂与夹爪分别用 `mujoco_ur5e` 和
`mujoco_robotiq_2f85` 驱动，与真机共用同一套设备接口。

## 3. 准备环境

真机部署按以下顺序准备；仅运行仿真时，直接按[仿真运行](#7-仿真运行)安装依赖和构建。

1. 按[方案依赖](docs/sdk_dependencies.md)下载源码，安装系统依赖，构建依赖组件，并获取视觉和语音模型。
2. 按[硬件部署](docs/hardware_setup.md)连接 RGB-D 相机、机械臂、底盘和音频设备。

## 4. 配置

主配置文件 [`config/grasp_pipeline.yaml`](config/grasp_pipeline.yaml)。首次部署至少完成四项：
串口路径、RGB-D 后端、手眼标定、音频设备。

**串口**：`config/devices/linksee_so101.yaml` 里机械臂和夹爪的 `options.port` 填同一个稳定
路径（用 `/dev/serial/by-id/...`，别写 `ttyACM0`，插拔顺序会变）；底盘串口在主配置里设。

**舵机校准文件**：把本台 SO101 的校准文件放进应用配置目录，不要借用其他设备的偏置和行程。

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
read -erp "本台 SO101 校准文件目录: " SO101_CALIBRATION
cp -n "$SO101_CALIBRATION/so101_calibration.json" config/devices/
cp -n "$SO101_CALIBRATION/so101_gripper_calibration.json" config/devices/
```

首次使用须先跑 `so101-calibrate` 完成舵机校准；手眼标定不替代它。

**手眼标定**：固定相机和末端标定板后，采集 15 个静止姿态并求解外参。

```bash
source ~/spacemit_robot/build/envsetup.sh
source ~/.venv-grasp/bin/activate
python3 scripts/calibrate_hand_eye.py --installation-id linksee_site \
  --charuco-squares-x 4 --charuco-squares-y 5 \
  --charuco-square-length 0.020 --charuco-marker-length 0.014 \
  --num-poses 15 --dataset-dir output/hand_eye
python3 scripts/calibrate_hand_eye.py --solve-only --installation-id linksee_site \
  --dataset-dir output/hand_eye --apply-config config/grasp_pipeline.yaml
```

示例用 4 × 5 ChArUco 板，方格 20 mm、标记 14 mm，参数须与实测尺寸一致。板到相机默认限
0.10~0.40 m，推荐 0.20~0.30 m；工作空间深、需要更远样本时加 `--max-distance 0.60`，远距
样本只补覆盖，近距仍应占多数。

- 采集时按现场规程调整姿态并停止，退出其他控制程序后按回车（输入 `CAPTURE` 等效）。采集
  只读设备，不使能、不释放力矩、不运动。
- 标定板须相对模型末端刚性固定，采集期间不得改变夹爪开度。
- 数据目录不可覆盖；采集与导出使用同一安装标识。

标定板生成和质量要求见[手眼标定](docs/hand_eye_calibration.md)。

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

先按[方案依赖](docs/sdk_dependencies.md#4-构建-sdk-组件)安装底盘、视觉和 `manipulation` 组件。以下配置包含 VisionService、真实硬件执行器、RealSense 后端以及本机和远程 MuJoCo：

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

后续现场配置和运行示例使用源码目录中的 `config/`。安装程序也可通过 `--config` 使用该目录；修改后的配置需要重新安装，才会更新 `$PREFIX/share/perceptive_grasp/config/`。

### 5.3 检查真机运行环境

完成硬件部署、模型下载和设备配置后，执行只读运行环境检查：

```bash
source ~/.venv-grasp/bin/activate
python3 scripts/check_runtime_env.py \
  --config config/grasp_pipeline.yaml \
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

抓取指定目标：

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
source ~/spacemit_robot/build/envsetup.sh
"$PREFIX/bin/perceptive_grasp" \
  --config config/grasp_pipeline.yaml \
  --target banana
```

只检查感知与路径时使用 `--plan-only`，该模式跳过使能，也不会发送机械臂、夹爪或底盘运动命令：

```bash
"$PREFIX/bin/perceptive_grasp" \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --plan-only
```

现场要求先手动使能机械臂和夹爪时，可在抓取命令中加 `--no-enable`。该参数只跳过启动使能。设备已经使能时，机械臂、夹爪和底盘仍可按任务移动。

### 云台标定与移动抓取

按[标定指南](docs/hand_eye_calibration.md#6-so101-与俯仰云台重新标定)依次完成 SO101 校准、云台示教、手眼标定和转轴拟合。仅需按当前角度更新外参时，使用 `calibration/config/grasp_pipeline_pitch.yaml`。需要自动搜索或操作台时，在同一工作目录生成配置。

#### 生成操作台配置

首个数字是近抓角度，其余为搜索角度，单位均为 ticks。请换成本机标定值。共选 2–8 个位置，距拟合区间两端至少 12 ticks，任意两档相差大于 24 ticks。

按是否需要底盘移动，**只执行其中一条**。

| 运行方式 | 生成命令 |
| --- | --- |
| 底盘保持静止，允许云台搜索 | `linksee-calibrate mobile 1710 1766 1820` |
| 允许底盘自动转向和前进 | `linksee-calibrate mobile 1710 1766 1820 --automatic` |

生成命令只校验并写入 `calibration/config/grasp_pipeline_mobile_pickup.yaml`，保留已有文件。已有现场配置时直接编辑该文件，用 `perceptive_grasp_core --config calibration/config/grasp_pipeline_mobile_pickup.yaml --validate-config` 核对。

**自动模式没有避障，也不逐步询问。** 生成前核对源配置的 `mobile_base.dev_path`、速度和行程。启动抓取前清空车身转动范围、行驶路径和放置区，确保现场可急停。首次使用建议先保持底盘静止。

生成时沿用 `grasp_pipeline_pitch.yaml` 的机械臂、标定和抓取参数，重新生成 `mobile_pickup` 设置。升级不会改写现场配置。要使用三维截面选点，请核对 `grasp.top.position_source` 为 `point_cloud_sections`，并按[抓取配置](docs/grasp_config.md)检查夹爪净开口、侧缘偏移和刹车余量。

在工作目录先检查当前视角的规划。确认现场可运动后，去掉 `--plan-only` 执行抓取。`--live-view` 用于查看画面。

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_mobile_pickup.yaml --target banana --plan-only
```

#### 搜索、靠近与选点

1. 从当前视角找目标。看不到时依次切换已标定的角度。所有视角都找不到就结束任务。
2. 自动模式下，目标偏侧时先转向，距离较远时短步靠近。每次停车都刷新图像并重新定位。程序结合视觉进展、实测里程和刹车余量决定下一步。无法确认停车或对齐持续无进展时停止。
3. 顶抓采用 `point_cloud_sections` 时，沿物体长轴比较多个三维截面。先检查有效深度、开口和路径，在可行截面中优先选择中段。固定爪落在截面侧缘。不同物体共用此规则。
4. 生成的配置启用 `direct_top_grasp` 和 `fast_cycle`。满足路径条件时可直接接近，必要时经观察位。夹取后检查持物，再放置和归位。

规划图中的蓝线表示长轴，红线表示被排除的截面，绿线表示选中截面，十字表示固定爪落点。按实际夹爪开口核对可夹宽度。固定爪容易压到物体时，小幅增大 `grasp.top.fixed_jaw_edge_offset_m`，单位为米，并重新检查另一侧夹指的空间。

### 在浏览器监看相机

在 K3 上用抓取任务的配置启动相机预览。

```bash
perceptive_grasp --config config/grasp_pipeline.yaml --camera-preview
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

使用 RealSense 和 SO101 时，可在抓取配置的 `mobile_pickup` 下设置 `fast_cycle: true`，重启操作台生效。操作台在预览时加载检测模型，抓取或只规划成功后保持相机和模型运行。下一次任务重新读取设备反馈、云台位置和图像，独立规划。取消或失败后重新启动预览。修改抓取配置、设备计划或标定文件后，停稳并重启操作台。抓取配置或设备计划变化时，操作台拒绝新的运动请求。

操作台用 `CONSOLE_TASK` 记录从开始处理任务到抓取程序交还设备的耗时，包括底盘调整、放置和归位。任务开始前已完成的预热不计时，开始后等待模型就绪的时间计入任务。更换模型文件后请重启操作台。

固定配对密钥可保存在 K3 当前用户的 `~/.config/linksee-console/pairing-key` 中，每次启动操作台时读取。打开操作台地址后输入该密钥即可配对。

| 操作 | 设备行为 |
| --- | --- |
| 开始抓取 | 输入目标类别（如 `banana`、`carrot`）后点击，执行与 CLI 相同的一次任务。启用自动转向后，底盘朝偏左或偏右的目标转向，停稳后重新定位，再按距离接近并抓取。 |
| 只规划 | 使用当前相机画面验证目标与抓取路径，查看任务日志和规划图。 |
| 底盘控制 | 在自动接近配置下，默认点按方向键走一个短步。选择 **长按行驶** 后，按住前进、后退、左转或右转可持续行驶，松开即刹车。键盘可聚焦方向键后按住空格或回车。 |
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
"$PREFIX/bin/perceptive_grasp" \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --loop
```

连续抓取次数没有上限。每轮完成或失败恢复后，pipeline 返回观察位并立即检测下一轮目标。

- 指定 `--target` 时只处理该类别；省略该参数时选择画面中稳定的最佳候选。
- 循环模式不区分上一轮目标，视野内满足条件的目标可以再次被抓取。
- 按一次 `Ctrl+C` 后，程序停止启动下一轮，完成安全归位后退出。

排查 RGB-D 输入、OpenCL、机械臂、运动学或底盘驱动时增加 `--debug` 来查看更多日志：

```bash
"$PREFIX/bin/perceptive_grasp" \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --debug
```

启动本地语音控制前，按[语音控制](docs/voice_control.md)准备模型和音频设备，并选择与构建匹配的回声处理方式：

```bash
source ~/.venv-grasp/bin/activate
"$PREFIX/bin/perceptive_grasp" \
  --voice-control \
  --config config/grasp_pipeline.yaml
```

使用 Qwen3-ASR 后端启动真机语音抓取：

```bash
source ~/.venv-grasp/bin/activate
"$PREFIX/bin/perceptive_grasp" \
  --voice-control \
  --asr-backend qwen3_asr \
  --config config/grasp_pipeline.yaml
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
