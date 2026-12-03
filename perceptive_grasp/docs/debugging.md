# 故障诊断

## 1. 准备诊断环境

进入项目目录并加载运行环境：

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
source ~/spacemit_robot/build/envsetup.sh
source ~/.venv-grasp/bin/activate
```

运行环境检查：

```bash
python3 scripts/check_runtime_env.py \
  --config config/grasp_pipeline.yaml
```

检查结果中的 `perceptive_grasp launcher` 对应结构化日志启动器，`perceptive_grasp core` 对应实际运行抓取 pipeline 的 C++ 程序，二者都必须可执行。

硬件、权限、运行库和模型均可用时，最后一行显示：

```text
[SUMMARY] ready
```

出现 `[FAIL]` 时，先按相邻的 `[SUGGEST]` 修正配置或权限。设备连接和用户组设置见[硬件部署](hardware_setup.md)，软件和模型准备见[方案依赖](sdk_dependencies.md)。

排查第三方运行库、机械臂驱动、运动学或底盘驱动时，为主程序增加 `--debug`：

```bash
./build/perceptive_grasp \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --debug
```

`--debug` 显示完整模块日志。默认模式输出 pipeline 结构化日志和模块错误。

## 2. 排查 RGB-D 取图

使用 `debug_view` 验证当前 `camera.type` 选择的相机后端：

```bash
./build/debug_view \
  --config config/grasp_pipeline.yaml \
  --no-detect \
  --frames 3 \
  --output /tmp/debug_camera
```

命令成功后，`/tmp/debug_camera` 中生成：

- `frame_001_color.png`：彩色图像。
- `frame_001_depth.png`：深度伪彩色图。

依次确认：

1. 彩色图像清晰，目标没有被裁切或严重遮挡。
2. 目标表面的深度连续，黑色无效区域没有覆盖主要抓取位置。
3. 彩色图和深度图中的目标轮廓位于同一像素区域。

使用 `realsense` 后端时，取图失败通常由设备未连接、USB 带宽不足或设备权限引起。使用 `spacemit_las2` 后端时，重点检查环境检查输出中的视频格式、DMA heap、模型和标定文件。两个后端的检查方法见[硬件部署](hardware_setup.md#5-验证-rgb-d-相机)。

相机刚启动时画面不稳定，可使用 `--warmup <N>` 覆盖预热帧数。不要通过增加预热帧数掩盖持续存在的无效深度。

## 3. 排查目标检测和三维定位

使用 `debug_localize` 检查目标检测、深度反投影和手眼坐标变换：

```bash
./build/debug_localize \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --frames 5 \
  --output /tmp/debug_localize
```

每帧生成一张标注图和一份定位结果，例如：

```text
/tmp/debug_localize/frame_001_localize.png
/tmp/debug_localize/frame_001_localize.txt
```

在定位结果中检查：

- `score`：检测置信度。
- `median_depth_mm_5x5`：目标中心附近的有效深度。
- `camera_point_m`：目标在相机坐标系中的三维位置。
- `base_point_m`：目标在机械臂基座坐标系中的三维位置。
- `in_workspace`：目标是否位于机械臂工作空间。

### 3.1 未检测到目标

先查看标注图，确认目标完整、光照稳定且类别名称与检测模型一致。然后检查：

- `detection.target_labels` 是否排除了目标类别。
- `detection.min_confidence` 是否过高。
- `detection.min_area` 是否大于目标实际面积。
- `detection.config_path` 指向的模型配置是否可读。

### 3.2 深度无效

定位结果出现 `invalid depth` 时，回到 `debug_view` 检查目标区域。调整相机距离、视角和光照，避免反光、透明表面和目标边缘落入抓取区域。

### 3.3 基座坐标明显错误

彩色图、深度图和 `camera_point_m` 正常，但 `base_point_m` 的方向或距离错误，通常表示手眼标定结果不适用于当前安装位置。确认相机和机械臂固定结构没有移动，再按[手眼标定](hand_eye_calibration.md)重新标定。

### 3.4 区分检测误差和手眼标定误差

先查看定位工具生成的标注图和目标点云。如果检测框、分割区域和三维目标中心均合理，而 `base_point_m` 与目标相对机械臂的实测位置不一致，问题来自深度或手眼标定，不应通过修改检测阈值补偿。

将同一目标放在工作区的左、中、右位置并分别定位：

- 图像中的抓取点随目标稳定移动，但基座坐标始终存在近似固定偏差时，重新标定或检查标定结果是否已写回配置。
- 偏差随目标位置明显变化时，检查 RGB-D 相机标定、深度图与彩色图对齐以及相机固定结构。
- 顶抓基座坐标合理但抓取点存在固定偏差时，先检查分割掩码和手眼标定，再调整 `top.gripper_offset` 或 `top.grasp_point_x_ratio`。
- 侧抓三维中心或水平轮廓偏离目标时，检查目标点云和桌面平面；仅在存在稳定机械偏差时调整 `side.gripper_offset_m`。

## 4. 排查抓取规划和 IK

两种真机 RGB-D 后端均可使用 `debug_localize` 执行不移动机械臂的三维几何检查：

```bash
./build/debug_localize \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --frames 5 \
  --output /tmp/debug_localize
```

重点检查：

- `geometry_result` 是否为 `valid`。
- `dimensions_m` 是否接近目标实测长、宽、高。
- `selected` 是 `top` 还是 `side`，是否符合目标形状和现场空间。
- `required_width_m` 是否小于实际夹爪开口。
- `base_point_m`、`pre_grasp_m` 和 `grasp_m` 是否与现场位置一致。
- `frame_*_object_*.ply` 中是否只包含目标，没有大面积桌面或背景点。

`debug_localize` 不连接机械臂，因此不执行 IK。需要继续验证候选位姿时，使用输出的位姿运行 `debug_ik`；该工具只求解运动学，不发送运动命令。

需要使用机械臂当前关节角验证完整候选和运动路径，但不允许机械臂或底盘运动时，运行：

```bash
./build/perceptive_grasp \
  --config config/grasp_pipeline.yaml \
  --target cup \
  --plan-only
```

`--plan-only` 会初始化当前配置中的硬件并读取机械臂状态，但不发送机械臂或底盘运动命令。`auto` 先根据三维几何选择策略。顶抓检查深度定位、预抓取位、抓取位和垂直路径；侧抓检查桌面间隙和完整关节路径。直立目标的成功结果应包含 `strategy=side`；已选策略不满足安全间隙或可达性约束时，任务直接失败，不在同一轮中切换策略。

需要检查完整状态机时，可使用主程序单步模式：

**单步模式仍会移动机械臂到观察姿态，并可能请求底盘对齐。只确认诊断所需的动作，出现预抓取提示时停止。**

```bash
./build/perceptive_grasp \
  --debug \
  --step \
  --config config/grasp_pipeline.yaml \
  --target banana
```

单步模式会在每次真实动作前等待确认。程序完成规划并提示“即将移动到预抓取位”时输入 `n`，可在不执行接近和抓取动作的情况下结束检查，机械臂随后返回 home 位。输入流意外关闭时，程序同样中止任务并执行安全归位。

出现 `out of workspace` 时，先检查手眼标定和目标深度，再核对 `grasp.workspace`。出现 `IK failed` 时，检查 `manipulator.model` 引用的关节链、机械臂当前姿态和目标位姿；不要通过扩大工作空间绕过机械结构限制。

只加载模型和求解器，不连接设备：

```bash
./build/debug_ik --config config/grasp_pipeline.yaml --check-model
```

`unknown kinematics backend: <name>` 表示 `manipulation` 未注册配置中 `kinematics_solver` 指定的后端。默认的 `eigen` 后端随组件默认构建；若改用 `pinocchio`，需重新构建组件时开启 `MANIPULATION_ENABLE_KINEMATICS_PINOCCHIO`，再重新构建应用。
`joint reference is uncalibrated` 表示设备没有匹配的舵机校准文件；不能通过跳过标定采集检查解决。

## 5. 排查机械臂执行

### 5.1 连接、使能与报错含义

管线启动时连接设备，随后**默认给机械臂和夹爪上扭矩**。`--no-enable` 只跳过启动使能，已经使能的设备仍可执行动作。只检查感知和路径时用 `--plan-only`，它也会禁用底盘运动。

```bash
manipulation inspect       # 只读；看 enabled / fault / latched
```

使能会锁住扭矩，机械臂保持当前姿态并抗外力。执行前清理工作空间，确认可随时切断驱动电源。
扭矩状态由舵机保持，一次使能后反复运行管线不必重新使能。

三条报错的含义和下一步：

| 报错 | 含义 | 下一步 |
| --- | --- | --- |
| `arm is not enabled; run ...` | 设备未反馈已使能 | 使用 `manipulation inspect` 检查状态；需要运动时按现场规程确认并使能设备 |
| `grasp device latched ... rerun the command` | 设备因更早的错误锁定，拒绝后续动作 | 查看首条失败详情，确认设备停稳和夹爪持物状态，排除故障后重新连接。不要直接重放动作 |
| `cannot open <port>: serial port does not exist` | 配置的串口不存在 | `ls -l /dev/serial/by-id/`，把完整路径写进 `device.yaml` |

`manipulation enable <plan>` 和 `manipulation hand-enable <plan>` 分别给机械臂和夹爪上扭矩。

### 5.2 串口设备名错位

同机接多个 USB 串口时，`/dev/ttyACM0` 和 `ttyACM1` 谁是谁由枚举顺序决定，**每次插拔都可能
互换**。配置写死 `ttyACM0` 的话，某天就会指向别的设备：

```text
[Feetech] Read paras failed! ID: 1, Addr: 0
read SO101 motor 1 failed: no reply on /dev/ttyACM0 — ...
```

按 USB 序列号固定路径即可避免。`/dev/serial/by-id/` 由系统自动维护，不插拔就不会变：

```bash
ls -l /dev/serial/by-id/
# usb-1a86_USB_Single_Serial_5B14113459-if00 -> ../../ttyACM1
```

把 `device.yaml` 的 `port` 改成这个完整路径。换线或换舵机板后序列号变了，要同步改配置。

要判断某个口上是不是电机总线，直接发 Feetech PING 看有没有标准应答：

```bash
python3 - <<'PY'
import serial
def pkt(i):
    body = bytes([i, 2, 0x01])
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
for port in ("/dev/ttyACM0", "/dev/ttyACM1"):
    with serial.Serial(port, 1000000, timeout=0.2) as bus:
        bus.reset_input_buffer()
        bus.write(pkt(1))
        print(port, bus.read(8).hex() or "no reply")
PY
```

应答以 `ffff` 开头（例如 `ffff010200fc`）才是电机总线；读到一串 ASCII 文本说明那个口是别的
设备。读参数失败但 PING 有应答，说明总线通、只是该 ID 的舵机没上电或不在这个总线上。

### 5.3 只读查看关节角与验证小范围运动

```bash
./build/read_joints --plan config/devices/linksee_so101.yaml   # 只读，弧度为单位的关节数组
```

**下一步会驱动真实机械臂。清理工作空间，确保可立即切断驱动电源。**

```bash
./build/debug_execute_safe \
  --config config/grasp_pipeline.yaml \
  --pose 0.28 0.00 0.10 \
  --yaw 90
```

首次测试用交互确认，不要加 `--yes`。工具先到观察姿态再到指定位置，不下探、不闭合夹爪。

机械臂不动或姿态异常时，停止运行，核对 URDF、关节零位和预定义姿态。执行中出现反馈故障或
超时后，程序请求保持并锁存，后续目标被拒绝：先排除故障、确认现场安全，再重新启动。真机
执行器的 `EmergencyStop()` 只请求保持并锁存，不释放力矩，也不替代实体急停。

## 6. 排查底盘辅助对齐

### 6.1 底盘没有移动

主程序出现 `Mobile base alignment needed` 后，底盘应执行一次短距离移动或原地转向。没有动作时依次检查：

1. `mobile_base.enabled` 为 `true`。
2. `mobile_base.dev_path` 与环境检查识别出的底盘串口一致。
3. 完整日志中出现 `drv_uart_esp32` 初始化成功和底盘反馈信息。
4. 串口没有被其他进程占用，当前用户具有读写权限。

原地转向时，在任务日志中查看 `TURN_WHEELS`。左右轮速度以 m/s 表示，正值为前进，负值为后退。左转时左轮应为负、右轮应为正，右转时相反。

| 日志字段 | 含义 |
| --- | --- |
| `left_target_mps`、`right_target_mps` | 左右轮目标速度，包含左轮补偿 |
| `left_peak_mps`、`right_peak_mps` | 从起转到停车期间，各轮绝对值最大的采样速度，保留方向 |
| `yaw_rad`、`forward_m` | 根据轮速估算的转角和前向位移 |

若只有一侧轮速接近零，检查该侧车轮是否受阻、电机接线和供电。若两轮均有反馈，结合停车后的画面和 `PICKUP_ALIGNMENT` 判断车身是否实际转向。轮胎打滑时，里程计可能高估转角。

### 6.2 底盘越过目标或持续移动

底盘每次动作完成后都会停车，重新获取图像、检测目标并规划抓取。完整日志中应依次出现：

```text
[Pipeline] Mobile base alignment needed: ...
[Pipeline] Mobile base motion: odom=available ... detail=odometry confirmed commanded motion
[Pipeline] Depth source=mask_foreground_q25 value=...mm samples=...
[Pipeline] Mobile base visual progress: ...m (required >= ...m)
```

重新定位后的目标框、深度和 `base_point_m` 应随底盘动作变化。目标进入 `target_x ± x_tolerance` 定义的前向舒适区，且横向偏移进入 `y_tolerance` 的稳定范围后，pipeline 才进入机械臂抓取阶段。目标仍需对齐但视觉进展低于最低要求时，当前任务立即安全失败，不再重复下发相同底盘命令，也不会在未经确认的过远位置执行机械臂动作。

底盘越过目标时检查：

- 分割 mask 是否覆盖目标，而不是地面或背景。
- 目标表面的 spacemit_las2 深度是否有效。
- `calibration.<camera.type>.T_base_camera` 是否与当前相机安装位置一致。
- `mobile_base.max_step_m` 是否过大。
- `mobile_base.linear_speed` 是否超过现场底盘可稳定控制的速度。

pipeline 通过视觉运动确认、最大对齐次数、实际累计直行距离和换向次数约束底盘动作。出现 `visual feedback did not confirm commanded motion` 或视觉进度回退时，当前任务会停止底盘并安全失败；反复换向时停止底盘并在当前位置执行机械臂安全校验。出现 `cumulative travel safety limit reached` 时，应检查深度、标定和舒适区参数，不要绕过累计移动安全限制。

## 7. 排查语音交互

语音桥启动后应先收到完整的就绪事件，再进入监听状态：

```text
VOICE_STATUS	state=IDLE;message=Ready
[VoiceBridge] Listening: ...
```

出现 `perceptive_grasp not ready` 时，先处理同一终端中更早出现的相机、检测器、机械臂或底盘初始化错误。能够进入 `Listening` 但命令没有执行时，检查 ASR 识别文本、`voice.trigger_words` 和 `voice.target_aliases`。

音频设备、文本命令验证和语音模型问题见[语音控制](voice_control.md)。

## 8. 检查任务调试产物

主程序默认将调试产物写入项目的 `debug_grasp_runs/` 目录。

规划成功后生成：

- `grasp_YYYYMMDD_HHMMSS_mmm.png`。
- `grasp_YYYYMMDD_HHMMSS_mmm.json`。

任务结束后生成：

- `grasp_YYYYMMDD_HHMMSS_mmm_result.json`。

失败时先查看结果文件中的以下字段：

- `terminal_state` 和 `message`：失败阶段和直接原因。
- `target_requested` 和 `target_detected`：请求目标与实际检测结果。
- `last_executor_action` 和 `last_executor_result`：最后一次执行动作及结果。
- `last_executor_detail`：驱动、ik 或动作超时详情。
- `gripper_check`：记录持物判定、连续开度和负载证据、空夹爪位置及负载基线分布。`phase=after_lift` 表示抬起后的二次确认结果；`decision` 为 `HOLDING`、`EMPTY` 或 `INCONCLUSIVE`。

结合对应的标注图和目标点云确认检测框、分割 mask 与三维几何结果是否属于同一目标。

## 9. 分析 pipeline 性能

在 `config/grasp_pipeline.yaml` 中启用详细性能日志：

```yaml
logging:
  performance:
    enabled: true
```

运行一次目标抓取：

```bash
./build/perceptive_grasp \
  --config config/grasp_pipeline.yaml \
  --target banana
```

重点关注：

- `[Init] END module=camera_warmup`：RGB-D 相机首次取帧和深度推理耗时。
- `[Init] END module=detector_warmup`：YOLO 首次推理耗时。
- `[Timing] stage=DETECTING`：单轮取帧和目标检测耗时。
- `[Timing] stage=PLANNING`：深度处理、坐标变换和抓取规划耗时。
- `[Timing] component=IK`：单次 ik 求解耗时。
- `[Action] START/END`：机械臂或底盘动作耗时和结果。
- `PIPELINE SUMMARY`：初始化、任务、端到端总耗时及各阶段结果。

`elapsed_ms` 表示墙钟耗时。`cpu_ms` 表示进程所有 Linux 线程累计的 CPU 时间，多线程运行时可以大于 `elapsed_ms`。两者相除可估算该阶段平均占用的逻辑核数量，但不能直接表示 NPU 或 X100 的硬件利用率。

K3 的 Linux 逻辑核 `0-7` 为 A100 通用核，`8-15` 为 X100 AI 核。发布配置将 `spacemit_las2` 绑定到逻辑核 `8`，YOLO 的 SpaceMIT EP 使用其余 AI 核。性能结果以目标设备输出为准，完成分析后可关闭详细性能日志。
