# Linksee 标定

`perceptive_grasp` 用公共标定会话采集 eye-to-hand 数据，计算 RGB-D 相机到机械臂基座的变换。采集通过 `manipulation` 读取关节反馈，结果与其他应用共用同一标定格式。

带俯仰云台的 Linksee 按[第 6 节](#6-so101-与俯仰云台重新标定)完成机械臂、手眼和云台转轴标定。固定相机按第 1～5 节采集和求解，并按第 7 节核对结果。

## 1. 安装相机和标定板

RGB-D 相机固定在机身上，ChArUco 标定板固定在夹爪末端：

<p align="center">
  <img src="../resources/eye-to-hand.jpg" alt="RGB-D 相机与 ChArUco 标定板安装" width="480">
</p>

## 2. 准备标定环境

标定前确认：

- `config/grasp_pipeline.yaml` 的 `camera.type` 和相机参数与当前硬件一致；
- 机械臂串口可访问，周围没有障碍物；
- Python 环境已装 `requirements.txt` 中的依赖；
- `manipulator.device_plan`、`model` 和 `calibration_resources` 指向本台机械臂的设备配置、模型及舵机校准文件；
- 相机和机械臂基座已固定，标定完成前不再调整安装位置。

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
source ~/spacemit_robot/build/envsetup.sh
source ~/.venv-grasp/bin/activate
```

标定脚本按 `camera.type` 支持 RealSense D435i 和 `spacemit_las2` 双目相机。`spacemit_las2` 只采集校正后的逻辑左目彩色图，不启动深度推理；`camera.spacemit_las2.serial` 须填本台相机的序列号或固定资产编号，该字段仅登记设备身份，不自动核验 USB 设备。

## 3. 生成并打印 ChArUco 标定板

```bash
python3 scripts/generate_charuco_board.py \
  --squares-x 4 \
  --squares-y 5 \
  --square-length 0.020 \
  --marker-length 0.014 \
  --output config/charuco_4x5_20mm_14mm.png
```

按 100% 比例打印，实测一个黑白方格和一个 ArUco marker 的边长，再把标定板刚性固定在夹爪末端。采集命令必须用实测尺寸，单位为米。

## 4. 采集标定样本

下例对应 20 mm 方格和 14 mm marker：

```bash
python3 scripts/calibrate_hand_eye.py \
  --config config/grasp_pipeline.yaml \
  --installation-id linksee_site \
  --charuco-squares-x 4 \
  --charuco-squares-y 5 \
  --charuco-square-length 0.020 \
  --charuco-marker-length 0.014 \
  --max-distance 0.60 \
  --num-poses 15 \
  --dataset-dir output/hand_eye
```

采集程序只读取机械臂状态。采集时：

- 按现场规程调整姿态并停止，退出其他控制程序后按回车采集（输入 `CAPTURE` 等效），`q` 结束；
- 每次采样独占设备，完成后释放连接；手动调整前须按设备规程支撑机械臂，不能强拖带力矩的关节；
- 标定板须相对模型末端刚性固定，采集期间不得改变夹爪开度。

`installation-id` 标识固定的机械臂、相机与标定板安装。会话绑定模型、设备配置、校准文件、相机内参和板尺寸，资源变化后须新建数据目录。

关节参考系按驱动反馈处理：驱动明确报告关节未校准即拒绝采集；驱动不提供参考系确认时，须核实模型和编码器零位后显式追加 `--confirm-joint-reference`——该声明不等于驱动验证。

注意事项：

1. 采集姿态应覆盖工作空间的左、中、右、高、低位置以及不同腕部角度；相邻姿态至少改变两个关节，并保持标定板正面朝向相机。
2. 标定板应完整位于画面内。marker 边长低于 40 px（`--min-marker-size-px`）只提示不拒收，尺寸读数仍记入样本，精度由重投影误差把关。ChArUco 角点少于 9 个（`--min-charuco-corners`）同样只提示，但角点少会让位姿估计明显变差，是残差偏大的常见来源。
3. 标定板到相机的距离默认限制在 0.10~0.40 m（`--min-distance`、`--max-distance`），推荐 0.20~0.30 m；超出上界报 `marker too far` 并拒收。需要远距样本时放宽上界（示例取 0.60 m），但远距只用来补覆盖、约束深度方向，0.20~0.30 m 的样本应占多数；求解残差明显变大就把上界收回。
4. 只有通过质量检查的样本才写入数据集，记录关节反馈、末端与标定板位姿、重投影误差和 marker 尺寸，并保存图像。被拒收时屏幕给出原因，调整姿态重试即可。

## 5. 求解并写回配置

用采集时相同的安装标识和数据目录：

```bash
python3 scripts/calibrate_hand_eye.py \
  --solve-only \
  --installation-id linksee_site \
  --dataset-dir output/hand_eye \
  --apply-config config/grasp_pipeline.yaml
```

脚本把结果写入 `calibration.<camera.type>.T_base_camera`，`translation` 单位为米、`rotation` 单位为弧度：

```yaml
calibration:
  <camera.type>:
    T_base_camera:
      translation: [x, y, z]
      rotation: [roll, pitch, yaw]
```

脚本仅导出通过质量要求的结果，按会话中的相机后端更新对应配置块，并备份原文件。

写回前会核对目标配置与采集会话是同一台相机。建议在 `camera.<type>.serial` 中填写本机序列号（RealSense 可用 `rs-enumerate-devices` 查询）。留空时按分辨率、帧率和内参核对。

默认要求留出样本和全量样本的最大位置残差不超过 5 mm，最大角度残差不超过 2°。出现 `Report quality failed` 时，先补拍不同方位和腕部转角的姿态。离线重算可通过 `--solve-max-position-m` 和 `--solve-max-angle-deg` 调整门槛，上限为 15 mm 和 5°。结果文件记录实际采用的门槛。

## 6. SO101 与俯仰云台重新标定

先按 Linksee [构建安装说明](../README.md#51-构建并安装-k3-程序)加载 SDK 环境。进入要存放本轮结果的工作目录，并在同一目录运行各阶段。所有标定结果保存在该目录下的 `calibration/`。在源码的 `perceptive_grasp/` 目录中，也可用 `./scripts/linksee-calibrate`。

### 6.1 核对舵机和供电

退出抓取程序、LeRobot 或其他串口控制程序，确认供电与舵机铭牌一致。当前设备使用独立串口，SO101 的关节与夹爪为 ID 1–6，12 V 飞特云台为 ID 1。

```bash
linksee-calibrate status
```

机械臂 1–6 号均须回包，`torque_enabled`、`error`、`moving` 为 `0`。云台须能读到位置且 `moving` 为 `false`。如果转接板换过，可用子命令的 `--port` 指定对应的 `/dev/serial/by-id/` 路径。默认云台为 ID 1、1 Mbps。

### 6.2 标定机械臂和夹爪

```bash
linksee-calibrate arm
```

托住机械臂并释放扭矩。等中位提示，把机械臂摆到 URDF 模型零位后按 Enter。按提示逐个示教前四个关节的两个安全端点，然后分别记录空夹爪的张开和闭合位置。`wrist_roll` 由工具按整圈处理。

程序写入舵机中位和限位、保存新文件，再通过只读反馈确认关节参考系、静止状态和故障状态。中位已确认但行程采集中断时，使用 `linksee-calibrate arm --resume` 继续。

### 6.3 示教云台安全行程

```bash
linksee-calibrate pitch
```

托住相机。云台有扭矩时，按提示输入 `release`。先摆到安全仰头端，停稳后按 Enter，再摆到安全俯头端并按 Enter。注意给支架和线束留出余量，两端须在同一圈且间隔小于半圈。保存后手动把云台放到两个端点之间。

### 6.4 选择云台角度并做手眼标定

| 云台位置 | 命令 |
| --- | --- |
| 手动摆到所需角度 | `linksee-calibrate hand-eye --pitch manual` |
| 指定目标 ticks | `linksee-calibrate hand-eye --pitch 1900` |
| 使用行程中点 | `linksee-calibrate hand-eye` |

把 ChArUco 板用支架刚性固定在夹爪固定侧或末端，确认卸力后标定板仍保持固定。默认使用 **4×5、21.5 mm 方格、15 mm marker**。如果板的实测尺寸不同，用 `linksee-calibrate hand-eye --help` 查看尺寸选项。

手动模式下先托住相机。若提示云台正在保持，输入 `release` 卸力。在示教范围内调好角度，停稳后按 Enter。程序会保持刚选的位置。

指定位置时，`1900` 是示例值。目标须在本轮示教范围内。云台在目标 ±12 ticks 内保持稳定后，程序以实测 ticks 为标定基准。手眼采集期间保持云台角度固定。

按终端提示手动调整机械臂，采集 15 组覆盖左右、高低和不同腕部角度的姿态。多数姿态让板距相机约 0.20–0.30 m，并让标定板完整入镜。保持夹爪开度不变，每次停稳后按 Enter。采满后自动求解，位置和角度残差通过 5 mm / 2° 检查后即可进入云台补拍。

若手眼报告残差超限，原始样本与质量报告保存在该次采集目录。在同一工作目录重新运行 `linksee-calibrate hand-eye`，并按需指定上一轮的 `--pitch`。

若夹爪开度偏离第一组，程序会拒收当前样本。恢复开度并确认标定板未松动后，在当前提示重新采集。若标定板相对末端已经移位，输入 `q` 结束并重新采集整组样本。

启动时如果云台停在示教范围外，程序会显示当前位置和限位。确认扭矩已解除后，托住相机并手动移回行程内，停稳后按提示继续。

### 6.5 补拍并拟合云台转轴

把同一块板固定在独立支架上，摆在计划采集的几个角度里都能完整看到的位置。补拍期间固定标定板、底盘和机械臂。

```bash
linksee-calibrate map
```

在提示中输入安全范围内的目标 ticks 并按 Enter。云台在目标 ±12 ticks 内停稳后，程序按实际位置采集。直接按 Enter 可记录已停稳的当前位置。若移动超时后确认已停止，程序保留已采样本，可换一个目标继续。检测时要求 marker 边长至少 15 像素，ChArUco 角点至少 9 个。

至少拍 5 个角度，相邻实测位置至少相隔 8 ticks，总跨度至少 64 ticks、5°。样本两端覆盖手眼参考位置和计划使用的近抓、远视角度。补拍完成后输入 `q`，程序自动拟合转轴并生成抓取配置。拟合要求位置残差不超过 5 mm、角度残差不超过 1°。

### 6.6 核对外参和结果

```bash
linksee-calibrate check
```

用 `linksee-calibrate move-pitch` 加一个已标定的目标 ticks 移动云台。在两个标定位置分别运行 `check`，确认实测 `ticks` 和 `T_base_camera` 随俯仰变化。检查时只读取云台反馈。

| `calibration/` 内的结果 | 用途 |
| --- | --- |
| `previous/` | 标定前使用的配置与已有校准备份 |
| `so101/` | 新的关节与夹爪校准、对应的设备配置 |
| `camera-pitch.yaml` | 本轮云台的安全行程和串口设置 |
| `hand-eye/`、`pitch-samples/` | 采集图像、位姿和标定样本 |
| `pitch-extrinsics.json` | 云台转轴和参考外参 |
| `config/grasp_pipeline_pitch.yaml` | 使用本轮校准与动态外参的抓取配置 |

采集失败可以重新运行对应阶段，旧样本留在本轮目录下。新的一轮从新的工作目录启动。运行抓取时通过 `--config` 选择本轮配置，并使用支持动态外参的 Linksee 版本。重新定义过机械臂零位时，先按新参考系核对回零和观察预设姿态。

需要云台搜索或联动底盘时，按[生成操作台配置](../README.md#生成操作台配置)运行 `linksee-calibrate mobile`。它读取本轮映射配置，生成同目录下的 `grasp_pipeline_mobile_pickup.yaml`。重新标定后，核对已有移动配置引用的设备计划、外参和搜索范围。

### 6.7 实物抓取复核

首次复核时，将本轮抓取配置复制为同目录的 `grasp_pipeline_pitch_trial.yaml`。在副本中将 `mobile_base.enabled` 设为 `false`，将 `manipulator.move_speed` 和 `manipulator.line_speed` 分别设为 0.20、0.15。启用 `debug.save_grasp_debug`，将 `debug.output_dir` 设为 `../grasp-trials`。

清空工作空间，确认机械臂的观察位、回零位和急停可用。在桌面标记一个放置点，选一个轻软、容易识别的目标，例如小香蕉。把同一目标按相同方向放回标记处。先在手眼参考位置检查，再选标定范围内一高一低两个位置。每次切换角度前先退出抓取程序，停稳后用 `linksee-calibrate check` 记下实测 ticks。

每个角度先只规划。看到 `Plan validated without motion` 后，再执行单步试抓。

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_pitch_trial.yaml --target banana --plan-only
```

```bash
perceptive_grasp --config calibration/config/grasp_pipeline_pitch_trial.yaml --target banana --step
```

单步启动会使能机械臂和夹爪。到预抓取位后核对夹爪的左右偏差和桌面间隙，再确认下探夹取。位置偏离目标时输入 `n` 中止，程序按流程回到 home 位。每个角度用同一放置点重复 2–3 次，记录是否居中夹住、抬起后是否掉落。

复核 `calibration/grasp-trials/grasp_*.json` 中的 `base_point_m`，对比同一策略下规划图标出的同一抓取点。把不同角度的坐标差乘以 1000 换算为毫米，并与夹爪可用间隙比较。需要报告绝对误差时，用相对机械臂基座实测的同一目标点作基准。若多个角度都偏向同一侧，优先排查手眼基准和末端参考。若偏差随俯仰有规律地变化，重点复核云台转轴模型。

## 7. 验证固定相机的标定结果

```bash
python3 scripts/check_runtime_env.py --config config/grasp_pipeline.yaml --no-fix

./build/debug_localize \
  --config config/grasp_pipeline.yaml \
  --target banana \
  --frames 5
```

输出的 `base_point_m` 应与目标相对机械臂基座的实际位置一致。出现稳定方向偏差或固定距离偏差时，不要用抓取偏移掩盖问题，应重新检查标定板尺寸、样本覆盖和相机安装稳定性。
