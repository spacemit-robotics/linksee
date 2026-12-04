# Linksee 标定

Linksee 先标定相机相对机械臂基座的参考位姿，再拟合云台转轴。抓取时根据实测俯仰位置更新外参。

第 1～5 节介绍安装、采样和结果。实际操作按[第 6 节](#6-so101-与俯仰云台重新标定)依次执行，结果保存在当前目录的 `calibration/`。

## 1. 安装相机和标定板

RGB-D 相机安装在俯仰云台上。手眼采集时，将 ChArUco 板固定在机械臂末端：

<p align="center">
  <img src="../resources/eye-to-hand.jpg" alt="RGB-D 相机与 ChArUco 标定板安装" width="480">
</p>

## 2. 准备标定环境

标定前确认：

- `config/grasp_pipeline.yaml` 的 `camera.type` 和相机参数与当前硬件一致；
- 机械臂、云台、底盘各用独立串口，活动范围内无障碍物；
- Python 环境已装 `requirements.txt` 中的依赖；
- `config/devices/linksee_so101.yaml` 中机械臂和夹爪共用同一串口；
- 云台支架和机械臂基座已固定。

```bash
cd ~/spacemit_robot/application/ros2/linksee/perceptive_grasp
source ~/spacemit_robot/build/envsetup.sh
source ~/.venv-grasp/bin/activate
```

标定脚本按 `camera.type` 支持 RealSense D435i 和 `spacemit_las2` 双目相机。`spacemit_las2` 只采集校正后的逻辑左目彩色图，不启动深度推理；`camera.spacemit_las2.serial` 须填本台相机的序列号或固定资产编号，该字段仅登记设备身份，不自动核验 USB 设备。

## 3. 生成并打印 ChArUco 标定板

```bash
python3 scripts/generate_charuco_board.py --squares-x 4 --squares-y 5 \
  --square-length 0.0215 --marker-length 0.015 --output calibration/board.png
```

按实际尺寸打印，量取方格和标记边长。默认值为 21.5 mm 和 15 mm。若尺寸不同，给手眼采集命令加 `--square-mm` 和 `--marker-mm`，单位为毫米。

## 4. 采集标定样本

手眼采集和转轴补拍的固定对象不同：

| 阶段 | 保持不动 | 调整方式 |
| --- | --- | --- |
| 手眼标定 | 底盘、云台角度、标定板相对末端的位置 | 改变机械臂姿态，采集 15 组 |
| 转轴拟合 | 底盘、机械臂、独立支架上的标定板 | 改变云台俯仰角，至少采集 5 组 |

采集时注意：

1. 标定板完整入镜。手眼样本以距相机 0.20～0.30 m 为主，兼顾远近和不同腕部角度。
2. 每次调整后停稳再采集。手动调整前先支撑机械臂，不要强拖带扭矩的关节。
3. 手眼采集期间保持夹爪开度不变。若标定板相对末端移位，重新采集整组样本。

## 5. 求解并写回配置

手眼采集完成后自动求解参考外参，结果保存在 `calibration/hand-eye/result.json`。默认最大位置残差为 5 mm，最大角度残差为 2°。

转轴拟合后，程序生成 `calibration/config/grasp_pipeline_pitch.yaml`，其中的相对路径指向转轴模型：

```yaml
camera:
  pitch_calibration: ../pitch-extrinsics.json
```

运行时读取云台实际位置，不需要为每个角度单独填写外参。更换相机、调整支架或移动机械臂基座后，需重新标定。

## 6. SO101 与俯仰云台重新标定

完成[构建安装](../README.md#51-构建并安装-k3-程序)后，在同一工作目录依次执行以下命令。重新标定请使用空工作目录，并在 `--config` 后填写模板的完整路径。

### 6.1 核对舵机和供电

退出抓取程序、LeRobot 或其他串口控制程序，确认供电与舵机铭牌一致。当前设备使用独立串口，SO101 的关节与夹爪为 ID 1–6，12 V 飞特云台为 ID 1。

```bash
linksee-calibrate --config config/grasp_pipeline.yaml status
```

机械臂 1–6 号均须回包，`torque_enabled`、`error`、`moving` 为 `0`。云台须能读到位置且 `moving` 为 `false`。如果转接板换过，可用子命令的 `--port` 指定对应的 `/dev/serial/by-id/` 路径。默认云台为 ID 1、1 Mbps。

### 6.2 标定机械臂和夹爪

```bash
linksee-calibrate --config config/grasp_pipeline.yaml arm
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

将标定板固定在夹爪固定侧或末端。确认卸力后标定板不会移位。上表三种方式任选一种。

手动模式下先托住相机。若提示云台正在保持，输入 `release` 卸力。在示教范围内调好角度，停稳后按 Enter。程序会保持刚选的位置。

指定位置时，`1900` 是示例值。目标须在本轮示教范围内。云台在目标 ±12 ticks 内保持稳定后，程序以实测 ticks 为标定基准。手眼采集期间保持云台角度固定。

按提示改变机械臂姿态，停稳后按 Enter。采满 15 组后自动求解。

若残差超限，查看采集目录中的质量报告，调整姿态分布后重新采集。

若夹爪开度改变，恢复原开度并确认标定板未移位后再采集。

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
| `config/grasp_pipeline_pitch.yaml` | 使用动态外参的抓取配置 |
| `config/grasp_pipeline_mobile_pickup.yaml` | `linksee-calibrate mobile` 生成的操作台配置 |

采集中断可重新运行对应阶段，已有样本保留在采集目录中。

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

## 7. 查看标定结果

```bash
linksee-calibrate check
```

输出包括云台实测位置 `ticks` 和相机到基座的变换 `T_base_camera`。同一物体在不同俯仰角下的基座坐标应基本一致。若偏差明显，核对标定板尺寸、支架固定和采集范围。
