# 抓取配置参考

本文说明以下配置的字段、示例值和约束：

- [`grasp_pipeline.yaml`](../config/grasp_pipeline.yaml)：Linksee 首次标定模板。
- `calibration/config/grasp_pipeline_mobile_pickup.yaml`：标定后生成的真机运行配置，操作台与命令行共用。
- [`grasp_pipeline_manipulation_mujoco.yaml`](../config/grasp_pipeline_manipulation_mujoco.yaml)：PC 或 K3 的本机仿真 pipeline 与服务。
- [`grasp_pipeline_manipulation_remote.yaml`](../config/grasp_pipeline_manipulation_remote.yaml)：共享仿真的本机或远程客户端。

修改真机配置前，按[硬件部署](hardware_setup.md)确认设备路径和权限。

## 1. 配置 RGB-D 输入与目标检测

`camera.type` 选择运行时使用的 RGB-D 输入后端：

```yaml
camera:
  type: "spacemit_las2"  # realsense 或 spacemit_las2
```

CMake 会编译已发现的相机后端。程序只读取 `camera.type` 对应的配置块。

### 1.1 配置 `realsense`

```yaml
camera:
  type: "realsense"
  realsense:
    width: 640
    height: 480
    fps: 30
    motion_flush_frames: 30
    align_depth: true
    depth_filter:
      spatial: true
      temporal: false
      hole_filling: false
```

- `width`、`height`：彩色图和深度图的采集尺寸，单位像素。
- `fps`：相机采集帧率。
- `motion_flush_frames`：机械臂或底盘动作后非阻塞清理的最大积压帧数。程序清空当前队列后只等待一帧新数据，不会固定执行该数量的完整图像处理。
- `align_depth`：将深度图对齐到彩色图，抓取定位时应保持开启。
- `depth_filter.spatial`：是否启用空间深度滤波。
- `depth_filter.temporal`：是否启用时间深度滤波。真机配置为 `false`，避免机器人动作后残留旧深度。
- `depth_filter.hole_filling`：是否填充深度空洞。真机配置为 `false`，避免将周围桌面深度扩散到弱纹理目标。直立目标内部缺少有效深度时，规划器使用周围桌面点云和目标轮廓重建几何。

### 1.2 配置 `spacemit_las2`

```yaml
camera:
  spacemit_las2:
    serial: ""  # 手眼标定必填：本台相机序列号或固定资产编号
    video_device: "/dev/v4l/by-id/usb-DECXIN_DECXIN_Camera_01.00.00-video-index0"
    model_path: "~/las2_runtime/models/LAS2_M_256x320.fp16.iofp32.corr_func_nhwc.gelu.onnx"
    calib_path: "~/las2_runtime/config/matlab_stereo_opencv.json"
    core_count: 1
    core_affinity: "8"
    depth:
      min_m: 0.05
      max_m: 2.0
```

- `serial`：手眼标定使用的本台相机序列号或固定资产编号，须人工填写，不自动核验 USB 设备。
- `video_device`：双目相机视频设备，使用 `/dev/v4l/by-id/` 稳定路径。
- `model_path`：spacemit_las2 onnx 模型路径，支持以 `~/` 表示当前用户主目录。
- `calib_path`：双目标定 json 路径，支持以 `~/` 表示当前用户主目录。
- `core_count`：spacemit_las2 深度推理会话数。
- `core_affinity`：深度推理绑定的 X100 AI 逻辑核，条目数必须与 `core_count` 一致，有效范围为 `8–15`。
- `depth.min_m`、`depth.max_m`：参与抓取定位的有效深度范围，单位米。

程序根据 `calib_path` 中的双目标定结果完成图像校正和三维反投影。

### 1.3 配置 MuJoCo 相机

```yaml
camera:
  type: "mujoco"
  mujoco:
    camera_name: "realsense"
    width: 640
    height: 480
    depth:
      min_m: 0.05
      max_m: 3.0
```

- `mujoco.camera_name`：场景 XML 中用于 RGB-D 渲染的相机名称。
- `mujoco.width`、`mujoco.height`：渲染图像尺寸，单位像素。
- `mujoco.depth.min_m`、`mujoco.depth.max_m`：输出深度图的有效距离范围，单位米。

相机的场景来源是 `manipulator.mujoco.device_plan` 指向的设备配置及其映射文件中的 `scene`。本机 pipeline 和仿真服务中的相机绑定执行器使用的同一个公共物理世界；单独采集相机时也按该设备配置创建公共物理世界。

`camera.type: "remote_mujoco"` 从远程仿真服务获取相同格式的彩色图、深度图和相机内参。远程服务地址由 [`remote_mujoco`](#7-配置-mujoco-服务与远程连接) 配置块统一设置。

### 1.4 配置目标检测

```yaml
detection:
  config_path: yolov8_seg.yaml
  target_labels: []
  min_confidence: 0.10
  min_area: 1000
  stable_frames: 3
```

- `detection.config_path`：目标检测模型配置文件，相对 `config/` 目录解析。
- `detection.target_labels`：允许检测的 COCO 类别 ID；空列表表示不限制类别。
- `detection.min_confidence`：最低检测置信度。误检增多时调高，漏检增多时调低。
- `detection.min_area`：最小检测区域面积，用于过滤过小目标，单位平方像素。
- `detection.stable_frames`：目标检测框位置和面积连续稳定多少帧后进入抓取规划。目标仍在移动时，pipeline 保持在检测阶段；稳定后只执行一次三维几何估计和策略选择。

MuJoCo 配置还支持以下合成场景字段：

- `detection.label_remap`：检测模型类别名到仿真场景目标名的映射。键和值均不能为空。
- `detection.allow_color_only_fallback`：模型未检出目标时，是否允许从 `detection.simulation_color_targets` 生成候选掩码。该字段只能用于 `mujoco` 和 `remote_mujoco` 相机后端。
- `detection.refine_with_simulation_colors`：是否使用场景颜色范围细化模型输出的同名目标掩码。该字段只能用于 MuJoCo 相机后端。
- `detection.simulation_color_targets`：合成场景颜色目标列表。每项包含 `label`、`hsv_min`、`hsv_max`、`min_area`、`max_area` 和可选的 `score`。

颜色目标字段的取值约束：

| 字段 | 取值 |
| --- | --- |
| `hsv_min`、`hsv_max` | 使用 OpenCV HSV 范围：H 为 `0–179`，S 和 V 为 `0–255` |
| `max_area` | `0` 表示不设面积上限 |
| `score` | 范围 `(0, 1]`，默认 `0.99` |

## 2. 配置手眼标定结果

Linksee 按[标定指南](hand_eye_calibration.md)生成参考外参和转轴模型。运行时通过 `camera.pitch_calibration` 加载模型，按实测俯仰位置更新外参。以下数值仅说明字段格式，不要替换现场标定结果。

```yaml
calibration:
  realsense:
    T_base_camera:
      translation: [-0.020684, 0.043910, 0.300747]
      rotation: [-2.088074, 0.015059, -1.529363]
  spacemit_las2:
    T_base_camera:
      translation: [-0.019765, 0.048938, 0.312118]
      rotation: [-2.126969, -0.007183, -1.598329]
  mujoco:
    T_base_camera:
      translation: [-0.020684, 0.043910, 0.300747]
      rotation: [-2.088074, 0.015059, -1.529363]
  remote_mujoco:
    T_base_camera:
      translation: [-0.020684, 0.043910, 0.300747]
      rotation: [-2.088074, 0.015059, -1.529363]
```

- `realsense`：RealSense 相机安装位置对应的手眼标定结果。
- `spacemit_las2`：`spacemit_las2` 相机安装位置对应的手眼标定结果。
- `mujoco`：本地 MuJoCo 场景中虚拟相机到 UR5e 基座的变换。
- `remote_mujoco`：远程 MuJoCo 服务中虚拟相机到 UR5e 基座的变换，必须与服务端场景一致。
- `translation`：相机坐标系到机械臂基座坐标系的平移，单位米。
- `rotation`：相机坐标系到机械臂基座坐标系的旋转，单位弧度。

程序只加载 `camera.type` 对应的标定结果：

- **真机**：通过[手眼标定](hand_eye_calibration.md)生成或更新。更换相机、机械臂安装位置或固定结构后，必须重新标定对应相机后端。
- **MuJoCo**：标定必须与场景 XML 中的虚拟相机位姿一致。

## 3. 配置抓取策略

```yaml
grasp:
  strategy: "auto"
  top:
    approach_height: 0.10
    grasp_depth: 0.015
    gripper_offset: 0.0
    grasp_point_x_ratio: 1.0
    position_source: "point_cloud_sections"
    fixed_jaw_contour_limit_m: 0.005
    fixed_jaw_edge_offset_m: 0.001
    safe_mask_interior: false
    support_plane_occlusion_recovery: false
    support_plane_height_anchor: false
    minimum_grasp_height: 0.0
    verification_lift_m: 0.0
    gripper_open: 0.6
  side:
    min_height_m: 0.060
    min_height_width_ratio: 1.0
    approach_distance_m: 0.020
    entry_clearance_m: 0.030
    pregrasp_min_x_m: 0.270
    single_sided_gripper: true
    gripper_offset_m: 0.010
    grasp_forward_offset_m: 0.020
    grasp_height_ratio: 0.60
    initial_lift_m: 0.050
    lift_retreat_m: 0.025
  gripper_effort: 0.8
  gripper_hold_load_threshold: 100.0
  gripper_empty_position_margin: 0.03
  gripper_timeout_ms: 3000
  geometry:
    sample_stride: 2
    max_object_points: 4000
    min_object_points: 80
    plane_distance_threshold_m: 0.008
    table_clearance_m: 0.005
    footprint_padding_m: 0.005
    gripper_max_width_m: 0.10
    planning_timeout_ms: 750
    perception_budget_ms: 500
  workspace:
    x_min: 0.0
    x_max: 0.5
    y_min: -0.3
    y_max: 0.3
    z_min: 0.0
    z_max: 0.20

orientation:
  enabled: true
  aspect_ratio_threshold: 1.2
```

**策略选择：**

- `strategy`：抓取方向选择。`auto` 根据目标三维高度、宽度和候选可达性选择顶抓或侧抓，不读取目标类别；`top` 或 `side` 强制使用指定方向。

**顶抓参数：**

- `top.approach_height`：预抓取点高于目标表面的距离，单位米。
- `top.grasp_depth`：最终抓取点相对目标表面的下探距离，单位米。
- `top.gripper_offset`：沿夹爪开合方向施加的 tcp 机械补偿，单位米。
- `top.grasp_point_x_ratio`：二维抓取像素的无量纲偏移比例。程序根据分割结果计算目标短轴，并从目标中心向固定爪一侧移动抓取像素；`0` 表示目标中心，`0.5` 表示中心到短轴边缘的中点，`1` 表示短轴边缘。
- `top.position_source`：顶抓位置来源。`point_cloud_sections` 从前景点云提取三维截面，依次检查深度、夹爪开口和运动路径，优先使用靠近长轴中段且通过检查的截面，固定爪以该截面的侧缘为定位基准。各目标类别使用同一规则。`mask_depth` 根据分割掩码和对齐深度选点。`projected_geometry_center` 使用三维几何中心的投影位置。
- `top.fixed_jaw_edge_offset_m` 仅用于三维截面顶抓。沿夹爪开合方向调整固定爪，正值向外，负值向内，`0` 对准截面侧缘。范围为 ±5 mm。Linksee 示例设为 `0.001`，即向外留 1 mm。省略时默认向内 3 mm，窄物体的内移量最多为截面宽度的 17.5%。
- `top.fixed_jaw_contour_limit_m` 限制按轮廓额外向外修正的距离，范围为 0–5 mm，省略或设为 `0` 时关闭。Linksee 示例设为 `0.005`。程序把截面侧缘投影到夹爪下探后的高度，沿开合方向向外查找目标掩码边界。遇到第一个边界或达到修正上限就停止，再叠加固定偏移。示例中总外移量为 1–6 mm。
- 使用 `point_cloud_sections` 时，将 `geometry.gripper_max_width_m` 设为 `top.gripper_open` 下两爪之间的实际可用间距。程序将截面宽度、两侧余量和向外偏移量相加，检查夹爪能否张开到所需宽度。启用轮廓修正时，直播十字标记下探后的规划落点，短线连接截面侧缘与落点。抓取高度仍由物体截面和支撑面决定，画面中的 `fixed jaw` 显示相对三维截面侧缘的总偏移。无法选点时，画面会显示前景深度不足，或按深度、开度和路径汇总排除结果。
- `top.safe_mask_interior`：是否针对凹形掩码寻找局部安全截面。Linksee 真机配置为 `false`，MuJoCo 配置为 `true`。
- `top.support_plane_occlusion_recovery`：是否在掩码深度疑似被机械臂遮挡时改用支撑平面深度。Linksee 真机配置为 `false`，MuJoCo 配置为 `true`。
- `top.support_plane_height_anchor`：是否将最终 TCP 高度锚定到支撑平面。Linksee 真机配置为 `false`，MuJoCo 配置为 `true`。
- `grasp.top.projected_center_blend`：使用 `projected_geometry_center` 时，从候选抓取点向投影几何中心移动的比例，范围为 `[0, 1]`。细长目标会根据水平长宽比降低实际混合比例。
- `grasp.top.sparse_projected_center_blend`：点云不足并使用支撑平面恢复顶抓时，从掩码抓取点向支撑面投影中心移动的比例，范围为 `[0, 1]`。
- `top.minimum_grasp_height`：最终 TCP 相对支撑平面的最小高度，单位米，必须为非负值。
- `top.verification_lift_m`：闭合夹爪后用于持物确认的第一段抬升距离，单位米，范围为 `[0, top.approach_height]`；`0` 表示直接使用预抓取高度作为退出位。
- `top.gripper_open`：下探前的夹爪张开度，范围为 `[0, 1]`；`0` 表示全闭，`1` 表示全开。

**侧抓参数：**

- `side.min_height_m`：允许生成侧抓候选的最小目标高度，单位米。
- `side.min_height_width_ratio`：目标高度与桌面投影最大尺寸的最小比值。`auto` 仅在目标高度和该比值同时达到门限时首次选择侧抓，避免将横放的细长物体误判为直立物体；同一轮已经锁定侧抓后允许小幅测量波动，但仍执行夹爪宽度、间隙、工作空间和 IK 检查。
- `side.approach_distance_m`：预抓取位到抓取位沿接近方向的水平进给距离，单位米。该值表示平面位移向量的长度，不表示单独的 `x` 或 `y` 分量；目标接近机械臂中心线时，进给主要发生在前向 `x` 轴，横向 `y` 基本不变。
- `side.entry_clearance_m`：从观察位进入侧抓区域时，夹爪下缘高于目标最高点的安全距离，单位米。该参数只控制入场高度，不改变预抓取位到抓取位的水平进给距离。
- `side.pregrasp_min_x_m`：预抓取位相对机械臂基座的期望前向距离，单位米。底盘会调整目标位置，使闭合夹爪的侧向扫掠终点靠近该位置。
- `grasp.side.single_sided_gripper`：夹爪是否只有一侧手指主动移动。设为 `true` 时，规划器将目标半宽计入固定爪偏移；对称夹爪配置为 `false`。
- `side.gripper_offset_m`：固定爪位于目标外侧后的额外 tcp 机械补偿，单位米。侧抓规划器首先沿夹爪开合方向偏移目标半宽，再叠加该参数，确保单动爪在预抓取和水平接近过程中不会扫过目标中心。
- `grasp.side.visible_surface_offset_m`：从相机可见表面向估计体积中心修正侧抓点的距离，单位米，必须为非负值。
- `side.grasp_forward_offset_m`：预抓取位和抓取位沿接近方向共同施加的 tcp 机械补偿，单位米。该参数不会改变两者之间由 `approach_distance_m` 定义的进给距离。
- `side.grasp_height_ratio`：抓取中心相对目标高度的比例，范围为 `(0, 1)`。
- `side.initial_lift_m`：夹爪闭合后沿桌面法向抬升的距离，单位米。
- `side.lift_retreat_m`：抬升后沿接近方向反向退出的最小距离，单位米。

**公共夹爪参数：**

- `gripper_effort`：兼容配置字段，范围为 `[0, 1]`；SO101 执行路径不提供力度控制，闭合速度受设备配置约束；
  SO101 UART 夹爪将它作为闭合速度比例，并保留 `0.2` 的最低速度以避免失步。
- `gripper_hold_load_threshold`：持物判断使用的绝对负载下限。程序还会根据空夹爪负载分布计算动态阈值，并采用两者中的较大值。
- `gripper_empty_position_margin`：抓取后夹爪开度相对空夹爪位置分布中位数的最小差值。程序会同时考虑基线波动，避免测量噪声造成误判。
- `gripper_timeout_ms`：单次夹爪动作的超时时间，单位毫秒。

**公共几何参数：**

- `workspace.x_min`、`workspace.x_max`：机械臂基座坐标系下允许抓取的前向范围，单位米。
- `workspace.y_min`、`workspace.y_max`：机械臂基座坐标系下允许抓取的横向范围，单位米。
- `workspace.z_min`、`workspace.z_max`：机械臂基座坐标系下允许抓取的垂直范围，单位米。
- `geometry.sample_stride`：从目标掩码和周围桌面区域采样深度像素的间隔。
- `geometry.max_object_points`：单个目标参与几何估计的最大点数。
- `geometry.min_object_points`：允许生成候选所需的最少有效目标点数。
- `geometry.plane_distance_threshold_m`：桌面平面 ransac 的内点距离门限，单位米。
- `geometry.table_clearance_m`：目标点和夹爪相对桌面的最小安全间隙，单位米。
- `geometry.footprint_padding_m`：目标水平轮廓两侧增加的安全余量，单位米。
- `geometry.gripper_max_width_m`：允许候选使用的最大夹持宽度，单位米；应按实际夹爪开口标定。
- `geometry.planning_timeout_ms`：单个抓取候选执行 IK 和路径安全校验的最长时间，单位毫秒。
- `geometry.perception_budget_ms`：单帧采集、目标检测、三维几何和候选 IK 筛选的性能预算，单位毫秒。安全方案超过该预算时记录 `OVERRUN` 告警，但不会仅因耗时超限而终止；工作空间、IK 和路径安全检查仍须全部通过。

**顶抓方向参数：**

- `orientation.enabled`：是否根据二维分割掩码估计顶抓夹爪方向。Linksee 真机默认开启；顶抓路径在同一 IK 分支内局部修正 TCP，避免五自由度机械臂为追踪偏置 TCP 而突变到不可达的腕部分支。
- `orientation.aspect_ratio_threshold`：二维目标长宽比低于该值时不覆盖顶抓腕部方向。

`auto` 使用点云、桌面平面和 `geometry` 参数选择抓取策略：

- **顶抓**：使用二维分割掩码和对齐深度生成抓取位姿，并读取 `top` 和顶抓方向参数。
- **侧抓**：读取 `side` 参数。

公共夹爪和工作空间参数对两种策略生效。

底盘将目标移动到舒适区后，pipeline 会重新检测并重新构建点云。新的抓取候选仍需通过工作空间和 IK 可达性检查。

## 4. 配置机械臂与放置姿态

```yaml
manipulator:
  device_plan: "devices/linksee_so101.yaml"
  model: "devices/so101_model.json"
  calibration_resources:
    - "devices/so101_calibration.json"
    - "devices/so101_gripper_calibration.json"
  kinematics_solver: "eigen"
  urdf_path: "../urdf/so101.urdf"
  tip_link: "gripper_frame_link"
  legacy_top_ik: true
  move_speed: 1.0
  line_speed: 0.5
  gripper_command_duration_s: 0.5
  home_joints: [1.546, -1.765, 1.400, 1.093, 0.186]
  observe_joints: [1.544, -0.067, 0.101, 1.382, 0.188]
  side_ready_joints: [1.550, 0.021, 1.400, -1.700, -0.036]
  joint_limits:
    - {joint: 0, min: -1.540, max: 1.630}
    - {joint: 1, min: -1.770, max: 1.680}
    - {joint: 2, min: -1.840, max: 1.430}
    - {joint: 3, min: -1.790, max: 1.670}
    - {joint: 4, min: -2.700, max: 2.800}

place:
  place_joints: [-1.500, -0.122, 0.101, 1.383, 0.330]
  release_open: 0.5
```

- `driver`：机械臂执行后端。Linksee 真机使用 `so101`，本地仿真使用 `mujoco_ur5e`，远程仿真使用 `remote_mujoco`。
- `device_plan`：公共设备配置，定义机械臂与末端驱动、连接、反馈和限位；`steps` 必须为空。真机串口在该文件的 `options.port` 中设置。
- `model`：公共模型描述，包含 URDF、基座、末端及关节顺序。关节顺序须与设备配置完全一致。
- `calibration_resources`：本台设备的校准文件列表；标定采集用其内容摘要防止混用不同关节参考。
- `kinematics_solver`：注册的求解器名称，默认 `eigen`（内置，无需额外安装）；需要时可改为 `pinocchio`，但须在构建组件时开启对应开关。
- `urdf_path`：机械臂 urdf 文件路径，相对主配置文件所在目录解析。
- `tip_link`：逆运动学、路径安全检查和到位验证使用的 TCP 坐标系。Linksee 真机配置使用 `gripper_frame_link`；仿真执行器使用各自模型中的末端站点。
- `legacy_top_ik`：选择 SO101 固定夹爪朝向的顶抓 IK 路径。Linksee 真机配置为 `true`；仿真配置为 `false`，由对应仿真执行器规划路径。
- `move_speed`：关节运动速度倍率，范围为 `[0, 1]`。
- `line_speed`：末端直线运动速度倍率，范围为 `[0, 1]`。
- `gripper_command_duration_s`：单次夹爪目标的期望运动时间，默认 `0.5` 秒，范围为 `(0, 120]`；实际速度同时受设备限速约束。
- `home_joints`：任务结束后的归位姿态，关节角单位弧度。
- `observe_joints`：检测目标前的通用观察姿态，关节角单位弧度。顶抓从该姿态进入预抓取位，不能与侧抓准备姿态混用。
- `side_ready_joints`：侧抓前的水平夹爪准备姿态，关节角单位弧度。侧抓路径从该姿态进入目标前方的预抓取位。
- `joint_limits`：当前机械臂舵机持久化限位对应的应用侧安全范围，关节编号从 `0` 开始。预定义姿态、直接关节动作和 IK 解均不得超出该范围。
- `place_joints`：抓取成功后的放置姿态，关节角单位弧度。Linksee 在底座转向放置侧时受腕部线束耦合影响，第 5 轴使用真机稳定角 `0.330 rad`，不复用观察位的 `0.188 rad`。
- `release_open`：放置目标时的夹爪张开度，范围为 `[0, 1]`。
- `verify_wrist_by_pose` 适用于 SO101，默认关闭。开启后，若放置时只有腕部旋转偏差稍大，程序可用连续静止反馈和正运动学确认释放位置。前四轴误差各不超过 0.08 rad，腕部旋转误差不超过 0.15 rad，夹爪末端距设定放置点不超过 8 mm、姿态误差不超过 8°，并通过碰撞和支撑面间隙检查，才允许按该条件释放。
- 持物停在放置位时，确认下方能承接且归位路径清空后，可用 `debug_execute_safe --config <配置文件> --recover-held-object --at-place`。此模式先核对当前放置位，通过后原地开爪，收空后归位。

文件路径相对所属配置解析。运行前检查以下要求：

- `enable_on_start` 默认为 `true`，应用在启动时给机械臂和夹爪上扭矩。设为 `false` 或使用 `--no-enable` 时跳过使能，设备已使能时仍可运动。只做无运动规划时使用 `--plan-only`。
- 抓取执行器要求单通道位置反馈夹爪、负载与夹持判断、可确认停止的保持能力。
- 更换驱动不等于更换抓取策略，模型、工作空间和预定义姿态仍须匹配实际安装。

`timing.arm_initial_wait_ms` 是到位轮询前的固定等待，默认 `200` 毫秒，范围为 `0–200`。`timing.arm_settle_samples` 是确认机械臂到位所需的连续静止反馈数，默认 `10`，范围为 `3–10`。轮询仍检查目标误差和设备状态。

### 4.1 配置 MuJoCo 执行器

`manipulator.driver: "mujoco_ur5e"` 选择 UR5e 仿真执行器。必须设置 `manipulator.mujoco.device_plan`，通过 `manipulation` 控制设备；其设备配置分别指定：

- 机械臂驱动：`mujoco_ur5e`。
- 夹爪驱动：`mujoco_robotiq_2f85`。

配套本机仿真配置使用以下字段：

```yaml
manipulator:
  driver: "mujoco_ur5e"
  mujoco:
    device_plan: "../simulation/mujoco/manipulation/device.yaml"
    end_effector_site: "robot_gripper_pinch"
    gripper_actuator: "robot_gripper_fingers_actuator"
    robot_root_body: "robot_base"
    gripper_root_body: "robot_gripper_base_mount"
    joint_names:
      - "robot_shoulder_pan_joint"
      - "robot_shoulder_lift_joint"
      - "robot_elbow_joint"
      - "robot_wrist_1_joint"
      - "robot_wrist_2_joint"
      - "robot_wrist_3_joint"
    actuator_names:
      - "robot_shoulder_pan"
      - "robot_shoulder_lift"
      - "robot_elbow"
      - "robot_wrist_1"
      - "robot_wrist_2"
      - "robot_wrist_3"
    gripper_open_ctrl: 0.0
    gripper_close_ctrl: 255.0
    gravity_compensation: false
    arm_stiffness_scale: 1.0
    ik_position_tolerance_m: 0.006
    cartesian_tracking_tolerance_m: 0.003
    ik_step_scale: 0.80
    ik_damping: 0.010
    ik_iterations: 300
    settle_steps: 500
```

- `manipulator.mujoco.device_plan`：仿真执行器必填，相对主配置解析的公共设备配置；要求构建 `ENABLE_MUJOCO_EXECUTOR=ON`。设备关节顺序、执行器名称和夹爪端点须与本配置一致，映射须设置 `synchronized_joint_point: true`。
- `manipulator.mujoco.end_effector_site`：用于末端位姿和逆运动学的 site 名称。
- `manipulator.mujoco.gripper_actuator`：夹爪控制器名称。
- `manipulator.mujoco.robot_root_body`、`manipulator.mujoco.gripper_root_body`：机器人与夹爪碰撞树的根 body 名称。
- `manipulator.mujoco.joint_names`、`manipulator.mujoco.actuator_names`：机械臂关节与控制器名称列表；两个列表的顺序与 `home_joints`、`observe_joints` 和 `place_joints` 一致。
- `manipulator.mujoco.gripper_open_ctrl`、`manipulator.mujoco.gripper_close_ctrl`：夹爪完全张开和闭合时发送给 MuJoCo 控制器的控制值。
- `manipulator.mujoco.gravity_compensation`：仅接受 `false`；重力补偿由 MJCF 场景配置。
- `manipulator.mujoco.arm_stiffness_scale`：仅接受 `1.0`；伺服参数由 MJCF 场景配置。
- `manipulator.mujoco.ik_position_tolerance_m`：逆运动学位置收敛容差，单位米。
- `manipulator.mujoco.cartesian_tracking_tolerance_m`：笛卡尔路径跟踪允许误差，单位米。
- `manipulator.mujoco.ik_step_scale`：每次逆运动学迭代应用的步长比例。
- `manipulator.mujoco.ik_damping`：阻尼最小二乘逆运动学的阻尼系数。
- `manipulator.mujoco.ik_iterations`：单个目标位姿允许的最大逆运动学迭代次数。
- `manipulator.mujoco.settle_steps`：夹爪动作和释放物体后的等待步数，按 MJCF 的时间步换算为秒；夹爪动作时长至少为 `0.1` 秒。

设备映射的 `scene` 指定 MJCF 文件，统一定义初始姿态和物理参数。应用不在加载阶段改写重力补偿或伺服刚度，以上两个字段使用其他值时初始化失败。

动作到位容差和超时由公共设备配置中的 `device.arm.tolerance_rad`、`device.arm.timeout_s`、`device.effector.tolerance` 与 `device.effector.timeout_s` 设置。

夹持状态处理流程：

1. 机械臂进入观察位时，连续采集空夹爪位置和负载，建立本次任务的基线分布。
2. 夹爪闭合后，检查持物状态。
3. 目标抬起后，再检查一次持物状态。

pipeline 综合夹爪开度、负载和驱动状态判断是否持物。持续负载与明显高于空夹噪声的部分开度可以共同确认持物，单独出现空夹硬限位负载时不会判为成功。

抬升后的证据仍不确定时，pipeline 保留可能持物状态并执行安全放置恢复，不会按抓空再次接近目标。

侧抓动作按以下顺序执行：

1. 协调移动到 `side_ready_joints`，其中第四关节保持更快的前导进度。
2. 保持夹爪闭合并抬升到目标顶部以上，转动第一关节并移动到高位安全预抓取位。该阶段的末端路径保持在根据目标点云估计的物体顶部安全高度以上。
3. 到达高位安全预抓取位后，先张开夹爪，再下降到目标前方并沿水平接近方向移动 `side.approach_distance_m`，最后闭合夹爪。

高位入口、下降和水平进给路径会在机械臂动作前统一完成 IK 与路径安全检查；任一路径无解时不会开始靠近目标。

## 5. 配置底盘辅助对齐

```yaml
mobile_base:
  enabled: true
  driver: "drv_uart_esp32"
  dev_path: "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14113459-if00"
  baud: 115200
  left_wheel_gain: 1.0
  target_x: 0.275
  x_tolerance: 0.035
  y_tolerance: 0.15
  max_step_m: 0.12
  linear_speed: 0.20
  angular_speed: 1.2
  min_cmd_duration_ms: 350
  max_align_attempts: 6
  max_total_travel_m: 0.24
```

- `enabled`：启用底盘辅助对齐。
- `driver`：底盘驱动名。默认 `drv_uart_esp32`（UART 差速底盘）；对接 RPMsg 小核底盘时改为 `drv_rpmsg_esos`。两个驱动都由 `perceptive_grasp` 自身编译，不依赖 `components/control/base` 的预编译库。
- `dev_path`：linksee 底盘的稳定串口路径。**必须与机械臂串口区分**，否则两个设备会争用同一个 tty；机械臂端口见 `config/devices/linksee_so101.yaml`。
- `baud`：底盘串口波特率。
- `left_wheel_gain`：左轮速度补偿系数，仅差速底盘使用，用于校正左右轮的实际差异。
- `target_x`：目标在机械臂基座坐标系下的期望前向距离，单位米；Linksee 真机配置为 `0.275 m`。
- `x_tolerance`：前后距离允许误差，单位米。Linksee 真机配置为 `0.035 m`。
- `y_tolerance`：目标相对机械臂基座中心线的左右偏移容差，单位米。程序在边界处使用 0.025 m 的稳定余量，避免定位波动触发底盘无法稳定执行的小幅转向。
- `max_step_m`：单次前进或后退的最大距离，单位米。
- `linear_speed`：前进或后退的命令速度，单位米每秒。
- `angular_speed`：原地转向的命令角速度，单位弧度每秒。
- `min_cmd_duration_ms`：单次底盘速度命令的最短持续时间，单位毫秒。该值应高于底盘电机启动死区；linksee 底盘推荐保持 `350`。
- `max_align_attempts`：单轮任务允许执行的最大底盘对齐次数。
- `max_total_travel_m`：单轮任务允许累计执行的最大直线移动距离，单位米。达到上限后，pipeline 停止底盘动作并进入机械臂安全校验或失败恢复。

前后对齐命令只修正到舒适区边界，不会直接按目标中心误差移动。每次底盘动作后必须由新相机帧确认目标距离产生足够变化；若目标仍需对齐但视觉位移不足，任务会立即安全失败，不再重复移动底盘或尝试过远的机械臂姿态。

横向对齐目标为机械臂基座坐标系的 `y=0`：

```text
x_error = target.x - target_x
y_error = target.y
```

底盘每次动作结束后停车，重新获取图像、检测目标并计算三维坐标。前后距离和带稳定余量的左右偏移同时满足约束后，pipeline 才进入机械臂抓取阶段。

### 启用俯仰找物和短步靠近

完成云台映射后，可用 [linksee-calibrate mobile](../README.md#生成操作台配置) 生成以下配置。默认禁用底盘，加 `--automatic` 同时启用自动接近和转向。两种配置都启用直接顶抓和连续任务预热。

`mobile_pickup.enabled` 默认为 `false`。启用后，指定物品的抓取命令先搜索当前视角。连续最多 6 帧未检出目标时，云台从 `search_ticks` 中选择距离当前位置最近的未搜索档位。每次停稳后，程序根据实测 ticks 更新相机外参，再用新图像确认目标。全部档位都找不到时，任务报告前方未找到指定物品。

在已有动态手眼标定的真机配置中，合并以下字段可使用俯仰找物。示例档位对应有效区间为 `1680–1841 ticks` 的标定文件。其他设备应填写各自标定区间内的档位。

```yaml
mobile_pickup:
  enabled: true
  search_ticks: [1820, 1766, 1710]
  near_ticks: 1710
mobile_base:
  enabled: false
```

`search_ticks` 接受 2–8 个档位。档位之间相差至少 25 ticks，每档距有效区间端点至少 12 ticks。`near_ticks` 必须是其中一档。底盘每段停稳后，程序用新的 RGB-D 帧重新定位。目标在抓取范围外时，云台先切到近抓档重新定位，再决定是否需要前进。若云台已在近抓档，则刷新 RGB-D 帧并优先在目标轮廓内部取深度。目标进入舒适区后，程序在近抓档确认目标并验证抓取路径。使用 `--plan-only` 时，程序只验证当前视角。

底盘靠近使用 `drv_uart_esp32`。启用 `mobile_base.enabled` 后，用 `mobile_pickup.approach_mode` 选择前进方式。

- `automatic` 适用于前方通道已清空的无雷达场地。发出抓取命令后，底盘自动短步前进，无需输入 `y`。该模式没有前方障碍物检测。
- `supervised` 供无雷达的真机使用。操作者确认提示中的前进范围通畅后，输入 `y` 并回车，底盘根据轮速里程计分段前进。其他输入或等待 30 秒超时会结束本次任务。程序用实际行程和刹车余量计算剩余可行距离。若需要扩大已确认的前进范围，或目标丢失后重新找到，操作者需要再次确认。
- `scan` 为默认模式。使用 `-DENABLE_PICKUP_ROS_SCAN=ON` 构建，并接入前向 ROS 2 `sensor_msgs/msg/LaserScan`。配置以下字段。

| 字段 | 含义 |
| --- | --- |
| `mobile_pickup.scan.topic` | 前向扫描话题，消息使用系统时间戳 |
| `mobile_pickup.scan.frame` | 扫描帧名称。激光雷达位于车体前部中央，扫描帧正 X 轴朝向车辆正前方，应覆盖前方 180° |
| `mobile_pickup.scan.half_width_m` | 车体半宽加侧向余量，单位米 |
| `mobile_pickup.scan.front_margin_m` | 扫描原点到车头最前端的距离加停车余量，单位米 |

在 `automatic` 模式下设置 `mobile_pickup.auto_turn: true` 可启用自动转向，默认关闭。目标横向偏移超过 `mobile_base.y_tolerance` 时，底盘朝目标原地转动。每次停车后，相机用新帧重新定位。目标进入接近范围后，程序按距离决定前进或规划抓取。

自动转向默认使用 `mobile_base.angular_speed`。可用 `mobile_pickup.turn_speed` 单独设置自动对齐的角速度，单位为 rad/s。手动点动和长按转向使用 `mobile_base.angular_speed`。

自动对齐受 `mobile_base.max_angular` 和两侧轮速上限 `mobile_base.max_speed` 约束。程序按目标转角计算持续时间。例如，转动 20° 时，1.2 rad/s 对应约 290 ms，1.65 rad/s 对应约 211 ms。实际转向效果由停车后的图像确认。

首次转向最多 20°、350 ms。如果上一步消除的横向偏差不足进入抓取通道所需距离的一半，下一步可在相同角速度下延长转动，最多 30°、500 ms。程序还会根据目标方位和通道宽度限制转角。

目标仍在同一侧时，程序按最近两次转向的累计效果判断是否继续。默认要求横向偏移至少减小 3 mm。单步偏差明显增大、转过头且目标超出另一侧边界，或两步累计改善不足时，底盘停止对齐。转向和前进共用 `mobile_base.max_align_attempts` 次数上限。

前进每段最多 6 cm、速度不超过 0.15 m/s，并受单步和累计行程限制。起步要求机械臂静止、关节参考已确认、夹爪闭合空载、轮速反馈有效。无雷达时，现场需清空前进通道和车身、机械臂转动时扫过的区域。

手动放置物体后，如果夹爪停在张开位置，起步提示会显示实测开度。确认爪内为空且手已离开后，使用本次标定的设备计划闭合夹爪，再运行抓取命令。SO101 起步要求开度 ≤ 0.08、负载绝对值 < 0.10，且夹爪静止、无持物反馈。

在 `automatic` 模式启用 `mobile_pickup.travel_limit_from_target` 后，程序根据首次可靠的目标位置和抓取舒适区计算本轮累计行程，使用该值替代 `mobile_base.max_total_travel_m`。每段停车后用连续的新帧测量目标前景深度。如果目标仍远于舒适区和原地规划余量，底盘继续短步前进。相机确认目标变近且里程计确认前进后，程序按新测距离重算剩余行程，并为下一段预留刹车距离。剩余行程最多沿用上一段起步时的额度。该选项默认关闭。

单段距离偏差用于诊断，累计行程按停稳后的实际里程计算。可用 `mobile_pickup.initial_braking_travel_m` 设置本车停车滑行的预留距离，单位米，缺省为 `0`。配置后，从首段就提前刹车，后续使用配置值和本轮已测滑行距离中的较大值。若前方空间或剩余里程容不下最短前进指令和刹车余量，底盘保持停车。实际行程超过本轮路线的上限时，程序报告实际行程和上限，结束本次任务。

可用空间不足以执行常规距离指令时，底盘可用不超过 0.12 m/s 的速度执行 1.5–2.0 cm 的短距离指令，并按里程计提前刹车。实际行程包括刹车滑行，仍须满足原来的确认范围和停车余量。

`mobile_pickup.stationary_recheck_margin_m` 设置舒适区远端的原地规划余量，单位米，范围为 `0` 到 `mobile_base.x_tolerance`，缺省为 `0`。目标落在这段余量内时，程序先在近抓档复测。底盘靠近并停稳后，若近抓档无法确定抓取点或路径，云台会切换到其他已标定的搜索角度。新视角复测的目标仍在余量内时，底盘保持停车，程序用该角度的外参重新规划，通过工作区、逆解和碰撞路径检查后再抓取。

SO101 顶抓可在 `mobile_pickup` 下启用以下选项，两项默认均为 `false`。

| 选项 | 行为 |
| --- | --- |
| `direct_top_grasp` | 使用 `point_cloud_sections` 时，确认目标、云台角度和闭合空爪后，若单段路径通过检查，直接进入预抓取位。 |
| `fast_cycle` | SO101 操作台在 RealSense 预览期间预热检测器。任务成功后保留相机和检测器，下一次任务重新连接控制设备并用新帧定位。连续运动将串口通信时间计入指令间隔。 |

同时启用两项后，若需要先抬臂，程序检查途经观察位的两段路径。检查通过后，肩肘协调运动到观察位，按实测关节位置复查转身路径，随后进入预抓取位，省去观察位的重复拍照与规划。条件不满足时仍走观察位流程。侧抓和单步模式保留观察步骤。放置位、归位姿态和持物检查保持不变。

操作台的 `CONSOLE_TASK` 日志记录单次任务耗时，单位为毫秒。其中 `standby=1` 表示从预览接入本次任务，`reused=1` 表示任务结束后继续使用同一相机和检测器。等待模型就绪的时间若发生在任务开始后，也计入本次耗时。命令行单次启动仍包含相机和模型初始化。

底盘停稳后，程序从新图像重新定位目标。按目标距离前进时，进入舒适区或原地规划余量后才验证抓取路径。其他模式优先验证当前位姿下的抓取路径。RealSense 深度停止更新时，程序暂停规划并尝试恢复采集。里程计用于确认停车和限制累计行程。当前位姿无法抓取时，只有可靠测深确认目标仍在前方，程序才考虑再次靠近。

抓取开始前，若 3D 截面规划发现目标轮廓触及图像边缘，云台会切换到尚未尝试的标定角度，再用新帧选点。即使目标一开始就在抓取区，也会执行这一步。所有角度均无法提供可用视野时，任务结束，操作台提示将目标移向画面中央。

## 6. 配置语音交互

```yaml
voice:
  trigger_words: ["抓", "拿", "pick", "grab"]
  cancel_words: ["停止", "停", "取消", "别抓", "不要抓", "stop", "cancel"]
  home_words: ["结束", "待命", "休息", "回家", "回home", "回到home", "回初始", "回到初始", "end", "home"]
  split_command_timeout_ms: 5000

  echo_cancellation:
    mode: "webrtc_aec"
    delay_ms: 50
    noise_suppression: true
    high_pass_filter: true

  asr:
    backend: "sensevoice"
    device: 1
    rate: 16000
    channels: 1
    channel_index: -1
    mixer_volume: 40
    sensevoice:
      model_dir: "~/.cache/models/asr/sensevoice"
      provider: "cpu"
      num_threads: 4
    qwen3_asr:
      endpoint: "http://127.0.0.1:8063/v1/chat/completions"
      model: "qwen3-asr"
      timeout_sec: 10
      context_max_terms: 0
      max_transcript_chars: 32
      auto_start: true
      model_dir: "~/.cache/models/asr/qwen3asr/qwen3-asr-0.6B-dynq-q40"
      server_threads: 4
      startup_timeout_sec: 90
    vad_trigger_threshold: 0.4
    vad_stop_threshold: 0.3
    vad_min_speech_duration_ms: 100
    vad_endpoint_hold_ms: 600
    vad_max_speech_duration_ms: 4000

  tts:
    enabled: true
    engine: "matcha:zh"
    playback_device: 1
    playback_rate: 48000
    channels: 1
    speed: 1.0
    volume: 80
    mixer_volume: 80
    speak_all_states: false

  target_aliases:
    香蕉: "banana"
    苹果: "apple"
    胡萝卜: "carrot"
    瓶子: "bottle"
    杯子: "cup"
```

- `trigger_words`：触发抓取命令的关键词。
- `cancel_words`：停止当前任务并返回观察状态的关键词。
- `home_words`：机械臂归位并退出程序的关键词。
- `split_command_timeout_ms`：分段语音命令等待目标名称的超时时间，单位毫秒。
- `echo_cancellation.mode`：回声处理模式。硬件已输出消回声录音时使用 `hardware_aec`；普通麦克风和扬声器组合使用 `webrtc_aec`；无法使用回声消除时可使用 `half_duplex`，TTS 播放期间会暂停识别。
- `echo_cancellation.delay_ms`：扬声器播放到回声进入麦克风的估计延迟，单位毫秒，仅用于 `webrtc_aec`。
- `echo_cancellation.noise_suppression`：是否对软件 AEC 输出启用低等级噪声抑制。
- `echo_cancellation.high_pass_filter`：是否对软件 AEC 输出启用高通滤波。

`webrtc_aec` 在 TTS 播放及短暂的回声尾音期间处理麦克风输入，播放结束后自动恢复原始麦克风音频。VAD 和 ASR 在两种路径之间保持连续运行。

- `asr.backend`：语音识别后端，可选 `sensevoice` 或 `qwen3_asr`。
- `voice.asr.device_name`：录音设备名称。配置后优先按名称解析当前设备编号；未配置时使用 `asr.device`。
- `asr.device`：本地录音设备编号，按硬件检查输出的采集设备编号填写。
- `asr.rate`、`asr.channels`：录音采样率和声道数。
- `asr.channel_index`：送入语音识别的物理声道编号。`-1` 表示对全部声道求平均；单声道输入只接受 `-1` 或 `0`。
- `asr.mixer_volume`：启动语音桥时设置的 ALSA 录音增益；`-1` 表示不修改系统 mixer。
- `asr.sensevoice.model_dir`：SenseVoice 模型目录。空值使用 SDK 默认模型路径。
- `asr.sensevoice.provider`：SenseVoice 推理 provider，真机配置为 `cpu`。
- `asr.sensevoice.num_threads`：SenseVoice 推理线程数。
- `asr.qwen3_asr.endpoint`：Qwen3-ASR 的 OpenAI 兼容 HTTP 接口地址，必须使用 `http` 或 `https`。
- `asr.qwen3_asr.model`：请求中的模型名称，不能为空。
- `asr.qwen3_asr.timeout_sec`：单次识别请求超时，单位秒，必须为正数。
- `asr.qwen3_asr.context_max_terms`：从命令词和目标别名生成识别上下文时保留的最大词条数；`0` 表示不自动生成上下文。
- `asr.qwen3_asr.max_transcript_chars`：接受的最大识别文本长度，必须为正整数；超长结果会被丢弃。
- `asr.qwen3_asr.auto_start`：本机端点不可用时，是否自动启动 `llama-server`。远程端点不会自动启动。
- `asr.qwen3_asr.model_dir`：自动启动服务时加载的 Qwen3-ASR 模型目录。
- `asr.qwen3_asr.server_threads`：自动启动服务时使用的推理线程数，必须为正整数。
- `asr.qwen3_asr.startup_timeout_sec`：等待自动启动服务就绪的最长时间，单位秒，必须为正数。
- `asr.vad_trigger_threshold`：开始收录语音的 vad 概率阈值。
- `asr.vad_stop_threshold`：结束收录语音的 vad 概率阈值。
- `asr.vad_min_speech_duration_ms`：允许识别的最短语音时长，单位毫秒。
- `asr.vad_endpoint_hold_ms`：VAD 低于停止阈值后继续等待同一语音段恢复的时间，单位毫秒。
- `asr.vad_max_speech_duration_ms`：单个语音段允许的最长时间，单位毫秒。达到上限后提交当前音频并重置 VAD。
- `tts.enabled`：是否启用状态语音播报。关闭后不启动 tts 引擎和播放设备。
- `tts.engine`：语音合成引擎及语言预设。
- `voice.tts.playback_device_name`：播放设备名称。配置后优先按名称解析当前设备编号；未配置时使用 `tts.playback_device`。
- `tts.playback_device`：本地播放设备编号，按硬件检查输出的播放设备编号填写。
- `tts.playback_rate`、`tts.channels`：播放采样率和声道数。
- `tts.speed`、`tts.volume`：合成语速和音量。
- `tts.mixer_volume`：启动语音桥时设置的 alsa pcm 音量；`-1` 表示不修改系统 mixer。
- `tts.speak_all_states`：是否播报全部 pipeline 状态；关闭时只播报关键状态。
- `target_aliases`：语音目标名称到 yolo 类别名的映射。

语音使用方法见[语音控制](voice_control.md)。

## 7. 配置 MuJoCo 服务与远程连接

本机仿真服务读取 `mujoco_server`：

```yaml
mujoco_server:
  listen: "127.0.0.1"
  port: 9090
```

- `mujoco_server.listen`：仿真服务监听地址。共享仿真启动脚本固定使用 `127.0.0.1`，跨设备通过 SSH 转发连接；直接启动服务时，`--listen` 可覆盖配置值。
- `mujoco_server.port`：仿真服务监听端口，范围为 `1–65535`。启动参数 `--listen` 和 `--port` 会覆盖配置值。

远程 pipeline 使用一个端点获取 RGB-D 帧并发送机械臂命令：

```yaml
remote_mujoco:
  host: "127.0.0.1"
  port: 9090
  frame_timeout_ms: 5000
  action_timeout_ms: 90000
```

- `remote_mujoco.host`：MuJoCo 服务的主机名或 IP 地址，不能为空；本机连接和 SSH 转发均使用 `127.0.0.1`。
- `remote_mujoco.port`：MuJoCo 服务端口，范围为 `1–65535`。
- `remote_mujoco.frame_timeout_ms`：等待远程 RGB-D 帧的超时时间，单位毫秒。
- `remote_mujoco.action_timeout_ms`：等待远程机械臂动作完成的超时时间，单位毫秒。

以上数值取自 `grasp_pipeline_manipulation_remote.yaml`。命令行覆盖方式如下：

| 入口 | 主机参数 | 端口参数 |
| --- | --- | --- |
| 直接运行应用 | `--remote-host` | `--remote-port` |
| 共享仿真脚本的 `grasp` 子命令 | `--host` | `--port` |

直接运行应用时，覆盖后的共享端点同时用于相机与机械臂。应用抓取服务的 `9090` 端口不能替换为组件通用设备服务的 `9100` 端口。

部署步骤见[MuJoCo 仿真运行](simulation.md)。
