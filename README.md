# mono_rgb_grasp

面向“眼在手外单目 RGB 相机 + 机械臂桌面抓取”的可维护项目模板，显式分离四阶段：

1. `内参获取`
2. `标定`
3. `运行（图像到base坐标）`
4. `运动执行（控制机械臂到目标点）`

## 项目结构

```text
mono_rgb_grasp/
├─ configs/                   # 运行/标定/控制配置
├─ data/                      # 输出结果
├─ docs/                      # 详细说明文档
├─ models/                    # 本地模型与URDF（FastSAM权重、机械臂URDF）
├─ scripts/                   # 一键命令入口
├─ src/mono_rgb_grasp/
│  ├─ api/                    # 下游正式项目调用 API
│  ├─ calibration/            # 内参/SE2/平面模型标定
│  ├─ cli/                    # 命令行入口
│  ├─ config/                 # 配置一致性校验
│  ├─ geometry/               # 几何模型与像素映射
│  ├─ perception/             # 分割后端（HSV/FastSAM/Mask）
│  ├─ robot/                  # FK/IK/轨迹规划/机器人控制
│  └─ runtime/                # 在线推理与运动执行
└─ tests/
```

## 快速开始

```bash
cd /Users/zhaoxin/worksapce/code/sweetRobot/move_by_order/mono_rgb_grasp
python -m venv .venv
source .venv/bin/activate
pip install -e '.[dev]'
pip install -e '.[realsense,apriltag,sam,kinematics]'
```

## 模型目录约定

- FastSAM 权重：`models/FastSAM-x.pt`
- 机械臂 URDF：`models/so101_new_calib.urdf`

## 核心 API

入口：[src/mono_rgb_grasp/api/interfaces.py](/Users/zhaoxin/worksapce/code/sweetRobot/move_by_order/mono_rgb_grasp/src/mono_rgb_grasp/api/interfaces.py)

- `joints_to_end_pose(...)`：输入关节角 -> 输出末端位姿
- `end_pose_to_joints(...)`：输入末端位置 -> 输出IK关节角
- `plan_joint_sequence(...)`：输入起点/终点 -> 输出关节角序列
- `segment_image(...)`：输入图片 -> 输出分割与目标几何
- `pixel_to_base(...)`：输入图片 -> 输出目标 base 坐标
- `validate_runtime_config(...)`：配置一致性校验（分辨率、单位、坐标系方向）
- `move_arm_to_detected_target(...)`：完整流程控制机械臂到目标点

## 阶段命令

### 阶段1：相机内参

```bash
python -m mono_rgb_grasp.cli.intrinsics_dump --out configs/camera_intrinsics.json --width 1280 --height 720 --fps 30
```

### 阶段2：标定

```bash
python -m mono_rgb_grasp.cli.calibrate_plane --input configs/plane_points.example.json --out configs/plane_model.json
python -m mono_rgb_grasp.cli.calibrate_base --pairs configs/point_pairs.example.json --out configs/tag_to_base_se2.json
```

### 阶段3：运行（图像到base）

```bash
python -m mono_rgb_grasp.cli.run_runtime --image /path/to/image.jpg --config configs/runtime.yaml --out data/runtime_result.json
```

### 配置一致性校验

```bash
python -m mono_rgb_grasp.cli.validate_config --runtime-config configs/runtime.yaml --image /path/to/image.jpg --out data/config_report.json
```

### 阶段4：完整运动执行（检测并移动到目标点）

```bash
python -m mono_rgb_grasp.cli.move_to_target \
  --image /path/to/image.jpg \
  --runtime-config configs/runtime.yaml \
  --control-config configs/control.example.yaml \
  --out data/motion_result.json
```

`--dry-run` 可只做视觉与运动规划，不连接机械臂。

## 详细文档

- [STEP_BY_STEP.md](/Users/zhaoxin/worksapce/code/sweetRobot/move_by_order/mono_rgb_grasp/docs/STEP_BY_STEP.md)
- [ARCHITECTURE.md](/Users/zhaoxin/worksapce/code/sweetRobot/move_by_order/mono_rgb_grasp/docs/ARCHITECTURE.md)
