# STEP BY STEP（按步骤完成）

## 0. 你要准备什么

- 机械臂 URDF 文件路径
- 关节名顺序（与控制链一致）
- 相机分辨率（后续内参、图像必须一致）
- 桌面平面采样点（相机坐标）
- tag 平面与 base 平面对应点


## 0.5 模型文件放置（新目录约定）

请把以下文件放在项目根目录的 `models/` 下：
- `models/FastSAM-x.pt`
- `models/so101_new_calib.urdf`

当前项目默认就是这个约定，文档和示例脚本已对齐。

## 1. 内参获取（只做一次，换分辨率需重做）

命令：

```bash
python -m mono_rgb_grasp.cli.intrinsics_dump --out configs/camera_intrinsics.json
```

检查输出文件：
- `width/height`
- `fx/fy/cx/cy`

## 2. 标定（建议按 2.1 -> 2.2）

### 2.1 桌面平面标定

编辑 `configs/plane_points.example.json`:
- `points_cam_xyz`: 桌面上至少 3 个点（建议 6+）
- `origin_hint`: 你希望作为平面原点的参考点
- `x_hint`: 平面 x 轴参考方向

执行：

```bash
python -m mono_rgb_grasp.cli.calibrate_plane --input configs/plane_points.example.json --out configs/plane_model.json
```

### 2.2 tag 平面 -> base 平面标定

编辑 `configs/point_pairs.example.json`:
- `src_tag_xy`: 在 tag 平面测到的点
- `dst_base_xy`: 机械臂 base 平面对应点

执行：

```bash
python -m mono_rgb_grasp.cli.calibrate_base --pairs configs/point_pairs.example.json --out configs/tag_to_base_se2.json
```

## 3. 运行

### 3.1 配置分割后端

编辑 `configs/runtime.yaml`:
- `segmentation.backend`
- 建议先用 `mask_file` 跑通，再换 `fastsam`

### 3.2 执行

```bash
python -m mono_rgb_grasp.cli.run_runtime --image /path/to/image.jpg --config configs/runtime.yaml --out data/runtime_result.json
```

## 4. 对接正式项目（关键接口）

接口入口：
- [interfaces.py](/Users/zhaoxin/worksapce/code/sweetRobot/mono_rgb_grasp/src/mono_rgb_grasp/api/interfaces.py)

你可以直接调用：
- `joints_to_end_pose(...)`
- `end_pose_to_joints(...)`
- `plan_joint_sequence(...)`
- `segment_image(...)`
- `pixel_to_base(...)`

## 5. 我补充的两个必要能力

除了你提出的 5 个接口，建议再固定两个：

1. 配置一致性校验（分辨率、单位、坐标系方向）
2. 运行结果结构化落盘（JSON）

本项目已默认 JSON 落盘，配置校验可在后续按你真实硬件参数继续增强。
