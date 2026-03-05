# STEP BY STEP（按步骤完成）

## 0. 准备清单

- 机械臂 URDF 文件（默认 `models/so101_new_calib.urdf`）
- FastSAM 权重（默认 `models/FastSAM-x.pt`）
- 关节名顺序与控制链一致
- 相机分辨率（内参与图像必须一致）
- 桌面平面采样点（相机坐标）
- tag 平面与 base 平面对应点

## 1. 内参获取（只做一次，换分辨率需重做）

```bash
python -m mono_rgb_grasp.cli.intrinsics_dump --out configs/camera_intrinsics.json
```

检查输出：`width/height/fx/fy/cx/cy`

## 2. 标定（建议按 2.1 -> 2.2）

### 2.1 桌面平面标定

编辑 `configs/plane_points.example.json`：
- `points_cam_xyz`: 桌面点（建议 6+）
- `origin_hint`: 平面原点参考
- `x_hint`: 平面 x 轴参考

```bash
python -m mono_rgb_grasp.cli.calibrate_plane --input configs/plane_points.example.json --out configs/plane_model.json
```

### 2.2 tag 平面 -> base 平面标定

编辑 `configs/point_pairs.example.json`：
- `src_tag_xy`: tag 平面点
- `dst_base_xy`: 机械臂 base 平面对应点

```bash
python -m mono_rgb_grasp.cli.calibrate_base --pairs configs/point_pairs.example.json --out configs/tag_to_base_se2.json
```

## 3. 运行（图像 -> base目标）

编辑 `configs/runtime.yaml`，确认：
- `intrinsics_json`
- `plane_model_json`
- `tag_to_base_se2_json`
- `segmentation.backend`
- `segmentation.weights: models/FastSAM-x.pt`（使用 fastsam 时）

```bash
python -m mono_rgb_grasp.cli.run_runtime --image /path/to/image.jpg --config configs/runtime.yaml --out data/runtime_result.json
```

## 4. 配置一致性校验（新增）

可校验三类问题：
- 分辨率一致性（图像 vs 相机内参）
- 单位合理性（米/毫米错配常见）
- 坐标方向（轴向与右手系）

```bash
python -m mono_rgb_grasp.cli.validate_config \
  --runtime-config configs/runtime.yaml \
  --image /path/to/image.jpg \
  --expect-tag-x-to-base-x 1 \
  --expect-tag-y-to-base-y 1 \
  --out data/config_report.json
```

返回 `ok=true` 才建议进入运动执行。

## 5. 完整机械臂控制到目标点（新增）

参考了旧项目 `project/apriltag/alohamini_control/d455_detect_and_move.py` 的做法，已在新项目中实现完整流程：
- 图像分割得到目标像素
- 映射到 base 坐标
- 先到 pregrasp，再下探到目标点
- 采用 Jacobian + DLS 在线迭代控制

编辑 `configs/control.example.yaml`：
- `remote_ip`
- `urdf_path`（默认 `models/so101_new_calib.urdf`）
- `ee_frame`、`joint_names`
- 运动参数（`pregrasp_offset_m`, `tol_m`, `max_iters` 等）

执行：

```bash
python -m mono_rgb_grasp.cli.move_to_target \
  --image /path/to/image.jpg \
  --runtime-config configs/runtime.yaml \
  --control-config configs/control.example.yaml \
  --out data/motion_result.json
```

不连机械臂先联调：

```bash
python -m mono_rgb_grasp.cli.move_to_target \
  --image /path/to/image.jpg \
  --runtime-config configs/runtime.yaml \
  --control-config configs/control.example.yaml \
  --out data/motion_result_dry.json \
  --dry-run
```

## 6. 对接正式项目（接口入口）

- [interfaces.py](/Users/zhaoxin/worksapce/code/sweetRobot/move_by_order/mono_rgb_grasp/src/mono_rgb_grasp/api/interfaces.py)
