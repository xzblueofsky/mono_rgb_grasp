# mono_rgb_grasp

面向“眼在手外单目 RGB 相机 + 机械臂桌面抓取”的可维护项目模板，显式分离三阶段：

1. `内参获取`
2. `标定`
3. `运行`

并提供稳定 API：

1. 输入关节角 -> 输出末端位置
2. 输入末端位置 -> 输出关节角（IK）
3. 输入起点/终点坐标 -> 输出关节角动作序列
4. 输入图片 -> 输出分割结果
5. 输入像素坐标 -> 输出机械臂 base 坐标

## 项目结构

```text
mono_rgb_grasp/
├─ configs/                   # 所有运行/标定配置
├─ data/                      # 输出结果
├─ docs/                      # 详细说明文档
├─ models/                    # 本地模型与URDF（FastSAM权重、机械臂URDF）
├─ scripts/                   # 一键命令入口（可选）
├─ src/mono_rgb_grasp/
│  ├─ api/                    # 下游正式项目调用 API
│  ├─ calibration/            # 内参/SE2/平面模型标定
│  ├─ cli/                    # 三阶段命令行入口
│  ├─ geometry/               # 几何模型与像素映射
│  ├─ perception/             # 分割后端（HSV/FastSAM/Mask）
│  ├─ robot/                  # FK/IK/轨迹规划
│  └─ runtime/                # 运行时编排
└─ tests/
```

## 快速开始

```bash
cd /Users/zhaoxin/worksapce/code/sweetRobot/mono_rgb_grasp
python -m venv .venv
source .venv/bin/activate
pip install -e '.[dev]'
```

按需安装：

```bash
pip install -e '.[realsense,apriltag,sam,kinematics]'
```

## 三阶段执行

### 阶段 1: 获取相机内参

```bash
python -m mono_rgb_grasp.cli.intrinsics_dump \
  --out configs/camera_intrinsics.json \
  --width 1280 --height 720 --fps 30
```

### 阶段 2: 标定

2.1 标定桌面平面（输入示例见 `configs/plane_points.example.json`）

```bash
python -m mono_rgb_grasp.cli.calibrate_plane \
  --input configs/plane_points.example.json \
  --out configs/plane_model.json
```

2.2 标定 tag 平面到机械臂 base 平面的 SE2（输入示例见 `configs/point_pairs.example.json`）

```bash
python -m mono_rgb_grasp.cli.calibrate_base \
  --pairs configs/point_pairs.example.json \
  --out configs/tag_to_base_se2.json
```

### 阶段 3: 运行

```bash
python -m mono_rgb_grasp.cli.run_runtime \
  --image /path/to/image.jpg \
  --config configs/runtime.yaml \
  --out data/runtime_result.json
```

运行结果 `data/runtime_result.json` 会给出：
- 分割目标像素坐标
- 相机系目标坐标
- tag 平面坐标
- base 坐标
- 朝向角（可用时）

## API 使用

正式接入可直接调用 [src/mono_rgb_grasp/api/interfaces.py](/Users/zhaoxin/worksapce/code/sweetRobot/mono_rgb_grasp/src/mono_rgb_grasp/api/interfaces.py)。

## 详细说明

请看 [docs/STEP_BY_STEP.md](/Users/zhaoxin/worksapce/code/sweetRobot/mono_rgb_grasp/docs/STEP_BY_STEP.md)。


## 模型目录约定

- FastSAM 权重默认放在 `models/FastSAM-x.pt`
- 机械臂 URDF 默认放在 `models/so101_new_calib.urdf`
- `configs/runtime.yaml` 已按该目录约定配置
