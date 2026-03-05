# Architecture

## 四层职责

- `calibration`: 离线一次性结果（内参、平面、SE2）
- `config`: 配置一致性校验（分辨率、单位、坐标方向）
- `runtime`: 在线推理（图像 -> 分割 -> 像素映射 -> base）
- `robot`: FK/IK/Jacobian + 硬件动作下发

## 坐标链路

`pixel (u,v)` -> `camera 3D` -> `tag plane (x,y)` -> `base (X,Y,Z)`

## 运动执行链路

`image` -> `RuntimePipeline` -> `target base xyz` -> `pregrasp xyz` -> `DLS迭代控制` -> `send action`

## 设计原则

- 阶段文件显式落盘，便于排查
- 算法模块可替换（分割后端、IK 求解器）
- API 层稳定，内部实现可演进
- 先校验配置一致性，再执行运动控制
