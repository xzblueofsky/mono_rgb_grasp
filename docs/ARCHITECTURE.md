# Architecture

## 三层职责

- `calibration`: 离线一次性结果（内参、平面、SE2）
- `runtime`: 在线推理（图像 -> 分割 -> 像素映射 -> base）
- `api`: 对外稳定接口（正式项目依赖）

## 坐标链路

`pixel (u,v)` -> `camera 3D` -> `tag plane (x,y)` -> `base (X,Y,Z)`

## 设计原则

- 阶段文件显式落盘，便于排查
- 算法模块可替换（分割后端、IK 求解器）
- API 层稳定，内部实现可演进
