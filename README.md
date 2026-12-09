# TRON 1 轮足机器人 ROS Noetic 建图导航与运控仿真工程

本项目为重庆大学国家（市）级大学生创新训练计划项目 **《面向复杂工业环境的轮足机器人自主巡检和物资搬运系统》**（项目编号：`202610611338`）的完整 **ROS Noetic（Ubuntu 20.04）** 三维建图定位、动态行人避障导航与八自由度轮足强化学习运控仿真源码仓库。

---

## 目录结构（三大 ROS Noetic 工作空间）

```text
tron1-ros-noetic-nav-locomotion-sim/
├── tron1_ws/src/                       # 工作空间 A：3D 激光惯性 SLAM 与自主导航主栈
│   ├── fast-lio-mapping_and_localization-sc-qn/   # FAST-LIO-SAM 3D 建图定位与 Scan Context 回环优化
│   ├── livox_ros_driver2/                         # Livox Mid-360 3D 激光雷达与内置 IMU 驱动
│   └── sentry_navigation/                         # ROS move_base（GlobalPlanner + TEB）导航配置与启动文件
├── tron1_locomotion_ws/src/            # 工作空间 B：8-DoF 轮足运控、RL 部署、越障与动态避障核心栈
│   ├── tron1_wf_step/                             # 2.5D 抗倾斜地形建图、前向激光动态行人保护区、动态包络监控与速度适配
│   ├── tron1_wheel_brake_controller/              # 500 Hz 轮端有限力矩 PD 制动控制器（ros_control 插件）
│   ├── tron1_wf_sim/                              # 8-DoF 轮足动力学直连仿真接口
│   ├── tron1_pf_sim/ & tron1_pf_lidar/            # 点足仿真与激光雷达挂载配置
│   ├── tron1-rl-deploy-ros/                       # 50 Hz ONNX RL 策略推理与 500 Hz 底层 C++ 控制器（含 WF/PF ONNX 权重）
│   ├── tron1-gazebo-ros/                          # TRON 1 Gazebo 11 仿真桥接与环境模型
│   └── limxsdk-lowlevel/                          # 底层运动控制 SDK 头文件与库
├── tron1_sim_ws/src/                   # 工作空间 C：2D Stage / 3D Gazebo 基础导航验证环境
│   ├── tron1_nav_sim/                             # Stage 2D 工业通道基础导航与未知障碍避让仿真
│   ├── tron1_slam_sim/                            # Gazebo 3D 仓储 FAST-LIO-SAM 建图与闭环导航仿真
│   └── robot_description/                         # TRON 1 轮足/点足/足板 URDF 与三维模型资源
└── scripts/                            # WSL / Ubuntu 一键启动辅助脚本
    ├── tron1-navigation                           # 启动 Stage 2D 基础巡航验证
    ├── tron1-slam3d                               # 启动 Gazebo 3D FAST-LIO-SAM 建图导航
    └── tron1-wf-navigation                        # 启动 8-DoF 轮足越障与动态行人避障全栈仿真
```

---

## 核心技术链路

1. **智能感知与三维建图定位 (`tron1_ws`)**：
   - 采用 **Livox Mid-360** 3D 激光雷达（内置 IMU）+ **Intel RealSense D435i** 双目深度相机；
   - 基于 **FAST-LIO-SAM（10 Hz）** 构建环境三维点云并按通行高度投影生成标准二维占据栅格导航地图（`.pgm/.yaml`，分辨率 `0.05 m`），在 Gazebo 3D 闭环测试中平面定位 RMSE 达 `0.0548 m`。
2. **两层路径规划与激光动态行人避障 (`tron1_ws` + `tron1_locomotion_ws/src/tron1_wf_step`)**：
   - 全局规划采用 `GlobalPlanner`，局部规划采用 `teb_local_planner`；
   - `obstacle_guard.py` 直接读取实时水平激光扫描（`/scan`，10 Hz），在机身前进航向正前方动态构建 `1.65 m × ±1.00 m` 激光安全保护区：行人闯入命中 `≥ 3` 点立即拦截前进速度实现平稳零速停让，同时导航层刷新局部障碍地图并由 TEB 在障碍物两侧重新规划平滑绕行轨迹，保护区净空后驱动底层平滑绕行并回归原巡检路线（单人横穿窄通道仿真停让 `2.96 s`、最小安全净空 `1.021 m`、0 碰撞）。
3. **轮足双模态强化学习运控 (`tron1_locomotion_ws`)**：
   - 离线通过 Isaac Gym 8,192 并行环境非对称 Actor-Critic PPO 导出轮式（WF）与足式（PF）双套轻量 ONNX 策略；
   - 底层 C++ 实时框架基于 `ros_control` 以 `decimation = 10` 耦合 `50 Hz` ONNX 推理与 `500 Hz` 关节 PD 力矩闭环（腿关节 `±80 N·m`、轮关节 `±40 N·m`），在 Gazebo 8-DoF 动力学仿真中实现连续 6 级×5 cm 实验台阶与 7.125° 坡道平稳无碰撞穿越。

---

## 环境依赖与编译说明

- **操作系统**：Ubuntu 20.04 LTS（支持物理机或 WSL2）
- **ROS 版本**：ROS Noetic Desktop Full (`ros-noetic-desktop-full`)
- **主要依赖**：
  - `ros-noetic-navigation`、`ros-noetic-teb-local-planner`、`ros-noetic-ros-control`、`ros-noetic-gazebo-ros-control`
  - `GTSAM`（≥ 4.0）、`PCL`、`Eigen3`、`ONNX Runtime C++`

### 分别编译三个工作空间

```bash
# 1. 编译三维 SLAM 与导航工作空间
cd tron1_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash

# 2. 编译 8-DoF 轮足运控与动态避障工作空间
cd ../tron1_locomotion_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash

# 3. 编译基础仿真验证工作空间
cd ../tron1_sim_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### 仿真启动示例

```bash
# 8-DoF 轮足跨构型越障与动态行人避障全栈仿真
roslaunch tron1_wf_step navigation.launch

# 仅启动 8-DoF 轮足迈步运控仿真
roslaunch tron1_wf_step wf_step.launch
```

---

## 许可与上游致谢

本工程基于 ROS Noetic 生态开发，其中 `tron1-rl-deploy-ros`、`tron1-gazebo-ros`、`limxsdk-lowlevel`、`robot_description`、`fast-lio-mapping_and_localization-sc-qn` 与 `livox_ros_driver2` 遵循各自上游开源仓库许可协议。为控制仓库体积，已剔除编译中间产物（`build/`、`devel/`）与上游大体积演示动图（`.gif`）。
