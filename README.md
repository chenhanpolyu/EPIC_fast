<!--
 * @Author: ning-zelin zl.ning@qq.com
 * @Date: 2025-03-12 21:29:31
 * @LastEditors: chenhanpolyu
 * @LastEditTime: 2026-12-17 12:25:00
 * @Description: EPIC_fast (master) - Tunnel Adaptation, Performance Optimization & Stability Fixes
 * 
 * Copyright (c) 2025 by ning-zelin zl.ning@qq.com, All Rights Reserved. 
-->
<div align="center">
  <h1>
    EPIC_fast: Exploring on Point Clouds
  </h1>
</div>
<div align="center">
  <h2>
    A Lightweight LiDAR-Based AAV Exploration Framework for Large-Scale &amp; Narrow Tunnel Scenarios
  </h2>
</div>
<div align="center">
  <strong>
        Shuang Geng<sup>*</sup>,
        Zelin Ning<sup>*</sup>,
        Fu Zhang, and
        Boyu Zhou<sup>†</sup>
  </strong>
  <p>
    <sup>*</sup>Equal Contribution;&nbsp;
    <sup>†</sup>Corresponding Author
  </p>
  <a href="https://ieeexplore.ieee.org/document/10945408"><img src="https://img.shields.io/badge/Paper-IEEE RAL-004088.svg"/></a>
  <a href='https://arxiv.org/pdf/2410.14203.pdf'><img src='https://img.shields.io/badge/arXiv-2410.14203-red' alt='arxiv'></a>
  <a href='https://www.bilibili.com/video/BV1nrx5eaESY/?spm_id_from=333.1387.homepage.video_card.click&vd_source=07945b0b56417e213633c9332f4f4716'><img alt="Video" src="https://img.shields.io/badge/BiliBili-Video-purple"/></a>
</div>

## 💡 News
* **[2026.12]** **EPIC_fast (`master`)** released: adapted for narrow tunnels / underground roadways, global planning accelerated **~5×** (`208.7 ms → 41.5 ms`), plus full-stack safety & stability fixes!
* **[2025.03.28]** **EPIC** is officially published by RAL !
* **[2025.03.12]** The source code of **EPIC** is released !
* **[2025.03.08]** **EPIC** is accepted by RAL 2025 🚀 !

## 🚇 隧道场景自主探索演示（5 倍速）

![隧道自主探索（5倍速）](misc/tunnel_exploration_5x.gif)

## 📜 Introduction

**EPIC** (**E**xploring on **P**o**I**nt **C**louds) is a lightweight LiDAR-based AAV (Autonomous Aerial Vehicle) exploration framework that directly exploits point cloud data to explore large-scale environments. Experimental results demonstrate that our framework achieves faster exploration while significantly reducing memory consumption. (Click the image to view the original paper video)

[![video](misc/overview.png)](https://www.bilibili.com/video/BV1nrx5eaESY/?spm_id_from=333.1387.homepage.video_card.click&vd_source=07945b0b56417e213633c9332f4f4716)

Please cite our paper if you use this project in your research:

```bibtex
@ARTICLE{10945408,
  author={Geng, Shuang and Ning, Zelin and Zhang, Fu and Zhou, Boyu},
  journal={IEEE Robotics and Automation Letters}, 
  title={EPIC: A Lightweight LiDAR-Based AAV Exploration Framework for Large-Scale Scenarios}, 
  year={2025},
  volume={10},
  number={5},
  pages={5090-5097},
  keywords={Point cloud compression;Autonomous aerial vehicles;Memory management;Laser radar;Trajectory;Surface treatment;Real-time systems;Planning;Navigation;Faces;Aerial systems: perception and autonomy;motion and path planning;aerial systems: applications},
  doi={10.1109/LRA.2025.3555878}}
```

---

## 🛠️ Installation & Quick Start

### Test Environment
* Ubuntu 20.04 (also verified on WSL2 Ubuntu 20.04)
* ROS Noetic (`ros-noetic-desktop-full`)
* C++17 (`lidar_map` uses C++14)

### 🚀 Quick Start

#### 1. Clone and build
```bash
git clone -b master https://github.com/chenhanpolyu/EPIC_fast.git EPIC
cd EPIC
catkin_make -j8   # or: catkin build
```

#### 2. Prepare simulation point cloud maps (`.pcd`)
Download upstream simulation maps from [Google Cloud](https://drive.google.com/drive/folders/1tuoVo8PL1m2cmmufkHpu4e7hK36WhJs3?usp=drive_link) (or place your own `.pcd` maps such as `tunnel_filled.pcd` / `cave_ds0.3.pcd` / `garage_ds0.3.pcd` / `factory.pcd` / `bridge1.pcd`) into `src/MARSIM/map_generator/resource/`:

```bash
mkdir -p src/MARSIM/map_generator/resource
mv /path/to/downloaded/maps/*.pcd src/MARSIM/map_generator/resource/
```

#### 3. Run simulation
```bash
source /opt/ros/noetic/setup.bash
source ./devel/setup.bash

# 狭窄隧道场景（默认使用虚拟门、预设起始点、防盲降与全局规划加速）
roslaunch epic_planner tunnel.launch

# 其他可用场景：cave / garage / factory / bridge
roslaunch epic_planner cave.launch
roslaunch epic_planner garage.launch
roslaunch epic_planner factory.launch
roslaunch epic_planner bridge.launch
```

#### 常用启动参数
```bash
roslaunch epic_planner tunnel.launch use_gpu:=false       # 无 GPU / WSL 无硬件加速时使用 CPU 渲染
roslaunch epic_planner tunnel.launch debug_log:=true      # 开启详细诊断与耗时日志（默认 false）
roslaunch epic_planner tunnel.launch enable_viz:=false    # 关闭 RViz 调试可视化以节省算力（真机建议 false）
roslaunch epic_planner tunnel.launch map_file:=/abs/path/to/your_map.pcd
```

* `garage.launch` 默认等待 RViz 中的 `2D Nav Goal` 手动触发；`tunnel.launch` 与 `cave.launch` 默认配置了 `exploration_start`，起飞后自动飞往入口起点并开始自主探索。

---

## ✨ 相对原版 EPIC（`main` 分支）的主要改进

本分支（`master`）在原版 `EPIC`（`main` 分支）基础上，针对**狭窄隧道 / 地下巷道场景**、**全局规划实时性**、**MARSIM 仿真器兼容性**以及**高危崩溃/卡死 Bug** 做了系统性改造与实测验证：

### 1. 狭窄隧道 / 地下巷道适配与全链路安全约束
* **全链路虚拟门（Virtual Door）**：由圆心、半径和法向量定义圆形平面，在 **拓扑骨架建图与裁剪**（`pruneCrossDoorEdges`）、**历史里程计图**、**视点筛选**、**局部 `BubbleAstar`** 与 **MINCO 轨迹安全校验**（`checkTrajCollision` / `flyToSafeRegion`）全链路拦截穿越虚拟门的路径。配置了虚拟门后可通过 `/planning/virtual_doors` 在 RViz 中直观显示。
* **预设探索起始点与干净返航退出（`GO_TO_START` → `FINISH`）**：配置 `exploration_start` 后，无人机启动先自主飞往起始点（允许进门），进入探索后再开启虚拟门限制；探索完成后自动沿拓扑路径返回起点并发布 `/planning/finish`（`traj_server` 平滑悬停，`exploration_node` 干净退出）。
* **雷达下盲区防盲降（Steep-Descent Guard）**：针对上仰雷达（如 `lidar_pitch: 40°`）下方存在扫描盲区的问题，在 `lidar_map` 与 `pointcloud_topo` 中新增最大俯冲角限制（`max_descent_angle_deg: 30.0`）与 `hasObservedFloorBelow()` 检查——仅在下方已观测到真实地面时允许陡降（如退出死胡同），严禁盲目向下穿入未扫描区域。
* **新增场景与部署开关**：新增 `tunnel` 与 `bridge` 场景的 launch/yaml 配置（所有参数均附详细中文注释与调参参考）；新增 `debug_log` 与 `enable_viz` 开关，真机部署关闭后可省去诊断日志与 RViz `MarkerArray` 序列化开销。

```yaml
# 虚拟门与探索起始点示例（src/global_planner/exploration_manager/config/*.yaml 或 simulation_*.launch）
virtual_door_num: 1
door_0/center: [3.0, 0.3, 1.0]
door_0/radius: 9.0
door_0/normal: [1.0, 0.0, 0.0]
exploration_start: [5.0, 0.6, 1.0]
```

### 2. 全局与局部规划质量及鲁棒性提升
* **真实拓扑 A* 返航代价与对称路径缓存**：将 TSP 代价矩阵中 `mat(i, 0)` 的近似直线替换为主动计算到 `home` 的真实拓扑路径代价，并加入线程安全的对称路径缓存（`0.25 m` 量化、正缓存 15 s / 不可达负缓存 1.0 s），避免重复 A* 搜索。
* **防走廊来回折返与视点遮挡加固**：启用速度方向一致性权重（`w_vdir: 2.0`）、统一 `mat(0, i)` 到 `distance_odom2vp`（配合 2 m 滞回折扣），同时收紧 `FrontierManager::selectBestViewpoint` 射线遮挡采样（步长 `0.20 m → 0.10 m`、净空阈值 `0.12 m → 0.18 m`、末端 `0.25 m`），有效阻断薄墙/稀疏点云穿透选点。
* **局部规划防卡死恢复**：修复 `planner_manager.cpp` 中 `checkTrajCollision()` 前 `local_data_.start_time_` 未更新的时间戳错位 bug；在 `FastExplorationFSM` 与 `FastExplorationManager` 中加入同一目标连续局部规划失败 20 次后的 45 s 临时黑名单与全局重规划恢复机制。
* **偏航角控制简化**：将原先高开销的 FOV 采样 `YawTrajOpt` 替换为在 `traj_server` 中直接跟随轨迹速度前进方向并做角速度限幅（`max_yaw_rate`）。

### 3. 计算效率优化（隧道场景 GPU 实测提速约 5×）

通过以下核心机制大幅压低单次全局规划耗时（已通过完整 GPU 仿真闭环验证）：
* **`updateGoalNode()` 耗时消除**：去掉 `t2` 前冗余调用；在 `cleanup_nodes()` 前通过 `adoptGoalNodeEdges()` 直接复用已插入视点算好的骨架边；兜底搜索改为仅对 27 邻域内最近 12 个骨架点先做 `only_raycast`、失败再 8 线程动态调度 A*。
* **TSP 代价矩阵加速**：将上三角 `(vp_i, vp_j)` 与 `(vp_i, home)` 拍平成一维任务列表，以 8 线程 `schedule(dynamic, 2)` 消除负载不均，并叠加 1.0 s 不可达负缓存。
* **拓扑骨架更新优化（`updateSkeleton`）**：修复 `getRegionsToUpdate()` 去重截断逻辑并优先更新空分区（`max_update_region_num: 12`）；开启 `incremental_conn_update` 增量校验；`checkNbr` 对未改变的安全边跳过重写与代价重算；未连接潜在邻居按距离截断并取最近 8 个；优化 `ParallelBubbleAstar::search()` 栈上步长数组与按需分配；单源 Dijkstra `computeReachableDistances()` 取代 60 次串行搜索，并配合 `hasObservedFloorBelow()` 单调正缓存与单次搜索局部缓存。

| 全局规划阶段 | 原先优化前基线均值 | 最新优化后均值 | P50 | 降幅 |
| :--- | ---: | ---: | ---: | ---: |
| `update topo skeleton` | 38.77 ms | **13.38 ms** | 12.74 ms | **-65.5%** |
| `remove unreachable` | 15.57 ms | **9.88 ms** | 10.77 ms | **-36.5%** |
| `insert vp to graph`（含第 1 次 `updateGoalNode`） | 48.60 ms | **0.49 ms** | 0.46 ms | **-99.0%** |
| 未单独打印尾部（第 2 次 `updateGoalNode`） | ~39.7 ms | **~0 ms** | — | **~-100%** |
| `tsp cost matrix` | 46.59 ms | **4.57 ~ 6.99 ms** | 6.76 ms | **-85.0% ~ -90.2%** |
| **`total global plan` 总耗时** | **208.72 ms** | **41.46 ms** | **40.58 ms** | **-80.1%（~5.0× 加速）** |

> 隧道场景 GPU 闭环实测结果：探索总里程 `393.51 m`，耗时 `302.3 s` 精准返回起始点 `(5.00, 0.60, 1.00)` 悬停并干净退出（`clean_exit = True`）；全程 **`Lost heartbeat = 0`**、**`0` 段错误**、**`0` 虚拟门穿越**、**`0` 穿墙出界采样（`0 / 3022`）**。

### 4. MARSIM 仿真器与核心稳定性修复
* **WSL2 时钟回跳 & 动力学鲁棒性**：`quadrotor_dynamics_node` 改用 `std::chrono::steady_clock` 计算步长并钳制异常 `dt`；`dynamics.hpp` 改用四元数精确指数映射（杜绝 NaN 姿态变换）；`cascadePID.hpp` 增加推力/加速度/倾角安全限幅。
* **渲染与启动配置修复**：`local_sensing` 改用 `find_package(glfw3)` 并请求 OpenGL 3.3 core（兼容 WSL/D3D12）；`single_drone_with_fuel.xml` 移除残留 `launch-prefix` 导致的 XML 解析卡死并将 `min_raylength` 降至 `0.2 m` 消除近墙盲区；修复 `ApproximateTime` 同步队列丢帧导致的 `no odom` 与 `cave`/`garage` 降采样双节点内存翻倍问题。
* **崩溃与边界修复**：修复 `planExploreTraj` 中 `start_idx == -1` 迭代器越界 `cfree` 崩溃、`global_planning.cpp` 中 `cluster2remove` 误删前沿簇、`LocalTrajData` 未初始化字段、`BubbleAstar` 与 `FastExplorationFSM` 析构顺序崩溃，以及 `historical_odom_graph.cpp` 移除非法 `exit(1)`。
* **仓库清理**：通过 `.gitignore` 与索引清理移除原仓库源码树内遗留的 `build/`、`cmake-build-debug/`、`bin/`、`lib/` 及临时测试文件。

---

## ⚠️ Known Issues

* After launching the program, if the terminal keeps displaying a `no odom` warning, this is likely due to graphics card compatibility issues or insufficient RAM when loading full-resolution maps. You can pass `use_gpu:=false` or use a voxel-downsampled `.pcd` map; also refer to [this issue](https://github.com/SYSU-STAR/EPIC/issues/6) for GPU driver details.

---

## 🤓 Acknowledgments

We would like to express our gratitude to the following projects, which have provided significant support and inspiration for our work:
- [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER): A general-purpose trajectory optimizer for multicopters, our local planner is based on it.
- [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL): An efficient framework for fast UAV exploration from which our global planner draws inspiration.
- [MARSIM](https://github.com/hku-mars/MARSIM): A lightweight point-realistic simulator for LiDAR-based UAVs upon which our simulator is built.
- [FALCON](https://github.com/HKUST-Aerial-Robotics/FALCON): An efficient framework for fast UAV exploration, from which our method for constructing topological maps draws inspiration.
