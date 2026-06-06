# 基于 `test.launch` 的系统框架设计文档

## 1. 文档目的

本文档面向当前启动入口 `src/robot_bringup/launch/test.launch`，用于说明整套系统的分层结构、模块职责、数据接口和后续扩展方式。设计重点如下：

- 算法独立：定位算法可以替换，但系统其余部分不需要跟着大改。
- 模块清晰：每个模块只负责一类能力，避免建图、定位、导航、仿真耦合在一起。
- 接口稳定：统一使用 ROS 话题、TF 和标准消息作为模块边界。
- 双模式复用：同一套启动框架同时支持建图模式和重定位模式。

## 2. 启动入口与运行模式

`test.launch` 通过参数 `mode` 切换系统运行形态：

| 模式 | 作用 | 关键节点 |
| --- | --- | --- |
| `map_build` | 在线建图并保存 2D/3D 地图 | `octomap_server`、`save_map.py`、`rviz` |
| `localization` | 读取已有 2D/3D 地图并执行重定位 | `map_server`、`octomap_server_node`、`location_short_time.py`、`rviz` |

两种模式共用以下基础模块：

- 机器人模型与仿真环境加载
- 机器人状态发布与 TF 树构建
- `robot_pose_ekf` 状态融合
- 深度点云降采样
- 点云转激光扫描
- `move_base` 导航与局部避障

这意味着系统骨架本身并不依赖某一种具体定位算法，算法只是在 `localization` 模式下作为一个可插拔能力挂接进来。

## 3. 总体架构

```text
                               +----------------------+
                               |   Gazebo / World     |
                               +----------+-----------+
                                          |
                                          v
                               +----------------------+
                               |  Robot Model / TF    |
                               | get_model + spawn    |
                               +----------+-----------+
                                          |
                    +---------------------+----------------------+
                    |                                            |
                    v                                            v
          +----------------------+                     +----------------------+
          | robot_pose_ekf       |                     | D435 PointCloud      |
          | IMU + Odom Fusion    |                     | /d435/.../points     |
          +----------+-----------+                     +----------+-----------+
                     |                                            |
                     | odom_combined / TF                         v
                     |                                  +----------------------+
                     |                                  | VoxelGrid            |
                     |                                  | 点云降采样           |
                     |                                  +----------+-----------+
                     |                                             |
                     |                              /points_downsampled
                     |                                             |
          +----------+----------------+                +-----------+------------+
          |                           |                |                        |
          v                           v                v                        v
 +------------------+      +------------------+  +------------------+  +----------------------+
 | move_base        |      | Reloc Algorithm  |  | octomap_server   |  | pointcloud_to_scan   |
 | 全局/局部规划     |      | 可替换定位算法层   |  | 3D地图/2D投影      |  | 3D->2D感知转换        |
 +--------+---------+      +---------+--------+  +---------+--------+  +----------+-----------+
          |                          |                     |                      |
          | /cmd_vel                 | /initialpose        | /map                 | /scan
          |                          | map->odom TF        | /octomap centers     |
          +--------------------------+---------------------+----------------------+
```

## 4. 分层设计

### 4.1 仿真与机器人模型层

相关组件：

- `xiaoqiang_udrf/launch/get_model.launch`
- `gazebo_ros/launch/empty_world.launch`
- `gazebo_ros/spawn_model`
- `joint_state_publisher`
- `robot_state_publisher`

职责说明：

- 加载机器人 URDF/Xacro 模型。
- 在 Gazebo 中创建仿真环境和机器人实例。
- 发布关节状态和静/动态 TF，形成机器人几何结构基础。

设计边界：

- 该层只负责“机器人长什么样、在仿真里如何出现”，不参与定位、建图和导航决策。
- 只要保持 TF 和 `robot_description` 稳定，后续算法层可以自由替换。

### 4.2 状态估计与基础坐标层

相关组件：

- `robot_pose_ekf`

输入：

- 里程计信息
- `/imu`

输出：

- `odom_combined`
- 机器人基础运动状态 TF

职责说明：

- 融合 IMU 和里程计，提供比单一传感器更平滑的基础位姿估计。
- 为局部代价地图、扫描过程和定位算法提供统一的运动参考坐标系。

设计边界：

- 该层不负责全局定位，只负责提供局部连续位姿。
- 全局定位算法输出的是 `map -> odom_combined`，而不是直接接管底层里程计。

### 4.3 感知预处理层

相关组件：

- `nodelet manager`
- `pcl/VoxelGrid`
- `pointcloud_to_laserscan_node`

输入：

- `/d435/depth/color/points`

输出：

- `/d435/depth/color/points_downsampled`
- `/scan`

职责说明：

- 对 RealSense 深度点云做降采样，降低后续建图、定位和导航计算负担。
- 将 3D 点云投影为 2D 激光扫描，供 `move_base` 的代价地图使用。

设计边界：

- 该层只做“数据标准化”，不关心上层是用于建图、ICP、特征匹配还是学习式定位。
- 任何新的定位算法都优先复用这一层输出，避免重复接相机原始数据。

### 4.4 地图服务层

#### 4.4.1 建图子模块

相关组件：

- `octomap_server.launch`
- `save_map.py`

职责说明：

- 使用降采样后的点云构建 3D OctoMap。
- 同时将 3D 地图投影为 2D `map`，供导航使用。
- 通过 `save_map.py` 在收到 `/save_stop_label` 后保存：
  - 2D 地图：`map_server/map_saver`
  - 3D 地图：`octomap_server/octomap_saver`

设计边界：

- 建图结果以“地图服务”的形式提供，而不是绑死在某个定位节点内部。
- 地图保存与系统退出逻辑集中在单独模块，避免散落在导航或算法脚本中。

#### 4.4.2 地图加载子模块

相关组件：

- `map_server`
- `octomap_server_node`

职责说明：

- 读取 `mymap.yaml` 提供 2D 栅格地图。
- 读取 `3d_map.ot` 提供 3D OctoMap 和派生点云。

设计边界：

- 定位算法通过标准话题获取地图内容，而不是自己读文件。
- 这样可以保证后续替换定位算法时，只需保持输入话题一致即可。

### 4.5 定位算法层

当前默认实现：

- `robot_bringup/scripts/location_short_time.py`

当前实现的处理流程：

1. 等待 TF 树就绪。
2. 等待 3D 地图点云 `/octomap_point_cloud_centers`。
3. 控制底盘进行短时原地旋转扫描。
4. 将多帧点云统一转换到 `odom_combined` 坐标系并拼接。
5. 对实时拼接点云与地图点云执行多初值 3D ICP 匹配。
6. 根据 `fitness` 和 `rmse` 判断结果是否有效。
7. 发布 `/initialpose`、可视化 Marker、调试点云，并持续发布 `map -> odom_combined` TF。

该层的核心职责不是“必须使用 ICP”，而是：

- 根据传感器与地图估计全局位姿。
- 将估计结果转换为系统统一可用的 ROS 接口。
- 向导航层提供稳定的 `map -> odom_combined` 关系。

当前仓库中还保留了多个定位实验脚本：

- `location.py`
- `location_new.py`
- `location_fpfh.py`
- `location_short_time.py`

从现有代码看，这些版本的主要差异集中在：

- 扫描角度策略不同
- 点云关键帧保留策略不同
- 初值搜索范围不同
- ICP 粗搜/精搜策略不同

这说明“算法层”已经具备相对独立性，系统真正依赖的不是某个脚本内部细节，而是它对外暴露的输入输出契约。

### 4.6 导航与控制层

相关组件：

- `learning_navigation/launch/move_base.launch`
- `TebLocalPlannerROS`
- `global_costmap`
- `local_costmap`

输入：

- `/map`
- `/scan`
- `odom_combined`
- `map -> odom_combined` TF

输出：

- `/cmd_vel`

职责说明：

- 全局代价地图在 `map` 坐标系下进行路径规划。
- 局部代价地图在 `odom_combined` 坐标系下进行实时避障。
- 通过 `TebLocalPlannerROS` 生成满足车辆运动学约束的控制指令。

设计边界：

- 导航层不关心全局位姿是 AMCL、ICP 还是学习模型得来的。
- 只要 `map`、`scan`、`odom_combined` 和 TF 关系正确，导航层即可稳定复用。

### 4.7 可视化与运维层

相关组件：

- `rviz`
- `/debug_merged_pcd`
- `/reloc_result_marker`
- `/save_stop_label`

职责说明：

- 显示地图、点云、定位结果和导航状态。
- 作为建图保存、定位验证和调试排障的观察入口。

设计边界：

- 可视化层不参与核心控制闭环，只负责观测和人工确认。

## 5. 算法独立设计说明

### 5.1 设计原则

为了做到算法独立，系统必须遵守“上层依赖接口，不依赖实现”的原则。具体表现为：

- 地图由独立地图服务提供。
- 传感器预处理由独立感知层提供。
- 定位算法只消费标准输入，只输出标准结果。
- 导航层只依赖位姿结果和地图，不依赖算法内部过程。

### 5.2 定位算法统一接口

建议将所有定位算法统一抽象为同一类模块，最少满足如下接口：

**输入接口**

| 类型 | 接口 | 说明 |
| --- | --- | --- |
| 点云输入 | `/d435/depth/color/points_downsampled` | 实时感知点云 |
| 地图输入 | `/octomap_point_cloud_centers` | 3D 地图点云 |
| 二维地图 | `/map` | 导航/可视化共享地图 |
| 运动参考 | `odom_combined` 与相关 TF | 提供局部连续位姿 |
| 控制接口 | `/cmd_vel` | 扫描式定位时可主动控制底盘 |

**输出接口**

| 类型 | 接口 | 说明 |
| --- | --- | --- |
| 位姿输出 | `/initialpose` | 向导航系统发布初始位姿 |
| TF 输出 | `map -> odom_combined` | 建立全局到局部坐标关系 |
| 调试输出 | `/debug_merged_pcd`、`/reloc_result_marker` | 可选调试能力 |

### 5.3 可替换算法范围

在不修改导航、地图和仿真层的前提下，定位算法层可以替换为：

- 基于 ICP 的几何匹配
- 基于粗搜+精搜的多阶段匹配
- 基于局部特征的全局配准
- 基于语义或学习模型的位姿回归
- 基于 2D/3D 混合观测的重定位方法

替换时只需保证：

- 输入话题不变或可兼容重映射
- 输出的 `/initialpose` 和 `map -> odom_combined` 语义不变
- 坐标系定义不变
- 成功/失败判定机制明确

### 5.4 建议的进一步解耦方式

如果后续继续演进，建议把当前定位脚本再拆成 4 个更清晰的子模块：

| 子模块 | 作用 |
| --- | --- |
| `scan_controller` | 控制底盘旋转、决定采样结束条件 |
| `cloud_preprocessor` | 点云裁剪、降采样、关键帧筛选 |
| `pose_solver` | 真正执行 ICP 或其他全局定位算法 |
| `pose_bridge` | 统一发布 `/initialpose`、TF 和调试结果 |

这样改造后，算法只需要替换 `pose_solver`，其余系统完全保留。

## 6. 关键接口与数据流

### 6.1 关键话题

| 话题 | 发布方 | 使用方 | 作用 |
| --- | --- | --- | --- |
| `/d435/depth/color/points` | 深度相机 | `VoxelGrid` | 原始 3D 点云 |
| `/d435/depth/color/points_downsampled` | `VoxelGrid` | `octomap_server`、定位算法、点云转激光 | 标准化 3D 感知输入 |
| `/scan` | `pointcloud_to_laserscan` | `move_base` | 局部避障输入 |
| `/map` | `map_server` 或 `octomap_server` 投影 | `move_base`、RViz | 2D 地图 |
| `/octomap_point_cloud_centers` | `octomap_server` | 定位算法 | 3D 地图点云 |
| `/initialpose` | 定位算法 | 导航系统 | 全局初始位姿 |
| `/cmd_vel` | `move_base` 或定位算法 | 底盘 | 运动控制 |
| `/save_stop_label` | 外部触发器 | `save_map.py` | 建图完成保存信号 |

### 6.2 关键 TF 关系

| TF | 来源 | 含义 |
| --- | --- | --- |
| `map -> odom_combined` | 定位算法层 | 全局定位结果 |
| `odom_combined -> base_footprint` | `robot_pose_ekf` / 底层状态估计 | 机器人局部连续位姿 |
| `base_footprint -> d435_*` | 机器人模型与 TF 树 | 传感器安装位姿 |

说明：

- 全局定位负责修正 `map -> odom_combined`。
- 局部连续运动由 `odom_combined -> base_footprint` 保证。
- 这种分工是算法独立的关键，因为它把“连续运动估计”和“全局校准”分成了两个层次。

## 7. 启动时序

### 7.1 公共启动流程

1. 读取机器人模型并发布 `robot_description`。
2. 启动 Gazebo 世界并生成机器人。
3. 启动 `joint_state_publisher` 与 `robot_state_publisher`，构建 TF 树。
4. 启动 `robot_pose_ekf`，形成 `odom_combined`。
5. 启动点云降采样和点云转激光模块。
6. 启动 `move_base`，加载全局/局部代价地图和 TEB 规划器。

### 7.2 建图模式流程

1. 启动 `octomap_server`，持续接收点云生成 3D 地图。
2. 通过投影得到 2D `map`，供导航和观察使用。
3. 人工或任务逻辑触发 `/save_stop_label`。
4. `save_map.py` 保存 2D/3D 地图并结束本轮运行。

### 7.3 重定位模式流程

1. `map_server` 读取已有 2D 地图。
2. `octomap_server_node` 读取已有 3D 地图。
3. 定位算法节点等待地图点云和 TF。
4. 执行扫描、拼接、匹配、结果校验。
5. 发布 `/initialpose` 和 `map -> odom_combined`。
6. 导航层基于全局定位结果恢复正常路径规划。

## 8. 模块职责边界总结

| 模块层 | 关心什么 | 不关心什么 |
| --- | --- | --- |
| 仿真与模型层 | 机器人模型、传感器挂载、世界环境 | 建图算法、定位算法 |
| 状态估计层 | 局部连续位姿 | 全局绝对坐标 |
| 感知预处理层 | 点云标准化、2D投影 | 地图匹配策略 |
| 地图服务层 | 地图构建、地图加载、地图保存 | 定位求解细节 |
| 定位算法层 | 全局位姿估计与结果发布 | 导航规划内部逻辑 |
| 导航控制层 | 路径规划、避障、速度输出 | 位姿由哪种算法得到 |
| 可视化层 | 观测与调试 | 控制闭环执行 |

## 9. 结论

当前 `test.launch` 已经具备较好的框架雏形，其核心优点在于：

- 建图与定位通过 `mode` 明确分离。
- 地图、感知、定位、导航之间已经形成基础解耦。
- 定位算法虽然当前默认使用 `location_short_time.py`，但系统整体并未被某一种算法绑死。

后续若要继续增强可维护性，优先方向不是重写整套启动文件，而是继续强化“定位算法层”的接口抽象。只要保持输入输出契约稳定，就可以在不影响建图、导航和仿真模块的前提下，持续迭代和替换定位算法。
