# 04-nav2 机器人自主导航与 Nav2 入门实验报告

- **姓名**：袁煜祥
- **学号**：26307235
- **完成的作业项**：
  - `6.1 必做部分`（80 分）：A. 跑通导航与动态避障观察、B. Costmap 膨胀半径对照实验（`0.35` vs `0.85`）、C. 关键节点与接口状态验证、D. 故障排查与 RM 实车仓库（`pb2025_sentry_nav`）初探
  - `6.2 选做部分`（20 分）：基于 `rclpy` Action 客户端的自动多点巡逻节点（`patrol_node/patrol_node.py`、`config/patrol_waypoints.yaml`、`patrol_node/README.md` 及三场景验收录屏）

---

## 6.1 必做部分

### A. 跑通导航与动态避障观察

#### 1. 基础导航
![基础导航](./images/a1.png)

**原理解释**：
启动仿真后需要先点击 `2D Pose Estimate`，是因为定位模块（AMCL）刚启动时,并不知道机器人在静态地图中的初始位置与朝向。通过手动给出大致初始位姿，AMCL 才能let激光雷达扫描数据与地图特征进行匹配收敛，正确发布 `map -> odom` 的坐标变换，后续全局路径规划才能确定起点。

#### 2. 动态故障
![动态避障](./images/a2.png)

**现象与原理解释**：
放入动态障碍物后，激光雷达实时扫描到新增物体，**Local Costmap** 立刻在机器人前方生成高代价值与膨胀区域；同时该障碍物信息也会更新至 **Global Costmap**。随后局部控制器（Controller）立即减速并控制机器人向侧方绕开障碍物，规划器（Planner）也随之重新计算了一条绕过新增障碍物前往原目标点的无碰撞全局路径，机器人最终沿新轨迹顺利避障通行。

## B. Costmap 膨胀半径对照实验

### 0.35 m
![膨胀半径 0.35m](./images/b_035.png)

### 0.85 m
![膨胀半径 0.85m](./images/b_085.png)

### 对照现象与解释
1. **现象对比**：
   - 当 `inflation_radius = 0.35` 时，障碍物（柱子）周围的彩色高代价膨胀区较窄，相邻柱子之间仍保留明显的低代价通道，全局规划器（Planner）生成的路径可以直接穿过柱子之间的缝隙到达目标点。
   - 当 `inflation_radius = 0.85` 时，障碍物周围的高代价膨胀区域显著扩大并相互重叠，柱子之间的窄缝被高代价值完全覆盖，全局路径无法再从柱间穿过，被迫向外侧绕行更远的安全路线（若目标点距离障碍物过近，甚至会直接规划失败）。
2. **原理解释**：
   - `inflation_radius` 决定了代价地图（Costmap）中障碍物代价值向外衰减扩散的半径范围。增大膨胀半径会使机器人与障碍物之间保持更大的安全裕度、降低碰撞风险，但同时会压缩狭窄通道的可通行空间，导致路径变长甚至在狭窄环境中无法找到可行路径；减小膨胀半径则能提高狭窄通道的通过率，但机器人贴近障碍物行驶的碰撞风险随之增加。

## C. 关键节点与接口状态验证

### 接口与 Lifecycle 状态截图
![关键节点与接口状态](./images/c_status.png)

### 问题简答
1. **BT Navigator 如何传递路径给 Controller，`/plan` 起什么作用？**
   - **BT Navigator** 是通过 **Action**（调用 `/follow_path` Action，消息类型为 `nav2_msgs/action/FollowPath`）把规划好的路径发给 Controller 执行的，而不是靠 `/plan` 话题。
   - `/plan` 话题主要由 Planner Server 用来对外**发布当前全局路径供可视化调试（如在 RViz 中显示路径线）或外部节点监控**，不承担控制指令传输的职责。
2. **为什么 `ros2 node list` 能看到节点，还要确认 Lifecycle 状态为 `active`？**
   - Nav2 的核心服务器均采用 ROS2 托管生命周期（Lifecycle Node）设计。节点进程启动后在 `ros2 node list` 中即可见，但刚启动时可能处于 `unconfigured` 或 `inactive` 状态——此时节点虽在运行，却不会订阅传感器话题、也不会响应导航 Action 请求或输出控制指令；只有切换到 `active` 状态，节点才真正进入工作状态并对外提供服务。

## D. 故障排查与 RM 实车仓库初探

### 1. 故障排查思路（选择场景一：已发送目标，但 RViz 中始终不出现全局路径）

按**“节点状态 → 坐标定位 → 代价地图与目标合法性 → 话题通信”**的顺序逐层排查：

1. **检查导航核心节点与 Lifecycle 状态**
   - **排查内容**：确认 `/bt_navigator` 和 `/planner_server` 已正常启动并处于 `active` 工作状态（若停留在 `inactive`，规划器不会响应任何规划请求）。
   - **ROS2 命令**：
     ```bash
     ros2 node list
     ros2 lifecycle get /planner_server
     ros2 lifecycle get /bt_navigator
     ```
2. **检查 TF 坐标树与初始位姿（AMCL 定位）**
   - **排查内容**：全局规划需要知道机器人在 `map` 坐标系下的当前起点。若未用 `2D Pose Estimate` 初始化位姿，导致 `map -> odom` 变换缺失，Planner 无法确定起点。
   - **ROS2 命令 / RViz 观察项**：
     - 命令：`ros2 run tf2_ros tf2_echo map base_link`（检查能否正常输出坐标变换）。
     - RViz 观察项：查看左侧 Displays 面板中 `Global Status`、`TF` 和 `RobotModel` 是否为绿色 `OK`，以及红色 `LaserScan` 点云是否与黑白地图墙体基本重合。
3. **检查 Global Costmap 与目标点合法性**
   - **排查内容**：若目标点刚好落在墙体、障碍物内部，或被过大的 `inflation_radius` 膨胀区完全包裹，规划器会直接判定无解并放弃生成路径。
   - **RViz 观察项**：勾选显示 `Global Costmap`，观察发送的 `Nav2 Goal` 箭头位置是否落在可通行的白色/低代价区域，而非黑色障碍物或紫红色高代价死区内。
4. **验证规划 Action 与 `/plan` 话题输出**
   - **排查内容**：确认目标指令已送达 Nav2 且规划器确实在发布路径消息。
   - **ROS2 命令**：
     ```bash
     ros2 action list -t
     ros2 topic echo /plan --once
     ```

### 2. RM 实车仓库（`pb2025_sentry_nav`）配置分析

- **Nav2 参数配置文件路径**：
  - 实车配置：`pb2025_nav_bringup/config/reality/nav2_params.yaml`
  - 仿真配置：`pb2025_nav_bringup/config/simulation/nav2_params.yaml`
- **配置的 Planner 插件名**：
  - `GridBased.plugin`: `nav2_theta_star_planner/ThetaStarPlanner`
- **配置的 Controller 插件名**：
  - `FollowPath.plugin`: `pb_omni_pid_pursuit_controller::OmniPidPursuitController`
- **与本课默认配置的对比差异**：
  1. **全局规划器（Planner）不同**：本课默认使用 `nav2_navfn_planner/NavfnPlanner`（基于栅格的 Dijkstra/A* 算法，路径容易出现折线拐角）；而 `pb2025_sentry_nav` 采用 `ThetaStarPlanner`（任意角度路径规划算法），能够跨栅格直接拉出更平滑、接近直线的全局路径，减少哨兵高速移动时的多余转向。
  2. **局部控制器（Controller）不同**：本课默认使用 `dwb_core::DWBLocalPlanner`（主要面向差速底盘的动态窗口法）；而哨兵采用全向移动底盘，因此仓库使用了自研的 `pb_omni_pid_pursuit_controller::OmniPidPursuitController`（全向轮 PID 路径跟踪控制器），支持全向平移与独立航向控制。
  3. **代价地图与恢复行为定制**：除默认层外，该仓库还在 Costmap 中加入了 `pb_nav2_costmap_2d::IntensityVoxelLayer`（基于激光反射强度的体素障碍物层），并在 Behavior 中加入了 `pb_nav2_behaviors/BackUpFreeSpace`（向空闲区域后退脱困），以适应 RoboMaster 赛场的复杂动态对抗环境。

### 2. RM 实车仓库（`pb2025_sentry_nav`）配置分析

- **Nav2 参数配置文件路径**：
  - 实车配置：`pb2025_nav_bringup/config/reality/nav2_params.yaml`
  - 仿真配置：`pb2025_nav_bringup/config/simulation/nav2_params.yaml`
- **配置的 Planner 插件名**：
  - `GridBased.plugin`: `nav2_theta_star_planner/ThetaStarPlanner`
- **配置的 Controller 插件名**：
  - `FollowPath.plugin`: `pb_omni_pid_pursuit_controller::OmniPidPursuitController`
- **与本课默认配置的对比差异**：
  1. **全局规划器（Planner）不同**：本课默认使用 `nav2_navfn_planner/NavfnPlanner`（基于栅格的 Dijkstra/A* 算法，路径容易出现折线拐角）；而 `pb2025_sentry_nav` 采用 `ThetaStarPlanner`（任意角度路径规划算法），能够跨栅格直接拉出更平滑、接近直线的全局路径，减少哨兵高速移动时的多余转向。
  2. **局部控制器（Controller）不同**：本课默认使用 `dwb_core::DWBLocalPlanner`（主要面向差速底盘的动态窗口法）；而哨兵采用全向移动底盘，因此仓库使用了自研的 `pb_omni_pid_pursuit_controller::OmniPidPursuitController`（全向轮 PID 路径跟踪控制器），支持全向平移与独立航向控制。
  3. **代价地图与恢复行为定制**：除默认层外，该仓库还在 Costmap 中加入了 `pb_nav2_costmap_2d::IntensityVoxelLayer`（基于激光反射强度的体素障碍物层），并在 Behavior 中加入了 `pb_nav2_behaviors/BackUpFreeSpace`（向空闲区域后退脱困），以适应 RoboMaster 赛场的复杂动态对抗环境。


## 6.2 选做部分：自动巡逻节点

### 1. 代码与配置说明
- **节点源码**：[`patrol_node/patrol_node.py`](./patrol_node/patrol_node.py)（基于 `rclpy` 调用 `/navigate_to_pose` Action，显式设置 `use_sim_time=True`，通过 `get_result_async()` 阻塞等待真实执行状态 `SUCCEEDED` / `ABORTED` / `CANCELED`）
- **点位配置**：[`config/patrol_waypoints.yaml`](./config/patrol_waypoints.yaml)（支持无需修改源码直接调整巡逻顺序、增减点位及切换 `skip` / `stop` 失败处理策略）
- **运行说明**：[`patrol_node/README.md`](./patrol_node/README.md)

### 2. 失败处理策略简述
当目标点位于封闭外墙外侧等明显不可达区域时，Nav2 规划器返回 `ABORTED`。节点检测到非 `SUCCEEDED` 状态后**不进行死循环无限重试，也不隐藏失败**，而是立即打印失败原因并按配置策略（默认 `skip` 跳过继续执行剩余点位，或 `stop` 立即终止）处理，最后在终端汇总中如实列出成功与失败点位。

### 3. 三个验收场景演示录屏（GitHub Releases 直链）
- **Release 汇总页**：https://github.com/davidkeaton111/training/releases/tag/nav2-demo
- **场景一：正常巡逻（按 A → B → C 顺序依次到达）**
  https://github.com/davidkeaton111/training/releases/download/nav2-demo/Screencast.from.2026-12-13.13-19-32.webm
- **场景二：修改点位配置（不改源码，调整顺序并增加 D 点：C → B → D → A）**
  https://github.com/davidkeaton111/training/releases/download/nav2-demo/Screencast.from.2026-12-13.13-21-44.webm
- **场景三：失败处理（设置外墙外侧不可达点 `X_outside_wall`，识别 `ABORTED` 并跳过）**
  https://github.com/davidkeaton111/training/releases/download/nav2-demo/Screencast.from.2026-12-13.13-22-45.webm
