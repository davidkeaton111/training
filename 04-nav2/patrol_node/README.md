# 自动巡逻节点运行说明（选做）

## 依赖
- ROS 2（Jazzy / Humble）及 `nav2_bringup` 仿真环境
- Python 3 及 ROS 2 Python 包：`rclpy`、`geometry_msgs`、`nav2_msgs`、`action_msgs`、`PyYAML`（`yaml`）

## 构建命令
本节点基于 `rclpy` 原生 Python Action 客户端编写，无需额外 `colcon build` 编译，赋予可执行权限后可直接运行。

## 启动命令
1. **终端 1：启动 Nav2 仿真环境**
   ```bash
   export TURTLEBOT3_MODEL=waffle
   ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
   ```
   启动后在 RViz 中使用 `2D Pose Estimate` 初始化机器人位姿，确保 Nav2 处于 `active` 状态。

2. **终端 2：启动自动巡逻节点**
   ```bash
   python3 ~/training/04-nav2/patrol_node/patrol_node.py --config ~/training/04-nav2/config/patrol_waypoints.yaml
   ```

## 点位配置与使用方法
- 巡逻点位与顺序全部保存在 `config/patrol_waypoints.yaml` 中，修改巡逻顺序、增减点位（如增加 `D` 点）或设置不可达测试点时，**无需修改 `patrol_node.py` 源码**，直接编辑该 YAML 文件后重新运行即可。
- 节点内部已显式设置 `use_sim_time=True`，并通过 `/navigate_to_pose` Action 的 `get_result_async()` 阻塞等待真实执行结果（`SUCCEEDED` / `ABORTED` / `CANCELED`），不会将“目标已发送”误判为“已到达”。

## 失败处理策略
- **策略选择（不无限重试 + 跳过或终止 + 如实汇总）**：当目标点位于封闭外墙外侧等明显不可达区域时，Nav2 规划器会返回 `ABORTED` 状态。本节点检测到非 `SUCCEEDED` 状态后，**不会进行死循环无限重试，也不会隐藏失败**，而是立即打印该点位失败原因，按配置（`skip` 跳过继续或 `stop` 立即终止）处理，并在最终汇总中明确列出失败点位、提示“未全部巡逻成功”。
- **选择理由**：在实际机器人巡逻任务中，个别点位可能因临时封锁或配置错误而不可达；单次确认失败后跳过或终止既能避免机器人卡死在死循环中消耗算力与电量，又能向监控终端准确上报异常点位。
