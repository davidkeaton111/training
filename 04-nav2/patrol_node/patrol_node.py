#!/usr/bin/env python3
import argparse, math, os, sys, yaml, rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose

STATUS_MAP = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED (成功到达)",
    GoalStatus.STATUS_CANCELED: "CANCELED (任务取消)",
    GoalStatus.STATUS_ABORTED: "ABORTED (导航失败/目标不可达)",
}

class PatrolNode(Node):
    def __init__(self, cfg_path):
        super().__init__("patrol_node", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.cfg_path = os.path.abspath(os.path.expanduser(cfg_path))
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def run(self):
        with open(self.cfg_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        waypoints = cfg.get("waypoints", [])
        on_failure = cfg.get("on_failure", "skip")
        print(f"\n=== 加载配置: {self.cfg_path} | 失败策略: {on_failure} ===")
        for i, w in enumerate(waypoints, 1):
            print(f"  {i}. [{w['name']}] (x={w['x']}, y={w['y']}, yaw={w.get('yaw', 0.0)})")
        if not self.client.wait_for_server(timeout_sec=15.0):
            print("❌ 连接 /navigate_to_pose 超时，请确认 Nav2 已激活！")
            return 1
        ok_list, fail_list = [], []
        for idx, w in enumerate(waypoints, 1):
            name = w["name"]
            print(f"\n[{idx}/{len(waypoints)}] 发送目标 [{name}] -> ({w['x']}, {w['y']})")
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(w["x"])
            goal.pose.pose.position.y = float(w["y"])
            yaw = float(w.get("yaw", 0.0))
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
            send_fut = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut)
            gh = send_fut.result()
            if not gh or not gh.accepted:
                print(f"❌ 结果 [{name}]: REJECTED (目标被拒绝)")
                fail_list.append(name)
                if on_failure == "stop": break
                continue
            print(f"⏳ 目标 [{name}] 已接收，等待到达结果...")
            res_fut = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut)
            res = res_fut.result()
            st = res.status if res else GoalStatus.STATUS_ABORTED
            desc = STATUS_MAP.get(st, f"FAILED({st})")
            if st == GoalStatus.STATUS_SUCCEEDED:
                print(f"✅ 结果 [{name}]: {desc}")
                ok_list.append(name)
            else:
                print(f"❌ 结果 [{name}]: {desc}")
                fail_list.append(name)
                if on_failure == "stop":
                    print("⚠️ 策略为 stop，不隐藏失败，终止剩余巡逻。")
                    break
                print("⚠️ 策略为 skip，不无限重试，跳过该点继续后续点位。")
        print("\n================ 巡逻结果汇总 ================")
        print(f"成功 ({len(ok_list)}/{len(waypoints)}): {ok_list}")
        print(f"失败 ({len(fail_list)}/{len(waypoints)}): {fail_list}")
        print("🎉 全部巡逻成功！" if not fail_list else "⚠️ 存在失败点位，巡逻未全部成功！")
        print("==============================================\n")
        return 0 if not fail_list else 2

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--config", default=os.path.expanduser("~/training/04-nav2/config/patrol_waypoints.yaml"))
    args, _ = p.parse_known_args()
    rclpy.init(args=sys.argv)
    node = PatrolNode(args.config)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)

if __name__ == "__main__":
    main()
