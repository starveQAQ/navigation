#!/usr/bin/env python3
"""多点巡检节点（进阶加分项）。

功能：
    按顺序导航到一串航点，到点停留 wait_at_waypoint 秒，继续下一个；
    全部走完后如果 loop_patrol=true 就从头再来，实现“巡检循环”。

它调用的是 Nav2 的标准动作接口：
    动作名：/navigate_to_pose      类型：nav2_msgs/action/NavigateToPose
也就是说，真正干活的是 Nav2 的 BT Navigator -> Planner -> Controller 那条链路，
本节点只负责“下目标点 + 等结果 + 排班”。

参数（见 nav_bot_patrol/config/patrol_waypoints.yaml）：
    waypoint_x / waypoint_y / waypoint_yaw : 三个等长数组，描述航点
    frame_id           : 航点所在坐标系，默认 map
    loop_patrol        : 走完是否循环
    wait_at_waypoint   : 到点停留秒数
    max_retries        : 单个航点失败后重试次数
    action_name        : Nav2 动作名，默认 navigate_to_pose

运行：
    ros2 launch nav_bot_patrol patrol.launch.py
"""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')

        # ---------------- 参数 ----------------
        self.declare_parameter('waypoint_x', [0.0])
        self.declare_parameter('waypoint_y', [0.0])
        self.declare_parameter('waypoint_yaw', [0.0])
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('loop_patrol', True)
        self.declare_parameter('wait_at_waypoint', 2.0)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('action_name', 'navigate_to_pose')

        xs = self.get_parameter('waypoint_x').value
        ys = self.get_parameter('waypoint_y').value
        yaws = self.get_parameter('waypoint_yaw').value
        self.frame_id = self.get_parameter('frame_id').value
        self.loop_patrol = self.get_parameter('loop_patrol').value
        self.wait_at_waypoint = self.get_parameter('wait_at_waypoint').value
        self.max_retries = self.get_parameter('max_retries').value
        action_name = self.get_parameter('action_name').value

        # 三个数组要等长，不等长就按最短的截断（并给出警告，便于排错）
        n = min(len(xs), len(ys), len(yaws))
        if not (len(xs) == len(ys) == len(yaws)):
            self.get_logger().warn(
                f'航点数组长度不一致 (x={len(xs)}, y={len(ys)}, yaw={len(yaws)})，'
                f'按前 {n} 个执行')
        self.waypoints = [(xs[i], ys[i], yaws[i]) for i in range(n)]
        if not self.waypoints:
            raise RuntimeError('没有配置任何航点，请检查 waypoint_x/waypoint_y')

        self.action_client = ActionClient(self, NavigateToPose, action_name)
        self.get_logger().info(
            f'巡检节点启动：共 {len(self.waypoints)} 个航点，'
            f'loop={self.loop_patrol}, 动作={action_name}')

    # ------------------------------------------------------------------
    def build_goal(self, index):
        """把第 index 个航点打包成 NavigateToPose.Goal。"""
        x, y, yaw = self.waypoints[index]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        # 只绕 z 轴转，用四元数表示 yaw
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def feedback_callback(self, msg):
        fb = msg.feedback
        # distance_remaining 只有部分 controller 会填，取不到就打印当前位置
        dist = getattr(fb, 'distance_remaining', float('nan'))
        if dist == dist:  # 不是 NaN
            self.get_logger().debug(f'距目标还剩 {dist:.2f} m')

    def navigate_to(self, index):
        """阻塞式导航到第 index 个航点，返回是否成功。"""
        x, y, yaw = self.waypoints[index]
        self.get_logger().info(
            f'>>> 前往航点 #{index + 1}/{len(self.waypoints)}: '
            f'({x:.2f}, {y:.2f}, yaw={yaw:.2f})')

        for attempt in range(self.max_retries + 1):
            send_future = self.action_client.send_goal_async(
                self.build_goal(index), feedback_callback=self.feedback_callback)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()

            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().warn(
                    f'航点 #{index + 1} 被拒绝（第 {attempt + 1} 次尝试），稍后重试')
                time.sleep(2.0)
                continue

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            status = result_future.result().status

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'<<< 到达航点 #{index + 1}')
                return True

            self.get_logger().warn(
                f'航点 #{index + 1} 失败，status={status}（第 {attempt + 1} 次尝试）')
            time.sleep(1.0)

        self.get_logger().error(f'航点 #{index + 1} 重试 {self.max_retries} 次仍失败，跳过')
        return False

    # ------------------------------------------------------------------
    def run(self):
        self.get_logger().info('等待 Nav2 的 /navigate_to_pose 动作服务器...')
        if not self.action_client.wait_for_server(timeout_sec=60.0):
            self.get_logger().error(
                '60 秒内没找到 Nav2 动作服务器。请先确认导航已启动：\n'
                '  ros2 launch nav_bot_bringup bringup.launch.py\n'
                '  ros2 action list | grep navigate')
            return

        round_index = 0
        while rclpy.ok():
            round_index += 1
            self.get_logger().info(f'========== 第 {round_index} 轮巡检开始 ==========')
            for i in range(len(self.waypoints)):
                if not rclpy.ok():
                    break
                self.navigate_to(i)
                if self.wait_at_waypoint > 0:
                    self.get_logger().info(
                        f'在航点 #{i + 1} 停留 {self.wait_at_waypoint:.1f} 秒')
                    time.sleep(self.wait_at_waypoint)

            if not self.loop_patrol:
                self.get_logger().info('巡检完成（未开启循环），退出')
                break
            self.get_logger().info('本轮巡检完成，1 秒后开始下一轮')
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().info('收到 Ctrl+C，退出巡检')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
