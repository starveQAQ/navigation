#!/usr/bin/env python3
"""动态障碍物驱动节点（进阶加分项：动态避障演示）。

原理：
    Gazebo 世界里的 dynamic_obstacle 是一个普通刚体模型（不是 static），
    gazebo_ros_state 插件在 /gazebo/set_entity_state 服务上提供“直接改写模型位姿”的能力。
    本节点按固定频率把障碍物沿一条线段来回搬运，于是：
        激光雷达看到障碍物在动 -> 局部代价地图把它标成障碍 -> DWB 局部规划器避让/停车 ->
        障碍物离开后障碍层把旧位置清除 -> 车继续走
    这就是“动态避障”的完整链路。

为什么不用 cmd_vel 推它？
    Gazebo 里给障碍物加差速插件要处理关节、摩擦、打滑，还容易被车顶飞；
    用 set_entity_state 直接改位姿最稳、最可控，也方便在报告里解释。

参数：
    entity_name    : 被搬运的模型名，默认 dynamic_obstacle
    axis           : 移动轴，'x' 或 'y'
    start / end    : 在该轴上的往返区间（米）
    fixed_value    : 另一水平轴上的固定坐标（米）
    z              : 模型中心高度（米）
    speed          : 移动速度（米/秒）
    publish_rate   : 更新频率（Hz），建议 20
    enabled        : 初始是否运动

调试用服务：
    ros2 service call /dynamic_obstacle/set_enabled std_srvs/srv/SetBool "{data: false}"
    ros2 service call /dynamic_obstacle/set_enabled std_srvs/srv/SetBool "{data: true}"

运行：
    ros2 launch nav_bot_patrol dynamic_obstacle.launch.py
"""

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from std_srvs.srv import SetBool


class DynamicObstacleDriver(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_driver')

        self.declare_parameter('entity_name', 'dynamic_obstacle')
        self.declare_parameter('axis', 'x')
        self.declare_parameter('start', 2.6)
        self.declare_parameter('end', 5.2)
        self.declare_parameter('fixed_value', -3.0)
        self.declare_parameter('z', 0.3)
        self.declare_parameter('speed', 0.35)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('enabled', True)

        self.entity_name = self.get_parameter('entity_name').value
        self.axis = self.get_parameter('axis').value.lower()
        self.start = float(self.get_parameter('start').value)
        self.end = float(self.get_parameter('end').value)
        self.fixed_value = float(self.get_parameter('fixed_value').value)
        self.z = float(self.get_parameter('z').value)
        self.speed = float(self.get_parameter('speed').value)
        rate = float(self.get_parameter('publish_rate').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        if self.axis not in ('x', 'y'):
            self.get_logger().warn(f"axis='{self.axis}' 不合法，改用 'x'")
            self.axis = 'x'
        if self.end < self.start:
            self.start, self.end = self.end, self.start

        # 当前位置与方向：+1 表示朝 end 走，-1 表示朝 start 走
        self.position = self.start
        self.direction = 1.0
        self.last_time = self.get_clock().now()

        # 调用 Gazebo 服务改位姿
        self.client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        # 开/关运动的调试服务
        self.create_service(SetBool, '~/set_enabled', self.handle_set_enabled)

        self.timer = self.create_timer(1.0 / max(rate, 1.0), self.tick)
        self.get_logger().info(
            f"动态障碍物 [{self.entity_name}] 沿 {self.axis} 轴 "
            f"[{self.start:.2f}, {self.end:.2f}] 往返，速度 {self.speed:.2f} m/s，"
            f"另一轴固定 {self.fixed_value:.2f}")

    # ------------------------------------------------------------------
    def handle_set_enabled(self, request, response):
        self.enabled = request.data
        response.success = True
        response.message = f'动态障碍物运动已{"开启" if self.enabled else "暂停"}'
        self.get_logger().info(response.message)
        return response

    def compute_pose(self, dt):
        """沿设定轴做匀速往返运动，返回 (x, y)。"""
        self.position += self.direction * self.speed * dt
        if self.position >= self.end:
            self.position = self.end
            self.direction = -1.0
        elif self.position <= self.start:
            self.position = self.start
            self.direction = 1.0

        if self.axis == 'x':
            return self.position, self.fixed_value
        return self.fixed_value, self.position

    def tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0.0 or dt > 1.0:      # 仿真刚开始/暂停恢复时的时间跳变
            return
        if not self.enabled:
            return
        if not self.client.service_is_ready():
            return

        x, y = self.compute_pose(dt)

        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = self.entity_name
        request.state.pose.position.x = x
        request.state.pose.position.y = y
        request.state.pose.position.z = self.z
        request.state.pose.orientation.w = 1.0
        request.state.reference_frame = 'world'
        # 不等结果：20Hz 的调用直接用异步，避免回调里阻塞定时器
        self.client.call_async(request)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到 Ctrl+C，停止动态障碍物')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
