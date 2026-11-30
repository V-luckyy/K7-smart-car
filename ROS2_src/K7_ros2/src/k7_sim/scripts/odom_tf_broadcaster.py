#!/usr/bin/env python3
"""把 /odom 转成 TF 广播：odom → base_footprint。

为什么需要这个节点，而不是直接用 gz DiffDrive 的 <tf_topic>：
  DiffDrive 的 <tf_topic> 发的是 gz.msgs.Pose_V，经 ros_gz_bridge 转成
  tf2_msgs/TFMessage 后 parent frame 会丢失，表现为
      Invalid frame ID "odom" passed to canTransform argument target_frame
      - frame does not exist
  这里直接订阅 /odom 自己算，parent/child 都取自消息本身
  （odom.header.frame_id / odom.child_frame_id），不依赖桥接的类型转换。

TF 只负责 odom → base_footprint 这一段；base_footprint → base_link 及其余部件
由 robot_state_publisher 按 URDF 发布。
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):

    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.odom_topic = self.declare_parameter('odom_topic', 'odom').value
        # 兜底值：万一 odom 消息里 child_frame_id 是空的
        self.fallback_child = self.declare_parameter('child_frame', 'base_footprint').value
        self.broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            Odometry, self.odom_topic, self.on_odom, 10)
        self.logged = False

    def on_odom(self, msg: Odometry):
        parent = msg.header.frame_id or 'odom'
        child = msg.child_frame_id or self.fallback_child

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(t)

        if not self.logged:
            self.logged = True
            self.get_logger().info(f'TF 广播已启动：{parent} -> {child}')


def main():
    rclpy.init()
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
