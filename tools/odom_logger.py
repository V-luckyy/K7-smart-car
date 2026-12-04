"""Record odometry at acquisition time and the first active leader reference."""
import sys
from pathlib import Path

try:
    from k7_experiment.odom_csv import OdomCSV, write_reference
except ModuleNotFoundError:  # SSH runner also works with pre-existing board installs.
    from odom_csv import OdomCSV, write_reference

import rclpy
from k7_msgs.msg import ControlReference
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Logger(Node):
    def __init__(self, car):
        super().__init__('odom_logger')
        self.csv = OdomCSV(Path('/tmp') / f'odom_{car}.csv')
        self.create_subscription(Odometry, f'/{car}/odom', self.csv.record, 10)
        if car == 'car1':
            self.ref = self.create_subscription(ControlReference, '/car1/control/reference', self.reference, 1)

    def reference(self, msg):
        if msg.speed_limit > 0:
            write_reference(Path('/tmp/reference_car1.csv'), msg)
            self.destroy_subscription(self.ref)


if __name__ == '__main__':
    rclpy.init()
    node = Logger(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.csv.file.close()
        node.destroy_node()
        rclpy.try_shutdown()
