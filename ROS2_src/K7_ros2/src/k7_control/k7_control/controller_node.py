import csv
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from k7_msgs.msg import ControlReference, MotionCommand
from .plugins import implementation, catalog
from .core import finite, project, stanley, valid_scan
from .ros_utils import elapsed_clock, diagnostic, fields, parameters, permission, stamp_fresh, yaw


class Controller(Node):
    def __init__(self):
        super().__init__('controller_node')
        self.elapsed_now = elapsed_clock(self)
        self.p = parameters(self, dict(algorithm='apf_stanley', rate=20.0,
            sensor_timeout=0.4, control_point=0.25, stanley_gain=1.0,
            soft_speed=0.1, max_steer=0.8, track=0.329, wheel_limit=0.35,
            speed_gain=1.0,
            stop_distance=0.3, slow_distance=0.9, influence_distance=1.2,
            max_repulsion=8.0, apf_gain=0.4, bypass_side=1.0,
            debug=False, debug_rate=5.0, debug_fields=['cte', 'heading_error', 'solve_ms'],
            gain_file='', algo_log_path='',
            base_frame='base_link', odom_frame='odom', max_path_points=512,
            reference_timeout=0.5, max_solve_ms=80.0, no_perception_test=False,
            test_speed_limit=0.05))
        name=self.p['algorithm']
        if name=='apf_stanley' and self.p['no_perception_test']: name='stanley'
        spec=catalog()[name]
        if ('scan' in spec['inputs']) == self.p['no_perception_test']:
            raise ValueError('controller perception mode mismatch')
        self.p.update(parameters(self,{k:v['default'] for k,v in spec['parameters'].items() if k not in self.p}))
        self.algo_name = name
        self.spec_inputs = set(spec['inputs'])
        self.tracker=implementation(name)(self.p)
        self.last_step=None
        self.step_idx = 0
        self.algo_file = self.algo_writer = self.algo_fields = None
        self.reference_point=spec['reference_point']
        if not (0 < self.p['stop_distance'] < self.p['slow_distance'] <= self.p['influence_distance']
                and self.p['control_point'] > 0 and self.p['soft_speed'] > 0):
            raise ValueError('invalid controller geometry or distance limits')
        if self.p['no_perception_test'] and not (
                finite(self.p['test_speed_limit']) and 0 < self.p['test_speed_limit'] <= self.p['wheel_limit']):
            raise ValueError('test_speed_limit must be positive and within wheel_limit')
        self.path, self.ref, self.pose, self.scan = [], None, None, None
        self.token = bytes(16)
        self.auto = False
        self.odom_time = self.scan_time = -math.inf
        self.guard_time = -math.inf
        self.last_debug = 0.0
        self.pub = self.create_publisher(MotionCommand, 'control/candidate', 1)
        self.applied_pub = self.create_publisher(Vector3Stamped, 'control/applied_input', 1)
        self.debug_pub = (self.create_publisher(DiagnosticArray, 'control/debug', 1)
                          if self.p['debug'] else None)
        self.create_subscription(ControlReference, 'control/reference', self.reference_cb, 1)
        self.create_subscription(Odometry, 'odom', self.odom_cb, 1)
        if self.p['no_perception_test']:
            self.get_logger().warning('NO-PERCEPTION TEST: APF disabled; use a clear, isolated test area')
        else:
            self.create_subscription(LaserScan, 'perception/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, 'control/status', self.guard_cb, 1)
        self.create_timer(1/self.p['rate'], self.tick)

    def guard_cb(self, msg):
        if not stamp_fresh(self, msg.header.stamp, 2.5):
            return
        data = fields(msg)
        token = permission(data.get('permission', ''))
        if token != self.token:
            self.tracker.reset(); self.last_step=None
            self.path, self.ref = [], None
        self.token, self.auto = token, data.get('source') == '2'
        self.guard_time = self.elapsed_now()

    def reference_cb(self, msg):
        if (not self.auto or bytes(msg.permission_id.uuid) != self.token or
                not stamp_fresh(self, msg.header.stamp, self.p['reference_timeout']) or
                msg.path.header.frame_id != self.p['odom_frame'] or
                not 2 <= len(msg.path.poses) <= self.p['max_path_points'] or
                not finite(msg.speed_limit) or not 0 <= msg.speed_limit <= self.p['wheel_limit']):
            return
        path = [(p.pose.position.x, p.pose.position.y) for p in msg.path.poses]
        if not all(finite(*p) for p in path):
            return
        try:
            project(path, *path[0])
        except ValueError:
            return
        self.path, self.ref = path, msg

    def odom_cb(self, msg):
        q = msg.pose.pose
        pose = (q.position.x, q.position.y, yaw(q.orientation))
        if (msg.header.frame_id == self.p['odom_frame'] and finite(*pose, msg.twist.twist.linear.x,msg.twist.twist.angular.z)
                and stamp_fresh(self, msg.header.stamp, self.p['sensor_timeout'])):
            self.pose, self.measured_speed = pose, msg.twist.twist.linear.x
            self.odom_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            self.measured_yaw_rate=msg.twist.twist.angular.z
            self.odom_time = self.elapsed_now()

    def scan_cb(self, msg):
        if (msg.header.frame_id == self.p['base_frame'] and
                stamp_fresh(self, msg.header.stamp, self.p['sensor_timeout']) and
                valid_scan(msg.ranges, msg.range_min, msg.range_max)):
            self.scan, self.scan_time = msg, self.elapsed_now()

    def tick(self):
        now = self.elapsed_now()
        if (not self.auto or self.ref is None or now-self.guard_time > 2.5 or
                now-self.odom_time > self.p['sensor_timeout'] or
                (not self.p['no_perception_test'] and
                 now-self.scan_time > self.p['sensor_timeout'])):
            return
        speed = min(self.ref.speed_limit, self.p['test_speed_limit']) if self.p['no_perception_test'] else self.ref.speed_limit
        start = time.monotonic()
        try:
            if not stamp_fresh(self, self.ref.header.stamp, self.p['reference_timeout']):
                return
            if self.p['no_perception_test']:
                angles = ranges = None
            else:
                angles = [self.scan.angle_min+i*self.scan.angle_increment for i in range(len(self.scan.ranges))]
                ranges = self.scan.ranges
            if self.last_step is None or now<self.last_step:
                self.tracker.reset()
                dt=1/self.p['rate']
            else: dt=now-self.last_step
            self.last_step=now
            obs=dict(pose=self.pose,stamp=self.odom_stamp,speed=self.measured_speed,yaw_rate=self.measured_yaw_rate,angles=angles,ranges=ranges)
            if 'leader_state' in self.spec_inputs and self.ref.has_leader:
                ls = self.ref.leader_state
                obs['leader'] = dict(
                    stamp=ls.header.stamp.sec + ls.header.stamp.nanosec * 1e-9,
                    pose=(ls.x, ls.y, ls.yaw),
                    speed=ls.linear_speed,
                    yaw_rate=ls.angular_speed,
                    accel=(ls.accel_x, ls.accel_y),
                    slot=(self.ref.gap, self.ref.lateral_offset),
                    event_seq=ls.event_seq,
                    tx_reason=ls.tx_reason,
                )
            ref=dict(path=self.path,frame_id=self.p['odom_frame'],speed_limit=speed,point=self.reference_point,poses=self.ref.path.poses,speeds=self.ref.speeds)
            v,w,debug=self.tracker.step(obs,ref,dt)
            if not finite(v,w) or v<0 or v>speed+1e-6: raise ValueError('invalid controller output')
            debug['solve_ms'] = (time.monotonic()-start)*1000
            if debug['solve_ms'] > self.p['max_solve_ms']:
                raise ValueError('controller exceeded solve budget')
        except Exception as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        msg = MotionCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p['base_frame']
        msg.permission_id.uuid = list(self.token)
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)
        if 'ax_nom' in debug and 'ay_nom' in debug:
            inp = Vector3Stamped()
            inp.header.stamp = msg.header.stamp
            inp.header.frame_id = self.p['odom_frame']
            inp.vector.x = float(debug['ax_nom'])
            inp.vector.y = float(debug['ay_nom'])
            inp.vector.z = float(debug.get('triggered', 1.0))
            self.applied_pub.publish(inp)
        self.step_idx += 1
        if self.p['algo_log_path']:
            self._log_algo_step(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, v, w, debug)
        debug_period = 1.0 / max(0.5, float(self.p['debug_rate']))
        if self.debug_pub and now-self.last_debug >= debug_period:
            debug.update(v=v, w=w)
            self.debug_pub.publish(diagnostic(self, 'controller',
                {k: debug[k] for k in self.p['debug_fields'] if k in debug}))
            self.last_debug = now

    def _log_algo_step(self, stamp, v, w, debug):
        if self.algo_file is None:
            path = Path(self.p['algo_log_path'])
            path.parent.mkdir(parents=True, exist_ok=True)
            self.algo_file = path.open('w', newline='', encoding='utf-8')
            self.algo_fields = sorted(k for k, val in debug.items() if isinstance(val, (int, float)))
            self.algo_writer = csv.writer(self.algo_file)
            self.algo_writer.writerow(['stamp', 'step_idx', 'algo', 'v_cmd', 'w_cmd', 'v_meas', 'w_meas'] + self.algo_fields)
        row = [stamp, self.step_idx, self.algo_name, v, w, self.measured_speed, self.measured_yaw_rate]
        row.extend(debug.get(k, '') for k in self.algo_fields)
        self.algo_writer.writerow(row)
        if self.step_idx % 10 == 0:
            self.algo_file.flush()

    def destroy_node(self):
        if self.algo_file is not None:
            try:
                self.algo_file.flush()
                self.algo_file.close()
            finally:
                self.algo_file = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
