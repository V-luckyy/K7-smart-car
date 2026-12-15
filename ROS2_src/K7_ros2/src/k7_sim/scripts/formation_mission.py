#!/usr/bin/env python3
"""Coordinate one live leader/follower mission in the three-car simulation."""
from collections import deque
import csv
import json
import math
from pathlib import Path
import random

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry, Path as RosPath
from std_srvs.srv import Trigger

from k7_msgs.action import FollowLeader, FollowPath
from k7_msgs.msg import ControlReference, FleetState
from k7_experiment.odom_csv import OdomCSV
from k7_control.ros_utils import elapsed_clock, yaw
from k7_tasks.formation import FormationPlan
from k7_tasks.ref_path import INITIAL_FORMATION, target_slots, route_goal, schedule


class Mission(Node):
    def __init__(self):
        super().__init__('formation_mission')
        self.elapsed_now = elapsed_clock(self)
        layout = self.declare_parameter('layout', 'column').value
        init_gap = self.declare_parameter('initial_column_spacing', 0.5).value
        self.initial_slots = {'car1': (0.0, 0.0), 'car2': (init_gap, 0.0), 'car3': (2.0 * init_gap, 0.0)}
        dimensions = {k:self.declare_parameter(k,v).value for k,v in
                      [('column_spacing',.5),('triangle_gap',.9),('triangle_half_width',.5),('ring_radius',.6)]}
        self.slots = target_slots(layout, **dimensions)
        self.radius = self.declare_parameter('circle_radius',2.).value
        self.route_file=self.declare_parameter('route_file','').value
        self.shape = self.declare_parameter('shape', 'spiral').value
        self.cruise = self.declare_parameter('cruise_speed', 0.10).value
        limits = self.declare_parameter('car_limits', [.30]*3).value
        self.limits = dict(zip(INITIAL_FORMATION, limits))
        self.planning = {key: self.declare_parameter(key, default).value for key, default in
                         [('wheel_limit', .35), ('track', .329), ('yaw_limit', 1.2),
                          ('lateral_accel', .30), ('plan_accel', .25), ('plan_brake', .25)]}
        self.delay = self.declare_parameter('link_delay_ms', 0.0).value
        seed = self.declare_parameter('seed', -1).value
        self.rng = random.Random(seed)
        self.leader_topic = '/car1/fleet/state'
        self.jitter = self.declare_parameter('link_jitter_ms',0.).value
        self.loss = self.declare_parameter('loss_pct',0.).value
        self.noise = self.declare_parameter('xy_noise_std_m',.0005 if seed >= 0 else 0.).value
        if any((self.delay,self.jitter,self.loss,self.noise)):
            self.link = self.create_publisher(FleetState, '/sim/leader_state', 1)
            self.queue = deque()
            self.create_subscription(FleetState, self.leader_topic, self.receive_packet, 10)
            self.create_timer(0.005, self.deliver_packets)
            self.leader_topic = '/sim/leader_state'
        directory = self.declare_parameter('csv_dir', '').value
        self.directory = Path(directory).expanduser() if directory else None
        self.truth_file = None
        truth_topic = self.declare_parameter('truth_topic', '').value
        if truth_topic and not self.directory:
            raise ValueError('truth_topic requires csv_dir')
        self.logs = {}
        dynamics = json.loads(self.declare_parameter('dynamics', '{}').value)
        rear_limit = self.declare_parameter('car3_start_limit', True).value
        if self.directory:
            self.directory.mkdir(parents=True, exist_ok=True)
            # Exclusive creation keeps separate runs from mixing timestamps.
            self.meta = dict(layout=layout, shape=self.shape, cruise_speed=self.cruise, target_policy="fixed_leader_offset", car_limits=self.limits, car3_start_limit=rear_limit, **self.planning,
                             initial_slots=self.initial_slots, slots=self.slots, circle_radius=self.radius, link_jitter_ms=self.jitter, loss_pct=self.loss, link_delay_ms=self.delay, seed=seed, dynamics=dynamics, xy_noise_std_m=self.noise)
            with (self.directory/'mission.json').open('x') as f:
                json.dump(self.meta, f, indent=2)
            if truth_topic:
                # Harmonic Python bindings are needed only for this optional measurement.
                from gz.transport13 import Node as GzNode
                from gz.msgs10.pose_v_pb2 import Pose_V
                self.transport = GzNode()
                self.truth_topic = truth_topic
                self.truth_file = (self.directory/'world.csv').open('x', newline='', buffering=1)
                self.truth = csv.writer(self.truth_file)
                self.truth.writerow(['stamp'] + [axis+car[3:] for car in self.slots for axis in ('x', 'y', 'yaw', 'roll')])
                self.truth_time = -1.0
                if not self.transport.subscribe(Pose_V, truth_topic, self.record_world):
                    raise RuntimeError(f'cannot subscribe to Gazebo topic {truth_topic}')
        self.wait_for_start = self.declare_parameter('wait_for_start', False).value
        self.released = False
        self.action_clients = {}
        self.stops = {}
        self.ready_topics = set()
        self.release = self.create_publisher(TimeMsg, '/sim/fleet_start', 1)
        self.departures = {}
        self.epoch_ns = None
        self.results = {}
        self.requested = set()
        for car in self.slots:
            leader = car == 'car1'
            action, name = (FollowPath, 'follow_path') if leader else (FollowLeader, 'follow_leader')
            self.action_clients[car] = ActionClient(self, action, f'/{car}/task/{name}')
            self.stops[car] = self.create_client(Trigger, f'/{car}/task/stop')
            if self.directory:
                self.logs[car] = OdomCSV(self.directory/f'odom_{car}.csv')
            self.watch(Odometry, f'/{car}/odom', self.logs[car].record if self.directory else None)
            self.watch(DiagnosticArray, f'/{car}/control/status')
            self.watch(ControlReference, f'/{car}/control/reference')
        self.watch(FleetState, '/car1/fleet/state')

    def record_world(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if stamp < self.truth_time + .048:
            return
        poses = {p.name: p for p in msg.pose if p.name in self.slots}
        if len(poses) == len(self.slots):
            self.truth_time = stamp
            row = [stamp]
            for car in self.slots:
                p, q = poses[car].position, poses[car].orientation
                roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y))
                row.extend((p.x, p.y, yaw(q), roll))
            self.truth.writerow(row)

    def receive_packet(self, msg):
        if self.loss and self.rng.random()*100 < self.loss:
            return
        if self.noise:
            msg.x += self.rng.gauss(0, self.noise)
            msg.y += self.rng.gauss(0, self.noise)
        delay = max(0., self.delay + self.rng.uniform(-self.jitter,self.jitter)) if self.jitter else self.delay
        # Preserve send order. Timestamps remain those of the original leader state.
        self.queue.append((self.get_clock().now().nanoseconds + int(delay * 1e6), msg))

    def deliver_packets(self):
        now = self.get_clock().now().nanoseconds
        while self.queue and self.queue[0][0] <= now:
            self.link.publish(self.queue.popleft()[1])

    def watch(self, msg_type, topic, record=None):
        def receive(msg):
            if isinstance(msg,Odometry) and self.epoch_ns is not None:
                ns = Time.from_msg(msg.header.stamp).nanoseconds
                if abs(msg.twist.twist.linear.x) >= min(.005,self.cruise*.1):
                    self.departures.setdefault(topic.split('/')[1], ns)
            if record:
                record(msg)
            self.ready_topics.add(topic)
        self.create_subscription(msg_type, topic, receive, 10)

    def wait(self, condition, description, timeout):
        deadline = self.elapsed_now() + timeout
        while rclpy.ok():
            for car, result in self.results.items():
                if car != 'car1' and result.done():
                    raise RuntimeError(f'{car} stopped following: {result.result().result.reason}')
            if condition():
                return
            if self.elapsed_now() >= deadline:
                raise RuntimeError(f'timed out waiting for {description}')
            rclpy.spin_once(self, timeout_sec=0.1)
        raise KeyboardInterrupt

    def send(self, car, goal):
        self.requested.add(car)
        pending = self.action_clients[car].send_goal_async(goal)
        self.wait(pending.done, f'{car} goal acceptance', 10)
        handle = pending.result()
        if not handle.accepted:
            self.requested.remove(car)
            raise RuntimeError(f'{car} rejected its goal')
        self.results[car] = handle.get_result_async()

    def run(self):
        inputs = {f'/{car}/{topic}' for car in self.slots for topic in ('odom', 'control/status')}
        inputs.add('/car1/fleet/state')
        self.wait(lambda: inputs <= self.ready_topics and
                  all(c.server_is_ready() for c in self.action_clients.values()) and
                  all(c.service_is_ready() for c in self.stops.values()),
                  'three cars and leader odometry', 90)
        if self.wait_for_start:
            def release(_request, response):
                self.released = True
                response.success, response.message = True, 'accepted'
                return response
            gate = self.create_service(Trigger, '/sim/start_mission', release)
            while rclpy.ok() and not self.released:
                rclpy.spin_once(self, timeout_sec=0.2)
            self.destroy_service(gate)
        points=json.loads(Path(self.route_file).read_text()) if self.route_file else None
        goal=route_goal('car1',self.shape,self.cruise,self.radius,points)
        poses=goal.path.poses
        epoch=self.get_clock().now().nanoseconds+4_000_000_000
        plan=schedule(goal,epoch,self.slots,self.limits,self.planning['wheel_limit'],self.planning['track'],
                      self.planning['lateral_accel'],self.planning['plan_accel'],self.planning['plan_brake'],
                      self.planning['yaw_limit'],2.*self.initial_slots['car3'][0] if self.slots!=self.initial_slots else 0.)
        if self.directory:
            with (self.directory/'reference_car1.csv').open('x', newline='') as f:
                w = csv.writer(f)
                w.writerow(['start_stamp','t','s','x','y','yaw','speed'])
                w.writerows((epoch*1e-9, t, s, *xy, h, v) for t,s,xy,h,v in
                            zip(plan.times, plan.arc, plan.points, plan.yaws, plan.speeds))
        # All three controllers stage zero-speed references before one release on /clock.
        route = RosPath(poses=poses)
        route.header.frame_id = 'fleet'
        route.header.stamp = goal.path.header.stamp
        self.epoch_ns = epoch
        references = {f'/{car}/control/reference' for car in self.slots}
        self.ready_topics.difference_update(references)
        for car, (gap, lateral) in self.slots.items():
            if car != 'car1':
                self.send(car, FollowLeader.Goal(leader_topic=self.leader_topic, leader_route=route, gap=gap,
                                                 lateral_offset=lateral, max_speed=self.limits[car]))
        self.send('car1', goal)
        self.wait(lambda: references <= self.ready_topics and self.release.get_subscription_count() >= 3,
                  'three armed controllers', 10)
        if self.get_clock().now().nanoseconds + 300_000_000 >= epoch:
            raise RuntimeError('missed fleet arming deadline; no start released')
        self.release.publish(goal.path.header.stamp)
        self.wait(lambda: len(self.departures) == 3, 'three measured departures', 15)
        spread = (max(self.departures.values())-min(self.departures.values()))*1e-9
        offsets = {car: round((ns-epoch)*1e-9,4) for car,ns in self.departures.items()}
        if self.directory:
            report = dict(epoch_ns=epoch, speed_threshold_m_s=min(.005,self.cruise*.1),
                          first_motion_after_epoch_s=offsets, spread_s=spread, tolerance_s=.1)
            (self.directory/'departure.json').write_text(json.dumps(report,indent=2)+'\n')
        self.get_logger().info(f'First moving odometry (s after epoch): {offsets}; spread {spread:.3f} s')
        if min(self.departures.values()) < epoch or spread > .1 + 1e-9:
            raise RuntimeError('fleet departure outside 100 ms acceptance window')
        result = self.results['car1']
        self.wait(result.done, 'car1 path completion', 1230)
        if result.result().result.code != FollowPath.Result.OK:
            raise RuntimeError(f'car1: {result.result().result.reason}')
        self.get_logger().info('Leader path complete; stopping followers')

    def stop(self):
        # Queue all stops before waiting. Action results include the task
        # manager's standstill check; a Trigger reply only acknowledges receipt.
        replies = [self.stops[car].call_async(Trigger.Request()) for car in self.requested
                   if car not in self.results or not self.results[car].done()]
        pending = replies + list(self.results.values())
        deadline = self.elapsed_now() + 8
        while rclpy.ok() and not all(f.done() for f in pending) and self.elapsed_now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not all(f.done() for f in pending):
            raise RuntimeError('timed out waiting for task stop acknowledgements')
        for car, result in self.results.items():
            if result.result().result.code == FollowLeader.Result.FAULT:
                raise RuntimeError(f'{car}: {result.result().result.reason}')


def main():
    rclpy.init()
    node = Mission()
    try:
        node.run()
    finally:
        try:
            if rclpy.ok():
                node.stop()
        finally:
            if node.truth_file:
                node.transport.unsubscribe(node.truth_topic)
                node.truth_file.close()
            for log in node.logs.values():
                log.file.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
