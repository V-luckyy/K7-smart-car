import math
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from diagnostic_msgs.msg import DiagnosticArray
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from std_srvs.srv import SetBool, Trigger
from k7_msgs.msg import AcceptedTrajectory, ControlReference, FleetState, MotionCommand
from k7_msgs.srv import SelectSource
from k7_msgs.action import FollowPath, FollowLeader
from k7_control.core import finite, project, wrap
from k7_control.ros_utils import elapsed_clock, diagnostic, fields, parameters, permission, stamp_fresh, yaw
from .formation import LeaderTrail, PathWindow, SlotPreview, time_sample
from rclpy.time import Time


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.elapsed_now = elapsed_clock(self)
        self.p = parameters(self, dict(profile='trajectory', base_frame='base_link',
            odom_frame='odom', fleet_frame='fleet', publish_fleet=False,
            sensor_timeout=0.4, leader_timeout=0.5, manual_timeout=0.25,
            stop_timeout=3.0, standstill_time=0.3, standstill_speed=0.02,
            wheel_limit=0.35, max_path_points=512, max_task_time=1200.0,
            formation_alignment_confirmed=False,
            initial_lateral_tolerance=0.15, initial_yaw_tolerance=0.35,
            fleet_x=0.0, fleet_y=0.0, fleet_yaw=0.0, gap_gain=0.5,
            control_point=0.25, fleet_speed_limit=0.30, column_start_gap=-1.0, rear_start_limit=True, synchronized_start=False))
        self.mode = 'IDLE'
        if self.p['synchronized_start']:
            self.create_subscription(TimeMsg, '/sim/fleet_start', self.release_start, 1)
        self.action_group = ReentrantCallbackGroup()
        self.token = bytes(16)
        self.session = uuid.uuid4().bytes
        self.pose = self.odom = None
        self.odom_time = self.teleop_time = self.leader_time = -math.inf
        self.still_since = None
        self.goal = self.completion = self.grant = self.revoke = None
        self.manual_grant = None
        self.manual_reply = None
        self.grant_pending = False
        self.leader_sub = None
        self.guard_token = bytes(16)
        self.guard_time = -math.inf
        self.started = self.last_reference = self.last_feedback = 0.0
        self.last_fleet_odom = None
        self.applied_input = (0.0, 0.0, 0, 0)
        self.leader_odom_state = None
        self.plan = None
        self.accepted_path = self.create_publisher(AcceptedTrajectory, 'task/accepted_trajectory', 1)
        self.pub = self.create_publisher(ControlReference, 'control/reference', 1)
        self.candidate = (self.create_publisher(MotionCommand, 'control/candidate', 1)
                          if self.p['profile'] == 'manual' else None)
        self.status = self.create_publisher(DiagnosticArray, 'task/status', 1)
        self.fleet = (self.create_publisher(FleetState, 'fleet/state', 1)
                      if self.p['publish_fleet'] else None)
        self.source = self.create_client(SelectSource, 'control/select_source')
        self.create_subscription(Odometry, 'odom', self.odom_cb, 1)
        self.create_subscription(DiagnosticArray, 'control/status', self.guard_cb, 1)
        self.create_service(SetBool, 'task/set_manual', self.manual_cb,
                            callback_group=self.action_group)
        self.create_service(Trigger, 'task/stop', self.stop_cb)
        if self.p['profile'] == 'manual':
            self.create_subscription(TwistStamped, 'teleop/cmd_vel', self.teleop_cb, 1)
        self.actions = [
            ActionServer(self, FollowPath, 'task/follow_path', self.execute,
                         goal_callback=self.path_goal, cancel_callback=self.cancel,
                         handle_accepted_callback=self.accepted, callback_group=self.action_group),
            ActionServer(self, FollowLeader, 'task/follow_leader', self.execute,
                         goal_callback=self.leader_goal, cancel_callback=self.cancel,
                         handle_accepted_callback=self.accepted, callback_group=self.action_group)]
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.publish_status)
        if self.fleet:
            self.create_subscription(Vector3Stamped, 'control/applied_input', self.applied_input_cb, 1)
            self.create_timer(0.1, self.publish_fleet)

    def reserve(self, expected):
        if (self.goal is not None or self.grant_pending or self.mode != 'IDLE' or self.p['profile'] != expected or
                any(f is not None and not f.done() for f in (self.grant, self.manual_grant, self.revoke)) or
                not self.source.service_is_ready()):
            return False
        self.mode = 'RESERVED'
        return True

    def path_goal(self, request):
        path = request.path
        ok = (path.header.frame_id == self.p['odom_frame'] and
              2 <= len(path.poses) <= self.p['max_path_points'] and
              finite(request.target_speed, request.position_tolerance, request.yaw_tolerance) and
              0 < request.target_speed <= self.p['wheel_limit'] and
              0.03 <= request.position_tolerance <= 0.5 and 0.02 <= request.yaw_tolerance <= 0.5)
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        ok = ok and all(finite(*p) for p in points) and all(
            math.dist(a, b) > 1e-6 for a, b in zip(points, points[1:]))
        if self.p['synchronized_start'] and not request.speeds:
            return GoalResponse.REJECT
        if ok and request.speeds:
            times = [Time.from_msg(p.header.stamp).nanoseconds * 1e-9 for p in path.poses]
            ok = (all(math.isfinite(yaw(p.pose.orientation)) and
                      p.header.frame_id in ('',path.header.frame_id) for p in path.poses)
                  and len(times) == len(request.speeds) and times[0] >= self.get_clock().now().nanoseconds*1e-9
                  and times[-1]-times[0] <= self.p['max_task_time']
                  and path.header.stamp == path.poses[0].header.stamp
                  and request.speeds[0] == request.speeds[-1] == 0
                  and all(0 <= v <= request.target_speed + 1e-6 for v in request.speeds)
                  and all(t1 > t0 and math.isclose(.5*(v+w)*(t1-t0), math.dist(a,b),
                                                    abs_tol=1e-5, rel_tol=1e-5)
                          for a,b,v,w,t0,t1 in zip(points,points[1:],request.speeds,
                              request.speeds[1:],times,times[1:])))
        if ok:
            q = path.poses[-1].pose.orientation
            ok = finite(q.x, q.y, q.z, q.w) and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1) < 0.01
            try:
                project(points, *points[0])
            except ValueError:
                ok = False
        return GoalResponse.ACCEPT if ok and self.reserve('trajectory') else GoalResponse.REJECT

    def leader_goal(self, request):
        ok = (self.p['formation_alignment_confirmed'] and request.leader_topic.startswith('/') and
              request.leader_topic != self.resolve_topic_name('fleet/state') and
              finite(request.gap, request.lateral_offset, request.max_speed) and
              0 <= request.gap <= 5.0 and abs(request.lateral_offset) <= 2.0 and
              math.hypot(request.gap, request.lateral_offset) >= 0.3 and
              0 < request.max_speed <= self.p['wheel_limit'])
        route = request.leader_route
        if route.poses:
            pts = [(p.pose.position.x,p.pose.position.y) for p in route.poses]
            ok = (ok and route.header.frame_id == self.p['fleet_frame']
                  and 2 <= len(pts) <= self.p['max_path_points'] and all(finite(*p) for p in pts)
                  and all(math.dist(a,b)>1e-6 for a,b in zip(pts,pts[1:])))
        if self.p['synchronized_start']:
            ok = (ok and len(route.poses) >= 2 and route.header.stamp == route.poses[0].header.stamp
                  and self.get_clock().now().nanoseconds < Time.from_msg(route.header.stamp).nanoseconds
                  < Time.from_msg(route.poses[1].header.stamp).nanoseconds)
        return GoalResponse.ACCEPT if ok and self.reserve('formation') else GoalResponse.REJECT

    def release_start(self, msg):
        self.release_ns = Time.from_msg(msg).nanoseconds

    def accepted(self, handle):
        self.goal = handle
        self.release_ns = None
        route = handle.request.leader_route if isinstance(handle.request, FollowLeader.Goal) else handle.request.path
        self.epoch_ns = Time.from_msg(route.header.stamp).nanoseconds
        self.completion = Future()
        if self.mode != 'RESERVED':
            handle.execute()
            self.begin_stop(1, 'start canceled')
            return
        self.started = self.elapsed_now()
        self.last_reference = self.last_feedback = 0.0
        self.mode = 'STARTING'
        self.grant_pending = True
        self.grant = self.source.call_async(SelectSource.Request(source=2))
        self.grant.add_done_callback(lambda f: self.grant_done(f, 'STARTING'))
        if isinstance(handle.request, FollowLeader.Goal):
            self.trail = LeaderTrail()
            goal = handle.request
            self.preview = (SlotPreview([(p.pose.position.x,p.pose.position.y) for p in goal.leader_route.poses],
                (goal.gap,goal.lateral_offset),
                self.p['control_point']) if goal.leader_route.poses else None)
            self.slot_heading = None
            self.filtered_twist = None
            if self.p['synchronized_start']:
                a,b = goal.leader_route.poses[:2]
                dt = (Time.from_msg(b.header.stamp)-Time.from_msg(a.header.stamp)).nanoseconds*1e-9
                first_speed = 2.*math.hypot(b.pose.position.x-a.pose.position.x,
                                            b.pose.position.y-a.pose.position.y)/dt
                self.launch_accel = first_speed/dt
                self.launch_crawl = min(.06,goal.max_speed,first_speed)
            self.leader_time = -math.inf
            self.leader_sub = self.create_subscription(FleetState, handle.request.leader_topic,
                                                       self.leader_cb, 1)
        else:
            self.accepted_path.publish(AcceptedTrajectory(path=handle.request.path,speeds=handle.request.speeds))
            self.plan = None
            if handle.request.speeds:
                poses = handle.request.path.poses
                self.plan = PathWindow([(p.pose.position.x, p.pose.position.y) for p in poses])
                # The goal describes axle poses. Stanley projects a point ahead of the axle.
                # Offset the desired poses as well, so a bend does not introduce a heading bias.
                self.control_poses = []
                for p in poses:
                    h = yaw(p.pose.orientation)
                    q = PoseStamped()
                    q.header = p.header
                    q.pose.position.x = p.pose.position.x + self.p['control_point']*math.cos(h)
                    q.pose.position.y = p.pose.position.y + self.p['control_point']*math.sin(h)
                    q.pose.orientation = p.pose.orientation
                    self.control_poses.append(q)
                self.times = [Time.from_msg(p.header.stamp).nanoseconds * 1e-9 for p in poses]
        handle.execute()

    async def execute(self, handle):
        code, reason = await self.completion
        action = FollowLeader if isinstance(handle.request, FollowLeader.Goal) else FollowPath
        result = action.Result(code=code, reason=reason)
        if code == 0:
            handle.succeed()
        elif code == 1 and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        self.goal = self.completion = None
        return result

    def cancel(self, handle):
        if self.goal is handle:
            self.begin_stop(1, 'canceled')
            return CancelResponse.ACCEPT
        return CancelResponse.REJECT

    async def manual_cb(self, request, response):
        if not request.data:
            if self.mode in ('MANUAL', 'STARTING_MANUAL'):
                self.begin_stop(1, 'manual disabled')
            response.success, response.message = True, 'stop requested'
            return response
        if not self.reserve('manual'):
            response.success, response.message = False, 'busy or wrong launch profile'
            return response
        self.mode = 'STARTING_MANUAL'
        self.started = self.elapsed_now()
        self.manual_reply = Future()
        self.grant_pending = True
        self.manual_grant = self.source.call_async(SelectSource.Request(source=1))
        self.manual_grant.add_done_callback(lambda f: self.grant_done(f, 'STARTING_MANUAL'))
        response.success, response.message = await self.manual_reply
        return response

    def grant_done(self, future, expected):
        # A timed-out service can still succeed later; revoke before another task.
        self.grant_pending = False
        try:
            result = future.result()
        except Exception as exc:
            if self.mode == expected:
                self.begin_stop(2, 'authority service failed: '+str(exc))
            return
        if self.mode != expected:
            if result.success:
                self.revoke = self.source.call_async(SelectSource.Request(source=0))
            return
        if not result.success:
            self.begin_stop(2, result.reason)
            return
        self.token = bytes(result.permission_id.uuid)
        if expected == 'STARTING_MANUAL':
            self.mode, self.teleop_time = 'MANUAL', self.elapsed_now()
            self.answer_manual(True, result.reason)
        else:
            self.mode = 'FOLLOW_LEADER' if self.leader_sub else 'FOLLOW_PATH'
        self.publish_status()

    def answer_manual(self, success, reason):
        if self.manual_reply is not None and not self.manual_reply.done():
            self.manual_reply.set_result((success, reason))

    def stop_cb(self, request, response):
        self.begin_stop(1, 'stop requested')
        response.success, response.message = True, 'accepted; observe task/status for standstill'
        return response

    def begin_stop(self, code, reason):
        if self.mode == 'STOPPING':
            return
        self.mode = 'STOPPING'
        self.stop_code, self.stop_reason, self.stop_started = code, reason, self.elapsed_now()
        self.token = bytes(16)
        self.revoke = self.source.call_async(SelectSource.Request(source=0))
        self.answer_manual(False, reason)
        self.publish_status()

    def odom_cb(self, msg):
        q = msg.pose.pose
        pose = (q.position.x, q.position.y, yaw(q.orientation))
        if (msg.header.frame_id != self.p['odom_frame'] or not finite(*pose,
                msg.twist.twist.linear.x, msg.twist.twist.angular.z) or
                not stamp_fresh(self, msg.header.stamp, self.p['sensor_timeout'])):
            self.still_since = None
            return
        now = self.elapsed_now()
        if now-self.odom_time > self.p['sensor_timeout']:
            self.still_since = None
        self.pose, self.odom, self.odom_time = pose, msg, now
        stopped = abs(msg.twist.twist.linear.x) < self.p['standstill_speed'] and abs(msg.twist.twist.angular.z) < self.p['standstill_speed']
        self.still_since = (self.still_since if self.still_since is not None else now) if stopped else None

    def guard_cb(self, msg):
        if stamp_fresh(self, msg.header.stamp, 2.5):
            self.guard_token = permission(fields(msg).get('permission', ''))
            self.guard_time = self.elapsed_now()

    def teleop_cb(self, msg):
        if (self.mode != 'MANUAL' or msg.header.frame_id != self.p['base_frame'] or
                not stamp_fresh(self, msg.header.stamp, self.p['manual_timeout']) or
                not finite(msg.twist.linear.x, msg.twist.angular.z)):
            return
        self.teleop_time = self.elapsed_now()
        out = MotionCommand(header=msg.header, twist=msg.twist)
        out.permission_id.uuid = list(self.token)
        self.candidate.publish(out)

    def leader_cb(self, msg):
        if self.pose is None or self.elapsed_now()-self.odom_time > self.p['sensor_timeout']:
            return
        if (not stamp_fresh(self, msg.header.stamp, self.p['leader_timeout']) or
                msg.header.frame_id != self.p['fleet_frame'] or
                not finite(msg.x, msg.y, msg.yaw, msg.linear_speed, msg.angular_speed)):
            return
        if msg.state == FleetState.FAULT:
            self.begin_stop(2, 'leader fault')
            return
        if msg.linear_speed < -0.01:
            self.begin_stop(2, 'reverse leader motion is not supported')
            return
        # Invert this vehicle's odom-to-fleet transform; namespaces do not align poses.
        c, s = math.cos(self.p['fleet_yaw']), math.sin(self.p['fleet_yaw'])
        age = max(0.0, self.get_clock().now().nanoseconds*1e-9
                  - msg.header.stamp.sec - msg.header.stamp.nanosec*1e-9)
        # Smooth wheel-derived twist for slot feedforward; the absolute transmitted pose stays live.
        v, w = msg.linear_speed, msg.angular_speed
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.filtered_twist is not None:
            pv, pw, prev_stamp = self.filtered_twist
            dt = stamp-prev_stamp
            if dt <= 0:
                return
            alpha = dt/(.16+dt)
            v, w = pv + alpha*(v-pv), pw + alpha*(w-pw)
        self.filtered_twist = v, w, stamp
        turn = w*age
        mid = msg.yaw + .5*turn
        dx = msg.x + age*v*math.cos(mid) - self.p['fleet_x']
        dy = msg.y + age*v*math.sin(mid) - self.p['fleet_y']
        heading = wrap(msg.yaw+turn-self.p['fleet_yaw'])
        point = (c*dx+s*dy, -s*dx+c*dy)
        goal = self.goal.request
        gap, lateral = goal.gap, goal.lateral_offset
        # Differentiate the moving slot (-gap, lateral) in the leader's body frame.
        slot_forward = v - w*lateral
        if slot_forward < -0.01:
            self.begin_stop(2, 'formation offset requires reverse motion; reduce curvature or offset')
            return
        try:
            if not self.trail.points and self.pose:
                self.trail.seed(self.pose, point, heading,
                    bytes(msg.session_id.uuid), gap,
                    lateral, self.p['initial_lateral_tolerance'],
                    self.p['initial_yaw_tolerance'],
                    self.p['column_start_gap'] if self.p['column_start_gap'] >= 0 else None)
            self.trail.append(point, bytes(msg.session_id.uuid),
                heading, gap, lateral)
        except ValueError as exc:
            self.begin_stop(2, str(exc))
            return
        self.leader_time = self.elapsed_now()
        lo = FleetState()
        lo.header.stamp = msg.header.stamp
        lo.header.frame_id = self.p['odom_frame']
        lo.session_id = msg.session_id
        lo.x, lo.y, lo.yaw = float(point[0]), float(point[1]), float(heading)
        lo.linear_speed, lo.angular_speed = float(v), float(w)
        lo.state = msg.state
        # Rotate nominal leader planar acceleration from fleet frame into local odom frame.
        lo.accel_x = float(c * msg.accel_x + s * msg.accel_y)
        lo.accel_y = float(-s * msg.accel_x + c * msg.accel_y)
        lo.event_seq = msg.event_seq
        lo.tx_reason = msg.tx_reason
        self.leader_odom_state = lo
        if self.preview:
            self.preview_reference = self.preview.reference((dx+self.p['fleet_x'],dy+self.p['fleet_y']),
                point,heading,self.pose[:2],v,goal.max_speed,self.p['gap_gain'],
                self.p['column_start_gap'] if self.p['rear_start_limit'] else None)
            return
        slot_left = -w*gap
        self.slot_speed = math.hypot(slot_forward, slot_left)
        if self.slot_speed > .015 or self.slot_heading is None:
            self.slot_heading = heading + math.atan2(slot_left, slot_forward)
        self.slot_curvature = w/self.slot_speed if self.slot_speed > .04 else 0.0
        self.slot_receive_stamp = stamp + age


    def publish_reference(self, path, speed, speeds=()):
        if self.p['synchronized_start'] and (
                self.release_ns != self.epoch_ns or self.get_clock().now().nanoseconds <= self.epoch_ns):
            speed = 0.
        msg = ControlReference(path=path, speed_limit=float(speed), speeds=list(speeds))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p['odom_frame']
        msg.permission_id.uuid = list(self.token)
        if self.mode == 'FOLLOW_LEADER' and self.leader_odom_state is not None and self.goal is not None:
            msg.has_leader = True
            msg.leader_state = self.leader_odom_state
            msg.gap = float(self.goal.request.gap)
            msg.lateral_offset = float(self.goal.request.lateral_offset)
        self.pub.publish(msg)

    def tick(self):
        now = self.elapsed_now()
        if self.mode.startswith('STARTING') and now-self.started > self.p['stop_timeout']:
            self.begin_stop(2, 'authority grant timeout')
        if self.mode in ('FOLLOW_PATH', 'FOLLOW_LEADER', 'MANUAL'):
            if now-self.odom_time > self.p['sensor_timeout']:
                self.begin_stop(2, 'odometry timeout')
            elif now-self.guard_time > 2.5 or (now-self.started > 1.5 and self.guard_token != self.token):
                self.begin_stop(2, 'authority lost')
            elif self.mode == 'MANUAL' and now-self.teleop_time > self.p['manual_timeout']:
                self.begin_stop(2, 'manual command timeout')
        if self.mode == 'FOLLOW_PATH':
            self.path_tick(now)
        elif self.mode == 'FOLLOW_LEADER':
            self.formation_tick(now)
        if self.mode == 'STOPPING':
            try:
                ack = self.revoke.done() and self.revoke.result().success
            except Exception:
                ack = False
            ack = ack and not self.grant_pending
            stopped = (now-self.odom_time <= self.p['sensor_timeout'] and self.still_since is not None
                       and now-self.still_since >= self.p['standstill_time'])
            if ack and stopped:
                self.finish_stop(self.stop_code, self.stop_reason)
            elif now-self.stop_started > self.p['stop_timeout']:
                self.finish_stop(2, 'stop acknowledgement or standstill timeout')

    def path_tick(self, now):
        goal = self.goal.request
        speed = goal.target_speed
        if self.plan:
            path = self.plan.points
            window, cte = self.plan.locate(self.pose[:2])
            stamp = self.get_clock().now().nanoseconds * 1e-9
            _, _, ref_arc, feedforward = time_sample(self.times, goal.speeds, self.plan.arc, stamp)
            speed = max(0.0, min(self.p['wheel_limit'], self.p['fleet_speed_limit'], feedforward + 1.5*(ref_arc-self.plan.progress)))
            arc, total = self.plan.progress, self.plan.arc[-1]
        else:
            path = [(p.pose.position.x, p.pose.position.y) for p in goal.path.poses]
            _, cte, _, arc, total = project(path, *self.pose[:2])
        end, prev = path[-1], path[-2]
        tangent = math.atan2(end[1]-prev[1], end[0]-prev[0])
        crossed = ((self.pose[0]-end[0])*math.cos(tangent) +
                   (self.pose[1]-end[1])*math.sin(tangent)) >= 0
        # Earlier turns can cross the terminal tangent while still far along the path.
        arrived = total-arc <= goal.position_tolerance and (
            math.dist(self.pose[:2], end) <= goal.position_tolerance or
            (crossed and abs(cte) <= goal.position_tolerance))
        heading_error = wrap(yaw(goal.path.poses[-1].pose.orientation)-self.pose[2])
        if arrived and (not self.plan or stamp >= self.times[-1]):
            ok = abs(heading_error) <= goal.yaw_tolerance
            self.begin_stop(0 if ok else 2, 'path complete' if ok else 'end reached outside yaw tolerance')
            return
        if now-self.started > self.p['max_task_time']:
            self.begin_stop(2, 'path time budget exceeded')
            return
        # Bounded reference lease also prevents a frozen task from driving indefinitely.
        if self.p['synchronized_start'] or now-self.last_reference >= (0.05 if self.plan else 0.2):
            reference = goal.path
            if self.plan:
                reference = Path(header=goal.path.header, poses=self.control_poses[window])
            self.publish_reference(reference, speed, goal.speeds[window] if self.plan else ())
            self.last_reference = now
        if now-self.last_feedback >= 0.5:
            self.goal.publish_feedback(FollowPath.Feedback(progress=float(arc/max(total, 1e-6)),
                lateral_error=float(cte), heading_error=float(heading_error),
                speed=float(self.odom.twist.twist.linear.x), state=self.mode))
            self.last_feedback = now

    def formation_tick(self, now):
        if self.leader_time == -math.inf:
            if now-self.started > self.p['stop_timeout']:
                self.begin_stop(2, 'leader acquisition timeout')
            return
        if now-self.leader_time > self.p['leader_timeout']:
            self.begin_stop(2, 'leader timeout')
            return
        if not self.p['synchronized_start'] and now-self.last_reference < 0.1:
            return
        goal = self.goal.request
        points, speed, error = self.preview_reference if self.preview else self.trail.moving_reference(
            self.pose[:2], self.slot_heading, self.slot_speed, goal.max_speed,
            self.p['gap_gain'], self.slot_curvature,
            max(0., self.get_clock().now().nanoseconds*1e-9 - self.slot_receive_stamp))
        path = Path()
        path.header.frame_id = self.p['odom_frame']
        for x, y in points:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y, p.pose.orientation.w = x, y, 1.0
            path.poses.append(p)
        if self.p['synchronized_start']:
            elapsed = (self.get_clock().now().nanoseconds-self.epoch_ns)*1e-9
            crawl = min(self.launch_crawl, max(0.,self.launch_accel*elapsed))
            if elapsed < .7:
                speed = crawl
            elif self.preview.progress < 1.:
                speed = max(speed,crawl)
        self.publish_reference(path, speed)
        self.last_reference = now
        if now-self.last_feedback >= 0.5:
            self.goal.publish_feedback(FollowLeader.Feedback(gap_error=float(error),
                lateral_error=float(project(points, *self.pose[:2])[1]),
                leader_age=float(now-self.leader_time), state=self.mode))
            self.last_feedback = now

    def finish_stop(self, code, reason):
        self.mode = 'FAULT' if code == 2 else 'IDLE'
        if self.leader_sub:
            self.destroy_subscription(self.leader_sub)
            self.leader_sub = None
        if self.completion is not None and not self.completion.done():
            self.completion.set_result((code, reason))
        self.publish_status()

    def publish_status(self):
        self.status.publish(diagnostic(self, 'task_manager',
            dict(state=self.mode, permission=self.token.hex()),
            2 if self.mode == 'FAULT' else 0, getattr(self, 'stop_reason', '')))

    def applied_input_cb(self, msg):
        if finite(msg.vector.x, msg.vector.y, msg.vector.z):
            c, s = math.cos(self.p['fleet_yaw']), math.sin(self.p['fleet_yaw'])
            # Rotate nominal leader acceleration from local odom frame into fleet frame.
            ax = c * msg.vector.x - s * msg.vector.y
            ay = s * msg.vector.x + c * msg.vector.y
            seq = self.applied_input[2] + (1 if msg.vector.z > 0.5 else 0)
            tx_reason = 1 if msg.vector.z > 0.5 else 0
            self.applied_input = (ax, ay, seq, tx_reason)

    def publish_fleet(self):
        if not self.p['formation_alignment_confirmed']:
            return
        if self.odom is None or self.odom.header.stamp == self.last_fleet_odom:
            return
        if self.elapsed_now()-self.odom_time > self.p['sensor_timeout']:
            return
        self.last_fleet_odom = self.odom.header.stamp
        c, s = math.cos(self.p['fleet_yaw']), math.sin(self.p['fleet_yaw'])
        msg = FleetState()
        msg.header.stamp, msg.header.frame_id = self.odom.header.stamp, self.p['fleet_frame']
        msg.session_id.uuid = list(self.session)
        msg.x = self.p['fleet_x']+c*self.pose[0]-s*self.pose[1]
        msg.y = self.p['fleet_y']+s*self.pose[0]+c*self.pose[1]
        msg.yaw = wrap(self.pose[2]+self.p['fleet_yaw'])
        msg.linear_speed, msg.angular_speed = self.odom.twist.twist.linear.x, self.odom.twist.twist.angular.z
        msg.state = (FleetState.FAULT if self.mode == 'FAULT' else FleetState.STOPPING if self.mode == 'STOPPING'
                     else FleetState.IDLE if self.mode == 'IDLE' else FleetState.RUNNING)
        msg.accel_x, msg.accel_y = float(self.applied_input[0]), float(self.applied_input[1])
        msg.event_seq, msg.tx_reason = int(self.applied_input[2]), int(self.applied_input[3])
        self.fleet.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
