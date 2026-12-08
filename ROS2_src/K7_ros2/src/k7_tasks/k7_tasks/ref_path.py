"""Per-vehicle reference paths for a three-car formation transition.

Each car runs its own FollowPath goal in its own odom frame; the formation is
encoded in the path (initial slot blended into target slot along the shape), so
no cross-vehicle state (FleetState/FollowLeader) is needed.

Add a trajectory by writing a ``shape(count)`` returning ``[(x, y), ...]`` and
registering it in SHAPES; the formation blend is applied automatically.
"""
import math

# Slots are (gap, lateral): gap = arc length behind the leader along its path,
# lateral = offset to the left of its heading (metres). Same convention as
# k7_tasks/formation.py LeaderTrail.slot().
# Initial: a column, leader first, 0.50 m between cars.
INITIAL_FORMATION = {
    'car1': (0.0, 0.0),
    'car2': (0.5, 0.0),
    'car3': (1.0, 0.0),
}
# Target: a triangle with the leader at the apex; both followers 0.9 m back and
# +-0.5 m lateral (1.0 m base).
TARGET_FORMATION = {
    'car1': (0.0, 0.0),
    'car2': (0.9, 0.5),
    'car3': (0.9, -0.5),
}


def spiral(count=500, inner=1.0, outer=2.2, turns=2):
    """Outward spiral starting at (0, 0): radius inner -> outer over `turns`."""
    start_angle = -math.pi / 2.0
    end_angle = turns * 2 * math.pi
    growth = (outer - inner) / end_angle
    points = []
    for i in range(count):
        a = start_angle + end_angle * i / (count - 1)
        r = inner + growth * (a - start_angle)
        points.append((r * math.cos(a), inner + r * math.sin(a)))
    return points


def figure8(count=500, half_length=4.0, lateral=2.0):
    """Lemniscate in an 8 m x 4 m box, starting at (0, 0)."""
    points = []
    for i in range(count):
        t = 2.0 * math.pi * i / (count - 1)
        points.append((half_length * math.sin(t), lateral * math.sin(2.0 * t)))
    return points


def line(count=161, length=8.0):
    return [(length*i/(count-1), 0.0) for i in range(count)]


def circle(count=361, radius=2.0):
    angles = (math.tau*i/(count-1) for i in range(count))
    return [(radius*math.sin(a), radius*(1.0-math.cos(a))) for a in angles]


SHAPES = {'line': line, 'circle': circle, 'figure8': figure8, 'spiral': spiral}


def target_slots(layout, column_spacing=.5, triangle_gap=.9, triangle_half_width=.5, ring_radius=.6):
    if layout == 'column':
        return {'car1': (0., 0.), 'car2': (column_spacing, 0.), 'car3': (2*column_spacing, 0.)}
    # Three equally spaced cars around the centroid; car1 is the front vertex on body +x.
    if layout == 'ring':
        triangle_gap=1.5*ring_radius
        triangle_half_width=math.sqrt(3)*ring_radius/2
    if layout in ('triangle','ring'):
        return {'car1': (0., 0.), 'car2': (triangle_gap, triangle_half_width), 'car3': (triangle_gap, -triangle_half_width)}
    raise ValueError('unknown formation layout')


def formation_path(vehicle='car1', shape='spiral', *, circle_radius=2.):
    """One car's (x, y, yaw) path in its own odom frame.

    The leader follows `shape`; followers ride the same shape shifted by their
    slot, blended smoothly from INITIAL_FORMATION to TARGET_FORMATION along the
    path. Every path starts at (0, 0), so each car is placed at its initial slot
    and runs its own FollowPath goal.
    """
    if vehicle not in INITIAL_FORMATION:
        vehicle = 'car1'
    if shape not in SHAPES:
        shape = 'spiral'
    gap0, lat0 = INITIAL_FORMATION[vehicle]
    gap1, lat1 = TARGET_FORMATION[vehicle]
    leader = circle(radius=circle_radius) if shape == 'circle' else SHAPES[shape]()
    count = len(leader)
    arc = [0.0]
    for i in range(1, count):
        arc.append(arc[-1] + math.dist(leader[i - 1], leader[i]))
    total = arc[-1]
    first = math.atan2(leader[1][1] - leader[0][1], leader[1][0] - leader[0][0])
    last = math.atan2(leader[-1][1] - leader[-2][1], leader[-1][0] - leader[-2][0])

    def sample(u):
        """Leader pose at arc length u; extrapolate straight before/after."""
        if u <= 0.0:
            x, y = leader[0]
            return x + u * math.cos(first), y + u * math.sin(first), first
        if u >= total:
            x, y = leader[-1]
            return x + (u - total) * math.cos(last), y + (u - total) * math.sin(last), last
        lo, hi = 0, count - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if arc[mid] <= u:
                lo = mid
            else:
                hi = mid
        t = (u - arc[lo]) / max(arc[hi] - arc[lo], 1e-9)
        x = leader[lo][0] + t * (leader[hi][0] - leader[lo][0])
        y = leader[lo][1] + t * (leader[hi][1] - leader[lo][1])
        h = math.atan2(leader[hi][1] - leader[lo][1], leader[hi][0] - leader[lo][0])
        return x, y, h

    world = []
    for i in range(count):
        s = i / (count - 1)
        w = s * s * (3.0 - 2.0 * s)  # smoothstep: no slot jump, no path kink
        gap = gap0 + (gap1 - gap0) * w
        lat = lat0 + (lat1 - lat0) * w
        x, y, h = sample(arc[i] - gap)
        world.append((x - lat * math.sin(h), y + lat * math.cos(h)))

    ox, oy = world[0]
    points = [(x - ox, y - oy) for x, y in world]
    result = []
    for i, (x, y) in enumerate(points):
        a, b = points[max(i - 1, 0)], points[min(i + 1, count - 1)]
        result.append((x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
    return result, (ox, oy)


def make_path_goal(namespace, shape, *, align_start=False, speed=0.10, circle_radius=2.):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from k7_msgs.action import FollowPath

    path = Path()
    path.header.frame_id = namespace + '/odom' if namespace else 'odom'
    points, _ = formation_path(namespace or 'car1', shape, circle_radius=circle_radius)
    # Simulated fleets spawn facing odom +x; rotate the whole path about its start.
    heading = points[0][2] if align_start else 0.0
    c, s = math.cos(heading), math.sin(heading)
    for x, y, yaw in points:
        pose = PoseStamped()
        pose.pose.position.x = c*x + s*y
        pose.pose.position.y = -s*x + c*y
        pose.pose.orientation.z = math.sin((yaw - heading) / 2)
        pose.pose.orientation.w = math.cos((yaw - heading) / 2)
        path.poses.append(pose)

    return FollowPath.Goal(path=path, target_speed=speed,
                           position_tolerance=0.10, yaw_tolerance=0.15)


def route_goal(ns,shape,speed,radius,points=None):
    from geometry_msgs.msg import PoseStamped
    goal=make_path_goal(ns,shape if points is None else 'line',align_start=True,speed=speed,circle_radius=radius)
    if points is not None:
        points=list(points)
        if len(points)==2:
            points.insert(1,[(a+b)/2 for a,b in zip(*points)])
        goal.path.poses=[]
        for x,y in points:
            p=PoseStamped()
            p.pose.position.x,p.pose.position.y=float(x),float(y)
            p.pose.orientation.w=1.
            goal.path.poses.append(p)
    return goal


def schedule(goal,epoch_ns,slots,limits,wheel_limit,track,lateral_accel,accel,brake,yaw_limit,acquisition_distance=0.):
    from .formation import FormationPlan
    from rclpy.time import Time
    plan=FormationPlan([(p.pose.position.x,p.pose.position.y) for p in goal.path.poses],
                       goal.target_speed,slots,limits,wheel_limit,track,lateral_accel,accel,brake,yaw_limit,acquisition_distance)
    goal.speeds=plan.speeds
    for pose,t,h in zip(goal.path.poses,plan.times,plan.yaws):
        pose.pose.orientation.z,pose.pose.orientation.w=math.sin(h/2),math.cos(h/2)
        pose.header.frame_id=goal.path.header.frame_id
        pose.header.stamp=Time(nanoseconds=epoch_ns+round(t*1e9)).to_msg()
    goal.path.header.stamp=goal.path.poses[0].header.stamp
    return plan


def main(args=None):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from k7_msgs.action import FollowPath

    rclpy.init(args=args)
    node = Node('ref_path')
    try:
        shape = node.declare_parameter('shape', 'spiral').value
        if shape not in SHAPES:
            node.get_logger().error('unknown shape %s (choose %s)'
                                    % (shape, ', '.join(sorted(SHAPES))))
            return
        namespace = node.get_namespace().strip('/')
        client = ActionClient(node, FollowPath, 'task/follow_path')
        goal = make_path_goal(namespace, shape)
        client.wait_for_server()
        accepted = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, accepted)
        handle = accepted.result()
        if not handle or not handle.accepted:
            node.get_logger().error('Reference path goal rejected')
            return
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result)
        node.get_logger().info(f'Reference path finished ({shape}): '
                               f'{result.result().result.reason}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
