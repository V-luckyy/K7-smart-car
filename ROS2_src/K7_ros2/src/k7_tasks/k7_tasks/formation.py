import math
from collections import deque
from bisect import bisect_left, bisect_right
from itertools import accumulate
from k7_control.core import finite, project, wrap


def column_transition(distance, length, start_gap, gap, lateral):
    """Slot (m) and its derivative per metre travelled by the leader."""
    if length <= 0.0:
        return gap, lateral, 0.0, 0.0
    t = min(distance / length, 1.0)
    w = t*t*(3.0 - 2.0*t)
    dw = 6.0*t*(1.0-t) / length
    return start_gap + (gap-start_gap)*w, lateral*w, (gap-start_gap)*dw, lateral*dw


class LeaderTrail:
    """Leader-relative slot history in the follower odom frame (left positive)."""
    def __init__(self, capacity=40, spacing=0.03):
        self.points = deque(maxlen=capacity)
        self.spacing = spacing
        self.session = None
        self.last_leader = None

    @staticmethod
    def slot(leader, yaw, gap, lateral_offset):
        c, s = math.cos(yaw), math.sin(yaw)
        return (leader[0]-gap*c-lateral_offset*s,
                leader[1]-gap*s+lateral_offset*c)

    def append(self, point, session, yaw=0.0, gap=0.0, lateral_offset=0.0):
        if not finite(*point, yaw, gap, lateral_offset):
            raise ValueError('non-finite leader position')
        if self.session is not None and session != self.session:
            raise ValueError('leader restarted; realignment required')
        target = self.slot(point, yaw, gap, lateral_offset)
        if ((self.last_leader is not None and math.dist(point, self.last_leader) > 0.5) or
                (self.points and math.dist(target, self.points[-1]) > 0.5)):
            raise ValueError('leader pose discontinuity')
        self.session, self.last_leader = session, point
        # Keep a live endpoint without growing history for every DDS sample.
        if self.points and math.dist(target, self.points[-1]) < 1e-6:
            return
        if len(self.points) < 2 or math.dist(target, self.points[-2]) >= self.spacing:
            self.points.append(target)
        else:
            self.points[-1] = target

    def seed(self, own, leader, leader_yaw, session, gap, lateral_offset,
             lateral_tolerance, yaw_tolerance, column_start_gap=None):
        expected = self.slot(leader, leader_yaw, gap, lateral_offset)
        # Verify the physical spawn independently of the first target stored in the trail.
        spawn = expected if column_start_gap is None else self.slot(leader, leader_yaw, column_start_gap, 0.)
        if (not finite(*own, *leader, leader_yaw, gap, lateral_offset) or
                math.dist(own[:2], spawn) > lateral_tolerance or
                abs(wrap(leader_yaw-own[2])) > yaw_tolerance):
            raise ValueError('initial pose does not match configured starting formation')
        self.points.clear()
        self.points.append(expected)
        self.session, self.last_leader = session, leader

    def moving_reference(self, own, heading, slot_speed, max_speed, gain, curvature=0.0,
                         age=0.0):
        # Extend the slot tangent ahead of the Stanley control point.
        x, y = self.points[-1]
        ds = slot_speed * age
        mid = heading + .5*curvature*ds
        x, y = x + ds*math.cos(mid), y + ds*math.sin(mid)
        heading += curvature*ds
        c, s = math.cos(heading), math.sin(heading)
        error = (x-own[0])*c + (y-own[1])*s
        speed = max(0.0, min(max_speed, slot_speed + gain*error))
        points = list(self.points)
        for step in range(4):
            mid = heading + (step + .5)*.10*curvature
            x += .10*math.cos(mid)
            y += .10*math.sin(mid)
            points.append((x, y))
        return points, speed, error



class PathWindow:
    """Follow a contiguous arc neighbourhood, including through path crossings."""
    def __init__(self, points):
        self.points = points
        self.arc = list(accumulate((math.dist(a, b) for a, b in zip(points, points[1:])), initial=0.0))
        self.progress = 0.0

    def locate(self, xy):
        lo = max(0, bisect_right(self.arc, self.progress - .25) - 1)
        hi = min(len(self.arc), bisect_left(self.arc, self.progress + .8) + 1)
        _, cte, _, local, _ = project(self.points[lo:hi], *xy)
        self.progress = max(self.progress, self.arc[lo] + local)
        return slice(lo, hi), cte


def time_sample(times, speeds, arc, elapsed):
    """Segment, distance fraction, arc (m), velocity (m/s); constant acceleration per segment."""
    t = max(times[0], min(times[-1], elapsed))
    i = min(len(times)-2, bisect_right(times, t)-1)
    dt = t - times[i]
    v = speeds[i] + (speeds[i+1]-speeds[i]) * dt / (times[i+1]-times[i])
    ds = .5*(speeds[i]+v)*dt
    fraction = min(1.0, ds/(arc[i+1]-arc[i]))
    return i, fraction, arc[i] + fraction*(arc[i+1]-arc[i]), v


def headings(points):
    return [math.atan2(b[1]-a[1], b[0]-a[0]) for a,b in zip(points,points[1:])]


def knot_yaws(points):
    h = headings(points)
    return [h[0]] + [a+.5*wrap(b-a) for a,b in zip(h,h[1:])] + [h[-1]]


def slot_points(points, arc, yaws, start_gap, slot, transition):
    offsets = (column_transition(s, transition, start_gap, *slot)[:2] for s in arc)
    return [LeaderTrail.slot(xy,h,*offset) for xy,h,offset in zip(points,yaws,offsets)]


class SlotPreview(PathWindow):
    """Use known bend geometry, anchored on the latest measured leader in follower odom."""
    def __init__(self, route, slot, control_point):
        super().__init__(route)
        self.yaws = knot_yaws(route)
        self.targets = [LeaderTrail.slot(p,h,*slot) for p,h in zip(route,self.yaws)]
        self.slot = slot
        self.headings = knot_yaws(self.targets)
        self.front = [LeaderTrail.slot(xy,h,-control_point,0.) for xy,h in zip(self.targets,self.headings)]

    def reference(self, fleet_xy, own_leader_xy, own_leader_yaw, own_xy, leader_v, limit, gain, column_start_gap=None):
        window, _ = self.locate(fleet_xy)
        i = min(len(self.arc)-2, bisect_right(self.arc,self.progress)-1)
        ds = self.arc[i+1]-self.arc[i]
        f = (self.progress-self.arc[i])/ds
        def interpolate(values):
            a,b = values[i:i+2]
            return (a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]))
        x0,y0 = interpolate(self.points)
        rotation = own_leader_yaw - (self.yaws[i]+f*wrap(self.yaws[i+1]-self.yaws[i]))
        c,s = math.cos(rotation), math.sin(rotation)
        def anchor(xy):
            x,y = xy[0]-x0, xy[1]-y0
            return (own_leader_xy[0]+c*x-s*y, own_leader_xy[1]+s*x+c*y)
        x,y = LeaderTrail.slot(own_leader_xy,own_leader_yaw,*self.slot)
        h = rotation+self.headings[i]+f*wrap(self.headings[i+1]-self.headings[i])
        error = (x-own_xy[0])*math.cos(h)+(y-own_xy[1])*math.sin(h)
        ratio = math.dist(self.targets[i],self.targets[i+1])/ds
        if column_start_gap is not None and column_start_gap > self.slot[0] and self.progress < column_start_gap:
            # Rear car gains longitudinal position in the triangle. Reserve clearance while
            # the car ahead waits for its initially rearward slot to move forward.
            f = self.progress / column_start_gap
            limit = min(limit, max(0.,leader_v)*f*f)
        return [anchor(p) for p in self.front[window]], max(0.,min(limit,leader_v*ratio+gain*error)), error


class FormationPlan(PathWindow):
    """Time-parameterize the leader arc under all three slot and wheel limits."""
    def __init__(self, points, cruise, slots, follower_limit, wheel_limit, track,
                 lateral_accel=.30, accel=.25, brake=.25, yaw_limit=1.2, acquisition_distance=0.):
        super().__init__(points)
        ds = [b-a for a, b in zip(self.arc, self.arc[1:])]
        if len(points) < 3 or min(ds) <= 1e-6:
            raise ValueError('a rest-to-rest schedule requires at least three distinct consecutive knots')
        # Leave catch-up speed in reserve while the followers acquire their fixed slots.
        self.speeds = [min(cruise, .15) if s < acquisition_distance else cruise for s in self.arc]

        self.yaws = knot_yaws(points)
        for car, (gap, lat) in slots.items():
            linear_limit = follower_limit[car] if isinstance(follower_limit, dict) else follower_limit
            targets = [LeaderTrail.slot(p,h,gap,lat) for p,h in zip(points,self.yaws)]
            tangent = headings(targets)
            for i, length in enumerate(ds):
                ratio = math.dist(targets[i], targets[i+1]) / length
                turn = abs(wrap(tangent[i]-tangent[max(0,i-1)])) / length
                # For leader speed u, slot speed = ratio*u, yaw rate = turn*u.
                limit = .90 * min(linear_limit/max(ratio,1e-9),
                                  wheel_limit/max(ratio + .5*track*turn,1e-9),
                                  yaw_limit/max(turn,1e-9),
                                  math.sqrt(lateral_accel/max(ratio*turn,1e-9)))
                for j in (i, i+1):
                    self.speeds[j] = min(self.speeds[j], limit)
        self.speeds[0] = self.speeds[-1] = 0.0
        for i in range(len(ds)-1,-1,-1):
            self.speeds[i] = min(self.speeds[i], math.sqrt(self.speeds[i+1]**2 + 2*brake*ds[i]))
        for i, length in enumerate(ds):
            self.speeds[i+1] = min(self.speeds[i+1], math.sqrt(self.speeds[i]**2 + 2*accel*length))
        self.times = list(accumulate((2*d/(a+b) for d,a,b in zip(ds,self.speeds,self.speeds[1:])), initial=0.0))
