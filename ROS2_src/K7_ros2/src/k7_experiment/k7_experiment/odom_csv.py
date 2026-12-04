"""CSV format shared by the onboard logger and the simulation mission."""
import csv
import math


class OdomCSV:
    def __init__(self, path):
        self.file = path.open('w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['stamp', 'x', 'y', 'yaw', 'v'])

    def record(self, msg):
        p, q = msg.pose.pose, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.writer.writerow([stamp(msg), p.position.x, p.position.y, yaw, msg.twist.twist.linear.x])
        self.file.flush()


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def write_reference(path, msg):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['start_stamp', 'speed', 'x', 'y'])
        w.writerows((stamp(msg), msg.speed_limit, p.pose.position.x, p.pose.position.y)
                    for p in msg.path.poses)
