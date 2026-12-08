#!/usr/bin/env python3
"""ROS 1 LiDAR CBF pose controller for unicycle-model robots."""

import json
import math
from pathlib import Path
from threading import Lock

import numpy as np
import rospkg
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf
from cvxopt import matrix, solvers
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from ss_workshop.srv import ControlStatus, ControlStatusResponse


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_xy_yaw(pose):
    position, orientation = pose.position, pose.orientation
    quaternion = np.array([orientation.x, orientation.y, orientation.z, orientation.w])
    if not np.isfinite(quaternion).all() or np.linalg.norm(quaternion) < 1e-8:
        raise ValueError("Invalid pose orientation")
    result = np.array([position.x, position.y, tf.transformations.euler_from_quaternion(quaternion)[2]])
    if not np.isfinite(result).all():
        raise ValueError("Invalid pose position")
    return result


def nominal_command(pose, goal, position_tolerance, yaw_tolerance, position_gain, yaw_gain):
    displacement = goal[:2] - pose[:2]
    distance = np.linalg.norm(displacement)
    if distance <= position_tolerance:
        yaw_error = wrap_angle(goal[2] - pose[2])
        reached = abs(yaw_error) <= yaw_tolerance
        return np.array([0.0, 0.0 if reached else yaw_gain * yaw_error]), reached

    bearing_error = wrap_angle(math.atan2(displacement[1], displacement[0]) - pose[2])
    forward = position_gain * distance * max(0.0, math.cos(bearing_error))
    return np.array([forward, yaw_gain * bearing_error]), False


def barrier_constraints(points, semi_axes, gain):
    """Return A, b for A @ [forward speed, yaw rate] >= b."""
    scaled = points / semi_axes
    barrier = np.sum(scaled ** 4, axis=1) - 1
    dx, dy = (4 * scaled ** 3 / semi_axes).T
    x, y = points.T
    # A stationary world point obeys Xdot = -v + wY and Ydot = -wX.
    return np.column_stack((-dx, y * dx - x * dy)), -gain * barrier


def filter_command(nominal, points, semi_axes, gain, lower, upper):
    rows, bounds = barrier_constraints(points, semi_axes, gain)
    if not all(np.isfinite(values).all() for values in (nominal, rows, bounds)):
        return None
    limited = np.clip(nominal, lower, upper)
    if np.all(rows @ limited >= bounds):
        return limited

    identity = np.eye(2)
    try:
        solution = solvers.qp(
            matrix(2.0 * identity),
            matrix(-2.0 * nominal),
            matrix(np.vstack((-rows, identity, -identity))),
            matrix(np.concatenate((-bounds, upper, -lower))),
            options={"show_progress": False},
        )
    except (ArithmeticError, ValueError):
        return None
    if solution["status"] != "optimal" or solution["x"] is None:
        return None
    command = np.clip(np.asarray(solution["x"]).reshape(2), lower, upper)
    if not np.isfinite(command).all() or np.any(rows @ command < bounds - 1e-5):
        return None
    return command


class UnicycleCbf:
    def __init__(self):
        profile_name = rospy.get_param("~profile", "")
        config = rospy.get_param("~config", "")
        if not config:
            config = Path(rospkg.RosPack().get_path("ss_workshop")) / "config" / "unicycle_cbf.json"
        profiles = json.loads(Path(config).read_text())
        if profile_name and profile_name not in profiles:
            raise ValueError(f"Unknown profile {profile_name!r}. Choose from {', '.join(profiles)}")
        self.profile = profiles[profile_name or "husky"]
        obstacle_type = self.param("obstacle_type")
        obstacle_sources = {"pointcloud2": (PointCloud2, "points"), "scan": (LaserScan, "scan")}
        if obstacle_type not in obstacle_sources:
            raise ValueError("obstacle_type must be 'pointcloud2' or 'scan'")
        obstacle_class, default_topic = obstacle_sources[obstacle_type]
        obstacle_topic = rospy.get_param("~obstacle_topic", default_topic)

        odometry_topic = self.param("odometry_topic") if profile_name else "odometry"
        self.body_frame = self.param("body_frame")
        self.axes = np.asarray(self.param("semi_axes"), dtype=float)
        self.self_filter = np.asarray(self.param("self_filter_half_extents"), dtype=float)
        if any(values.shape != (2,) or not np.all(np.isfinite(values) & (values > 0))
               for values in (self.axes, self.self_filter)):
            raise ValueError("semi_axes and self_filter_half_extents need two positive finite values")
        self.height = np.asarray(rospy.get_param("~height_crop", [0.05, 0.90]), dtype=float)
        if self.height.shape != (2,) or not np.isfinite(self.height).all() or self.height[0] >= self.height[1]:
            raise ValueError("height_crop needs two increasing finite values")

        self.range = self.positive_param("range_limit", 4.0)
        self.gain = self.positive_param("barrier_gain", 2.0)
        self.rate = self.positive_param("rate_hz", 10.0)
        self.timeout = self.positive_param("input_timeout", 0.5)
        self.position_gain = self.positive_param("position_gain", 0.5)
        self.yaw_gain = self.positive_param("yaw_gain", 1.0)
        self.position_tolerance = self.positive_param("position_tolerance", 0.15)
        self.yaw_tolerance = self.positive_param("yaw_tolerance", 0.08)
        self.upper = np.array([self.positive_param("max_forward_speed", 0.35),
                               self.positive_param("max_yaw_rate", 0.5)])
        reverse = float(rospy.get_param("~max_reverse_speed", 0.0))
        if not math.isfinite(reverse) or reverse < 0:
            raise ValueError("max_reverse_speed must be finite and nonnegative")
        self.lower = np.array([-reverse, -self.upper[1]])

        self.lock = Lock()
        self.goal = self.odometry = self.obstacles = None
        self.stopped = False
        self.status = self.stall_count = 0
        self.tf = tf.TransformListener()
        self.velocity_pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.marker_pub = (
            rospy.Publisher("unicycle_cbf_footprint", Marker, queue_size=1)
            if rospy.get_param("~viz", True) else None
        )
        self.subscribers = [
            rospy.Subscriber(odometry_topic, Odometry, self.on_odometry, queue_size=1),
            rospy.Subscriber(obstacle_topic, obstacle_class, self.on_obstacles, queue_size=1),
            rospy.Subscriber("command/pose", PoseStamped, self.on_goal, queue_size=1),
            rospy.Subscriber("stop", String, self.on_stop, queue_size=1),
        ]
        self.status_service = rospy.Service("control_status", ControlStatus, self.on_status)
        rospy.on_shutdown(lambda: self.velocity_pub.publish(Twist()))

    def param(self, name, default=None):
        return rospy.get_param("~" + name, self.profile.get(name, default))

    def positive_param(self, name, default):
        value = float(self.param(name, default))
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def on_odometry(self, message):
        try:
            if message.child_frame_id != self.body_frame or not message.header.frame_id:
                raise ValueError("Odometry must describe the configured body frame")
            odometry = message.header, pose_xy_yaw(message.pose.pose)
        except ValueError as error:
            rospy.logwarn_throttle(2.0, str(error))
            odometry = None
        with self.lock:
            self.odometry = odometry

    def on_obstacles(self, message):
        with self.lock:
            self.obstacles = message

    def on_goal(self, message):
        try:
            goal = pose_xy_yaw(message.pose)
        except ValueError as error:
            rospy.logwarn_throttle(2.0, str(error))
            return
        with self.lock:
            if self.goal is not None and self.goal[0] == message.header.frame_id:
                previous = self.goal[1]
                if (np.linalg.norm(previous[:2] - goal[:2]) < 0.01
                        and abs(wrap_angle(previous[2] - goal[2])) < 0.01):
                    return
            self.goal = message.header.frame_id, goal
            self.status = self.stall_count = 0

    def on_stop(self, message):
        with self.lock:
            self.stopped = bool(message.data)
            if self.stopped:
                self.stall_count = 0
                self.velocity_pub.publish(Twist())

    def on_status(self, _request):
        with self.lock:
            return ControlStatusResponse(status=self.status)

    def fresh(self, stamp, now):
        return stamp != rospy.Time(0) and 0 <= (now - stamp).to_sec() <= self.timeout

    def obstacle_points(self, message, fixed_frame, now):
        is_scan = isinstance(message, LaserScan)
        if is_scan:
            if (not all(math.isfinite(value) for value in (message.angle_min, message.angle_increment,
                                                            message.range_min, message.range_max))
                    or message.angle_increment == 0 or not 0 <= message.range_min < message.range_max):
                raise ValueError("Invalid LaserScan angles or range limits")
            ranges = np.asarray(message.ranges, dtype=float)
            valid = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
            # Positive infinity conventionally reports an unobstructed ray.
            if not (valid | np.isposinf(ranges)).any():
                raise ValueError("LaserScan has no valid returns or clear rays")
            angles = message.angle_min + np.flatnonzero(valid) * message.angle_increment
            distances = ranges[valid]
            xyz = np.column_stack((distances * np.cos(angles), distances * np.sin(angles),
                                   np.zeros_like(distances)))
        else:
            xyz = np.asarray(
                list(pc2.read_points(message, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=float,
            ).reshape(-1, 3)
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if not len(xyz):
                raise ValueError("Point cloud has no finite XYZ samples")

        # Use odometry as the fixed frame to compensate for motion since capture.
        transform = self.body_frame, now, message.header.frame_id, message.header.stamp, fixed_frame
        # A scan can arrive just before the odometry TF sample that brackets it.
        self.tf.waitForTransformFull(*transform, rospy.Duration(0.05))
        translation, quaternion = self.tf.lookupTransformFull(*transform)
        rotation = tf.transformations.quaternion_matrix(quaternion)[:3, :3]
        points = xyz @ rotation.T + translation
        xy, z = points[:, :2], points[:, 2]
        keep = (
            (np.abs(xy) > self.self_filter).any(axis=1)
            & (np.sum(xy ** 2, axis=1) <= self.range ** 2)
        )
        if not is_scan:
            keep &= (z >= self.height[0]) & (z <= self.height[1])
        return xy[keep]

    def step(self):
        with self.lock:
            odometry, goal, obstacles, stopped = self.odometry, self.goal, self.obstacles, self.stopped

        command = None
        reached = False
        now = rospy.Time.now()
        if (not stopped and goal is not None and odometry is not None and obstacles is not None
                and self.fresh(odometry[0].stamp, now) and self.fresh(obstacles.header.stamp, now)):
            header, pose = odometry
            try:
                if goal[0] and goal[0] != header.frame_id:
                    raise ValueError(f"Goal frame must match odometry frame {header.frame_id!r}")
                # Use the latest odometry stamp so the target transform already exists.
                points = self.obstacle_points(obstacles, header.frame_id, header.stamp)
                nominal, reached = nominal_command(
                    pose, goal[1], self.position_tolerance, self.yaw_tolerance,
                    self.position_gain, self.yaw_gain,
                )
                command = filter_command(nominal, points, self.axes, self.gain, self.lower, self.upper)
                if command is None:
                    inside = np.count_nonzero(np.sum((points / self.axes) ** 4, axis=1) < 1)
                    rospy.logwarn_throttle(
                        2.0, f"Unicycle CBF could not produce a feasible command "
                        f"({inside} of {len(points)} obstacle points inside the safety footprint)",
                    )
            except (tf.Exception, ValueError, AssertionError, IndexError, TypeError) as error:
                rospy.logwarn_throttle(2.0, f"Unicycle CBF input unavailable: {error}")

        with self.lock:
            if self.stopped or stopped or goal is not self.goal:
                command = None
            twist = Twist()
            if command is None:
                self.stall_count = 0
            else:
                twist.linear.x, twist.angular.z = map(float, command)
                if reached and np.all(np.abs(command) < 0.01):
                    self.status = 1
                    self.stall_count = 0
                elif np.all(np.abs(command) < 0.01):
                    self.stall_count += 1
                    if self.stall_count >= self.rate:
                        self.status = 2
                else:
                    self.status = self.stall_count = 0
            self.velocity_pub.publish(twist)
        if self.marker_pub is not None:
            self.publish_footprint(now)

    def publish_footprint(self, stamp):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.body_frame
        marker.ns = "unicycle_cbf_footprint"
        marker.type = Marker.LINE_STRIP
        marker.frame_locked = True
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.025
        marker.color.g = marker.color.a = 1.0
        angles = np.linspace(0, 2 * math.pi, 101)
        unit = np.column_stack((np.cos(angles), np.sin(angles)))
        outline = np.sign(unit) * np.sqrt(np.abs(unit)) * self.axes
        marker.points = [Point(float(x), float(y), 0.0) for x, y in outline]
        self.marker_pub.publish(marker)

    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("unicycle_cbf")
    try:
        UnicycleCbf().run()
    except rospy.ROSInterruptException:
        pass
