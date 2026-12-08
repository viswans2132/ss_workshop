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
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker

from ss_workshop.srv import ControlStatus, ControlStatusResponse


DOWNSAMPLED_CLOUD_FIELDS = [
    PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
    for index, name in enumerate(("x", "y", "z", "distance"))
] + [PointField(name="rgb", offset=16, datatype=PointField.UINT32, count=1)]


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_xy_yaw(pose, *, default_yaw=None):
    position, orientation = pose.position, pose.orientation
    quaternion = np.array([orientation.x, orientation.y, orientation.z, orientation.w])
    norm = np.linalg.norm(quaternion)
    if default_yaw is not None and not math.isclose(norm, 1.0, abs_tol=1e-3):
        yaw = default_yaw
    elif not math.isfinite(norm) or norm < 1e-8:
        raise ValueError("Invalid pose orientation")
    else:
        yaw = tf.transformations.euler_from_quaternion(quaternion)[2]
    result = np.array([position.x, position.y, yaw])
    if not np.isfinite(result).all():
        raise ValueError("Invalid pose position")
    return result


def nominal_command(pose, goal, position_tolerance, yaw_tolerance, position_gain, yaw_gain,
                    allow_reverse=False):
    displacement = goal[:2] - pose[:2]
    distance = np.linalg.norm(displacement)
    if distance <= position_tolerance:
        yaw_error = wrap_angle(goal[2] - pose[2])
        reached = abs(yaw_error) <= yaw_tolerance
        return np.array([0.0, 0.0 if reached else yaw_gain * yaw_error]), reached

    heading = math.atan2(displacement[1], displacement[0])
    return heading_command(pose[2], heading, position_gain * distance, yaw_gain, allow_reverse), False


def heading_command(yaw, heading, speed, yaw_gain, allow_reverse):
    bearing_error = wrap_angle(heading - yaw)
    direction = 1.0
    if allow_reverse and abs(bearing_error) > math.pi / 2:
        # Use the rear of the robot when it needs less turning.
        bearing_error -= math.copysign(math.pi, bearing_error)
        direction = -1.0
    linear_speed = direction * speed * max(0.0, math.cos(bearing_error))
    return np.array([linear_speed, yaw_gain * bearing_error])


def recovery_heading(pose, goal, points, distance):
    """Choose an outgoing travel direction from the closest obstacle."""
    closest = points[np.argmin(np.sum(points ** 2, axis=1))]
    obstacle_bearing = math.atan2(closest[1], closest[0])
    frontal = math.cos(obstacle_bearing)
    if frontal <= -math.sin(math.radians(15)):
        return pose[2]
    # Start with the two obstacle tangents, then point outward. Head-on
    # obstacles get a larger departure from the tangent than side obstacles.
    separation = math.radians(105 + 30 * max(0.0, frontal))
    bearings = np.array([wrap_angle(obstacle_bearing - separation),
                         wrap_angle(obstacle_bearing + separation)])
    body_targets = distance * np.column_stack((np.cos(bearings), np.sin(bearings)))
    clearance = np.min(np.linalg.norm(points[:, None] - body_targets, axis=2), axis=0)
    headings = bearings + pose[2]
    targets = pose[:2] + distance * np.column_stack((np.cos(headings), np.sin(headings)))
    goal_distance = np.linalg.norm(targets - goal[:2], axis=1)
    scores = clearance - 0.25 * distance * np.abs(bearings)
    index = max(range(2), key=lambda i: (scores[i], -goal_distance[i]))
    return wrap_angle(headings[index])


def recovery_command(yaw, heading, speed, yaw_gain, lower, upper, min_turn_radius):
    command = heading_command(yaw, heading, speed, yaw_gain, lower[0] < 0)
    turning_in_place = abs(command[1] / yaw_gain) > math.pi / 4
    command = np.clip(command, lower, upper)
    if turning_in_place:
        command[0] = 0.0
    else:
        yaw_limit = abs(command[0]) / min_turn_radius
        command[1] = np.clip(command[1], -yaw_limit, yaw_limit)
    return command


def barrier_constraints(points, semi_axes, gain, exponent=4, mode="per_point", sharpness=8.0,
                        *, footprint_offset=(0.0, 0.0)):
    """Return A, b for A @ [forward speed, yaw rate] >= b."""
    scaled = (points - footprint_offset) / semi_axes
    barrier = np.sum(scaled ** exponent, axis=1) - 1
    dx, dy = (exponent * scaled ** (exponent - 1) / semi_axes).T
    x, y = points.T
    # Obstacle motion uses axle-relative coordinates, even when the footprint is offset.
    # A stationary world point obeys Xdot = -v + wY and Ydot = -wX.
    rows = np.column_stack((-dx, y * dx - x * dy))
    if mode == "per_point" or not len(points):
        return rows, -gain * barrier

    # The unnormalized soft minimum is a lower bound on every point barrier.
    minimum = np.min(barrier)
    weights = np.exp(-sharpness * (barrier - minimum))
    total = weights.sum()
    composite = minimum - np.log(total) / sharpness
    return ((weights / total) @ rows)[None, :], np.array([-gain * composite])


def limit_command(command, lower, upper):
    """Apply yaw-rate and then signed linear speed limits with common scaling."""
    limited = command.copy()
    # Solver roundoff at zero forward speed must not erase a valid in-place turn.
    if lower[0] == 0.0 and -1e-8 <= limited[0] < 0.0:
        limited[0] = 0.0
    for axis in (1, 0):
        value = limited[axis]
        clipped = np.clip(value, lower[axis], upper[axis])
        if clipped != value:
            # Scale both inputs together so commanded curvature is preserved.
            limited *= clipped / value
    return limited


def downsample_obstacles(points, semi_axes, exponent, voxel_size, band_range,
                         *, footprint_offset=(0.0, 0.0)):
    """Keep the lowest-barrier return in each range-dependent cell."""
    if not len(points):
        return points

    ranges = np.linalg.norm(points, axis=1)
    bands = np.floor(np.log2(np.maximum(1.0, ranges / band_range)))
    widths = voxel_size * np.exp2(bands)
    cells = np.column_stack((bands, np.floor(points / widths[:, None])))
    barrier = np.sum(((points - footprint_offset) / semi_axes) ** exponent, axis=1) - 1
    order = np.argsort(barrier, kind="stable")
    _, first = np.unique(cells[order], axis=0, return_index=True)
    return points[order[first]]


def filter_command(nominal, points, semi_axes, gain, lower, upper, *, exponent=4,
                   mode="per_point", sharpness=8.0, yaw_scale=1.0, footprint_offset=(0.0, 0.0)):
    rows, bounds = barrier_constraints(
        points, semi_axes, gain, exponent, mode, sharpness, footprint_offset=footprint_offset,
    )
    if not all(np.isfinite(values).all() for values in (nominal, rows, bounds)):
        return None
    if np.all(rows @ nominal >= bounds):
        return limit_command(nominal, lower, upper)

    # In NID coordinates the body-aligned virtual velocity is [v, lookahead * omega].
    input_scale = np.array([1.0, yaw_scale])
    try:
        solution = solvers.qp(
            matrix(2.0 * np.eye(2)),
            matrix(-2.0 * nominal * input_scale),
            matrix(-rows / input_scale),
            matrix(-bounds),
            options={"show_progress": False},
        )
    except (ArithmeticError, ValueError):
        return None
    if solution["status"] != "optimal" or solution["x"] is None:
        return None
    command = np.asarray(solution["x"]).reshape(2) / input_scale
    if not np.isfinite(command).all():
        return None
    return limit_command(command, lower, upper)


class UnicycleCbf:
    default_speed_limits = {}
    yaw_scale = 1.0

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
        if obstacle_type == self.profile.get("obstacle_type"):
            default_topic = self.profile.get("obstacle_topic", default_topic)
        obstacle_topic = rospy.get_param("~obstacle_topic", default_topic)

        odometry_topic = self.param("odometry_topic") if profile_name else "odometry"
        self.body_frame = self.param("body_frame")
        shape = self.param("shape", "power4")
        exponents = {"circular": 2, "power2": 2, "power4": 4}
        if shape not in exponents:
            raise ValueError("shape must be 'circular', 'power2', or 'power4'")
        self.exponent = exponents[shape]
        self.mode = self.param("mode", "per_point")
        if self.mode not in ("per_point", "composite"):
            raise ValueError("mode must be 'per_point' or 'composite'")
        self.composite_sharpness = self.positive_param("composite_sharpness", 8.0)
        if shape == "circular":
            self.axes = np.full(2, self.positive_param("circular_radius", 0.94))
        else:
            self.axes = np.asarray(self.param("semi_axes"), dtype=float)
        self.footprint_offset = np.asarray(self.param("footprint_offset", [0.0, 0.0]), dtype=float)
        if self.footprint_offset.shape != (2,) or not np.isfinite(self.footprint_offset).all():
            raise ValueError("footprint_offset needs two finite values")
        self.self_filter = np.asarray(self.param("self_filter_half_extents"), dtype=float)
        if any(values.shape != (2,) or not np.all(np.isfinite(values) & (values > 0))
               for values in (self.axes, self.self_filter)):
            raise ValueError("semi_axes and self_filter_half_extents need two positive finite values")
        self.height = np.asarray(self.param("height_crop", [0.05, 0.90]), dtype=float)
        if self.height.shape != (2,) or not np.isfinite(self.height).all() or self.height[0] >= self.height[1]:
            raise ValueError("height_crop needs two increasing finite values")

        self.range = self.positive_param("range_limit", 4.0)
        self.voxel_size = self.positive_param("voxel_size", self.param("viz_voxel_size", 0.05))
        self.voxel_band_range = self.positive_param(
            "voxel_band_range", self.param("keep_full_range", self.param("viz_keep_full_range", 0.60)),
        )
        self.gain = self.positive_param("barrier_gain", 2.0)
        self.rate = self.positive_param("rate_hz", 10.0)
        self.timeout = self.positive_param("input_timeout", 0.5)
        self.position_gain = self.positive_param("position_gain", 0.5)
        self.yaw_gain = self.positive_param("yaw_gain", 1.0)
        self.position_tolerance = self.positive_param("position_tolerance", 0.15)
        self.yaw_tolerance = self.positive_param("yaw_tolerance", 0.08)
        self.deadlock_recovery_enabled = self.param("deadlock_recovery_enabled", True)
        self.deadlock_min_goal_distance = self.positive_param("deadlock_min_goal_distance", 0.30)
        self.deadlock_recovery_distance = self.positive_param("deadlock_recovery_distance", 0.30)
        self.deadlock_recovery_speed = self.positive_param("deadlock_recovery_speed", 0.10)
        self.deadlock_min_turn_radius = self.positive_param("deadlock_min_turn_radius", 0.20)
        self.deadlock_recovery_timeout = self.positive_param("deadlock_recovery_timeout", 5.0)
        self.upper = np.array([self.positive_param("max_forward_speed", 0.35),
                               self.positive_param("max_yaw_rate", 0.5)])
        reverse = float(self.param("max_reverse_speed", 0.0))
        if not math.isfinite(reverse) or reverse < 0:
            raise ValueError("max_reverse_speed must be finite and nonnegative")
        self.lower = np.array([-reverse, -self.upper[1]])

        self.lock = Lock()
        self.goal = self.odometry = self.obstacles = None
        self.recovery = None
        self.stopped = False
        self.status = self.stall_count = 0
        self.tf = tf.TransformListener()
        self.velocity_pub = rospy.Publisher(self.param("velocity_topic", "cmd_vel"), Twist, queue_size=1)
        self.marker_pub = self.downsampled_pub = None
        if self.param("viz", True):
            from matplotlib.cm import magma_r

            self.distance_colormap = magma_r
            self.marker_pub = rospy.Publisher("unicycle_cbf_footprint", Marker, queue_size=8)
            self.downsampled_pub = rospy.Publisher(
                "unicycle_cbf/downsampled_points", PointCloud2, queue_size=1,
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
        default = self.default_speed_limits.get(name, self.profile.get(name, default))
        return rospy.get_param("~" + name, default)

    def nominal_control(self, pose, goal):
        return nominal_command(
            pose, goal, self.position_tolerance, self.yaw_tolerance,
            self.position_gain, self.yaw_gain, allow_reverse=self.lower[0] < 0,
        )

    def filtered_control(self, nominal, points):
        return filter_command(
            nominal, points, self.axes, self.gain, self.lower, self.upper,
            exponent=self.exponent, mode=self.mode, sharpness=self.composite_sharpness,
            yaw_scale=self.yaw_scale,
            footprint_offset=self.footprint_offset,
        )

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
            goal = pose_xy_yaw(message.pose, default_yaw=0.0)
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
            self.recovery = None
            self.status = self.stall_count = 0

    def on_stop(self, message):
        with self.lock:
            self.stopped = bool(message.data)
            if self.stopped:
                self.recovery = None
                self.stall_count = 0
                self.velocity_pub.publish(Twist())

    def on_status(self, _request):
        with self.lock:
            return ControlStatusResponse(status=self.status)

    def fresh(self, stamp, now):
        return stamp != rospy.Time(0) and 0 <= (now - stamp).to_sec() <= self.timeout

    def obstacle_points(self, message, fixed_frame, now):
        if not message.header.frame_id.strip().strip("/"):
            raise ValueError("Obstacle message needs a nonempty header.frame_id")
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
            (np.abs(xy - self.footprint_offset) > self.self_filter).any(axis=1)
            & (np.sum(xy ** 2, axis=1) <= self.range ** 2)
        )
        if not is_scan:
            keep &= (z >= self.height[0]) & (z <= self.height[1])
        return xy[keep]

    def step(self):
        with self.lock:
            odometry, goal, obstacles, stopped = self.odometry, self.goal, self.obstacles, self.stopped
            recovery = previous_recovery = self.recovery

        nominal = command = None
        observed_points = None
        reached = False
        now = rospy.Time.now()
        tracking = not stopped and goal is not None
        if ((tracking or self.downsampled_pub is not None)
                and odometry is not None and obstacles is not None
                and self.fresh(odometry[0].stamp, now) and self.fresh(obstacles.header.stamp, now)):
            header, pose = odometry
            points = None
            try:
                # Use the latest odometry stamp so the target transform already exists.
                observed_points = self.obstacle_points(obstacles, header.frame_id, header.stamp)
                points = downsample_obstacles(
                    observed_points, self.axes, self.exponent, self.voxel_size, self.voxel_band_range,
                    footprint_offset=self.footprint_offset,
                )
            except (tf.Exception, ValueError, AssertionError, IndexError, TypeError) as error:
                rospy.logwarn_throttle(2.0, f"Unicycle CBF input unavailable: {error}")
            if points is not None and self.downsampled_pub is not None:
                self.publish_downsampled_points(points, header.stamp)
            if tracking and goal[0] and goal[0] != header.frame_id:
                rospy.logwarn_throttle(2.0, f"Goal frame must match odometry frame {header.frame_id!r}")
            elif tracking and points is not None:
                if recovery is not None:
                    heading, start, deadline = recovery
                    if now >= deadline or np.linalg.norm(pose[:2] - start) >= self.deadlock_recovery_distance:
                        recovery = None
                if recovery is None:
                    nominal, reached = self.nominal_control(pose, goal[1])
                    nominal = np.clip(nominal, self.lower, self.upper)
                    command = self.filtered_control(nominal, points)
                    if command is None:
                        scaled = (observed_points - self.footprint_offset) / self.axes
                        if np.any(np.sum(scaled ** self.exponent, axis=1) < 1.0):
                            # Count failed solves with a footprint intrusion as stalled motion.
                            command = np.zeros(2)
                else:
                    command = nominal = recovery_command(
                        pose[2], heading, self.deadlock_recovery_speed, self.yaw_gain,
                        self.lower, self.upper, self.deadlock_min_turn_radius,
                    )

        with self.lock:
            if self.stopped or stopped or goal is not self.goal or previous_recovery is not self.recovery:
                nominal = command = None
            twist = Twist()
            if command is None:
                self.recovery = None
                self.stall_count = 0
            else:
                if previous_recovery is not recovery:
                    self.stall_count = 0
                twist.linear.x, twist.angular.z = map(float, command)
                if reached and recovery is None and np.all(np.abs(command) < 0.01):
                    self.status = 1
                    self.stall_count = 0
                elif np.all(np.abs(command) < 0.01):
                    self.stall_count += 1
                    if self.stall_count >= self.rate:
                        self.status = 2
                        if (self.deadlock_recovery_enabled and recovery is None
                                and np.any(np.abs(nominal) >= 0.01)
                                and np.linalg.norm(goal[1][:2] - pose[:2]) > self.deadlock_min_goal_distance
                                and len(observed_points)):
                            heading = recovery_heading(pose, goal[1], observed_points,
                                                       self.deadlock_recovery_distance)
                            recovery = heading, pose[:2].copy(), now + rospy.Duration(self.deadlock_recovery_timeout)
                            self.stall_count = 0
                            rospy.loginfo("Unicycle CBF recovery heading: %.1f degrees in %s",
                                          math.degrees(heading), header.frame_id)
                else:
                    self.status = self.stall_count = 0
                self.recovery = recovery
            self.velocity_pub.publish(twist)
        if self.marker_pub is not None:
            self.publish_footprint(now)
            self.publish_control_arrows(now, nominal, command)
            self.publish_goal_marker(goal, odometry)

    def publish_goal_marker(self, goal, odometry):
        marker = Marker()
        marker.header.frame_id = self.body_frame
        marker.ns = "unicycle_cbf_goal"
        marker.type = Marker.ARROW
        marker.pose.orientation.w = 1.0
        if goal is None or odometry is None or (goal[0] and goal[0] != odometry[0].frame_id):
            marker.action = Marker.DELETE
        else:
            marker.header.frame_id = odometry[0].frame_id
            x, y, yaw = goal[1]
            marker.pose.position = Point(x, y, 0.02)
            marker.pose.orientation.z = math.sin(yaw / 2)
            marker.pose.orientation.w = math.cos(yaw / 2)
            marker.scale.x, marker.scale.y, marker.scale.z = 0.25, 0.04, 0.04
            marker.color.r, marker.color.g, marker.color.a = 1.0, 0.86, 1.0
        self.marker_pub.publish(marker)

    def publish_downsampled_points(self, xy, stamp):
        distance = np.linalg.norm(xy, axis=1)
        colors = self.distance_colormap(distance / self.range, bytes=True)
        red, green, blue = colors[:, :3].astype(np.uint32).T
        rgb = (red << 16) | (green << 8) | blue
        samples = [(x, y, 0.0, radius, int(color))
                   for (x, y), radius, color in zip(xy, distance, rgb)]
        header = Header(stamp=stamp, frame_id=self.body_frame)
        self.downsampled_pub.publish(pc2.create_cloud(header, DOWNSAMPLED_CLOUD_FIELDS, samples))

    def publish_control_arrows(self, stamp, nominal, command):
        for namespace, control, color, height in (
            ("cbf_nominal_velocity", nominal, (0.2, 0.6, 1.0), 0.06),
            ("cbf_command_velocity", command, (0.85, 0.0, 0.70), 0.11),
        ):
            arrow = Marker()
            arrow.header = Header(stamp=stamp, frame_id=self.body_frame)
            arrow.ns = namespace
            arrow.type = Marker.ARROW
            arrow.pose.orientation.w = 1.0
            arrow.frame_locked = True
            arrow.lifetime = rospy.Duration(3.0 / self.rate)
            arrow.color.r, arrow.color.g, arrow.color.b = color
            arrow.color.a = 1.0
            if control is None or abs(control[0]) < 1e-6:
                arrow.action = Marker.DELETE
            else:
                # Endpoint after one second at constant forward speed and yaw rate.
                forward, yaw_rate = control
                half_turn = yaw_rate / 2.0
                travel = forward * np.sinc(half_turn / math.pi)
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.02, 0.04, 0.07
                arrow.points = [
                    Point(0.0, 0.0, height),
                    Point(travel * math.cos(half_turn), travel * math.sin(half_turn), height),
                ]
            self.marker_pub.publish(arrow)

    def publish_footprint(self, stamp):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.body_frame
        marker.ns = "unicycle_cbf_footprint"
        marker.type = Marker.LINE_STRIP
        marker.frame_locked = True
        marker.pose.position.x, marker.pose.position.y = map(float, self.footprint_offset)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.025
        marker.color.g = marker.color.a = 1.0
        angles = np.linspace(0, 2 * math.pi, 101)
        unit = np.column_stack((np.cos(angles), np.sin(angles)))
        outline = np.sign(unit) * np.abs(unit) ** (2.0 / self.exponent) * self.axes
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
