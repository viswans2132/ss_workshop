#!/usr/bin/env python3
"""ROS 1 3D UAV pose controller with CVXOPT, for locally level ground.

Run with rosrun ss_workshop uav_cbf.py _robot:=pelican _shape:=power4
_mode:=per_point. The custom profile requires ~dimensions (full X/Y/Z lengths
in metres). ~min_ground_clearance is the minimum altitude of the odometry origin above
the detected ground. Velocity commands are expressed in the odometry frame.
"""

import math
import struct
from threading import RLock

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
from cvxopt import matrix, solvers
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64, Header, String
from tf.transformations import euler_from_quaternion, quaternion_matrix

from ss_workshop.srv import ControlStatus, ControlStatusResponse


# Pelican rotor span from pelican_laser.xacro. The height is a starting
# estimate for the mounting hardware and must be tuned for the actual UAV.
DIMENSIONS = {"pelican": [0.676, 0.676, 0.30]}
SHAPES = {"circular": 2, "elliptical": 2, "power2": 2, "power4": 4}


def positive_param(name, default):
    value = float(rospy.get_param("~" + name, default))
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def positive_vector(name, default, length):
    value = np.asarray(rospy.get_param("~" + name, default), dtype=float)
    if value.shape != (length,) or not np.all(np.isfinite(value) & (value > 0.0)):
        raise ValueError(f"{name} must contain {length} finite positive numbers")
    return value


def ground_height(points, position, radius, cell_size, tolerance, min_cells):
    """Find the lowest supported level among local XY cell minima."""
    nearby = points[
        (np.linalg.norm(points[:, :2] - position[:2], axis=1) <= radius)
        & (points[:, 2] <= position[2])
    ]
    if len(nearby) < min_cells:
        return None

    # Count distinct horizontal cells so a dense return from one object
    # or a few low outliers cannot establish the ground height.
    order = np.argsort(nearby[:, 2])
    cells = np.floor((nearby[order, :2] - position[:2]) / cell_size)
    _, minima = np.unique(cells, axis=0, return_index=True)
    heights = np.sort(nearby[order[minima], 2])
    ends = np.searchsorted(heights, heights + tolerance, side="right")
    supported = np.flatnonzero(ends - np.arange(len(heights)) >= min_cells)
    if not len(supported):
        return None
    start = supported[0]
    return float(np.median(heights[start:ends[start]]))


def yaw_rotation(yaw):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def barrier_constraints(points, axes, exponent, gain, mode, sharpness):
    """Return A, b for A @ [vx, vy, vz, yaw_rate] >= b in yaw-aligned axes."""
    if not len(points):
        return np.empty((0, 4)), np.empty(0)
    scaled = points / axes
    h = np.sum(scaled ** exponent, axis=1) - 1.0
    gradient = exponent * scaled ** (exponent - 1) / axes
    # A stationary world point obeys q_dot = -v - yaw_rate * (ez × q).
    yaw = points[:, 1] * gradient[:, 0] - points[:, 0] * gradient[:, 1]
    rows = np.column_stack((-gradient, yaw))
    if mode == "per_point":
        return rows, -gain * h

    # The unnormalized soft minimum lower-bounds every point barrier.
    minimum = np.min(h)
    weights = np.exp(-sharpness * (h - minimum))
    total = weights.sum()
    composite = minimum - np.log(total) / sharpness
    return ((weights / total) @ rows)[None, :], np.array([-gain * composite])


def filter_command(nominal, rows, bounds, limits, z, floor, altitude_gain):
    """Solve the obstacle, altitude and actuator inequalities together."""
    identity = np.eye(4)
    if floor is not None:
        # If already below the floor, ask for at most the allowed climb rate.
        min_vertical_speed = min(altitude_gain * (floor - z), limits[2])
        rows = np.vstack((rows, [0.0, 0.0, 1.0, 0.0]))
        bounds = np.append(bounds, min_vertical_speed)
    rows = np.vstack((rows, identity, -identity))
    bounds = np.concatenate((bounds, -limits, -limits))
    if not all(np.isfinite(values).all() for values in (rows, bounds, nominal)):
        return None
    if np.all(rows @ nominal >= bounds):
        return nominal
    try:
        solution = solvers.qp(
            matrix(2.0 * identity), matrix(-2.0 * nominal),
            matrix(-rows), matrix(-bounds), options={"show_progress": False},
        )
    except (ArithmeticError, ValueError):
        return None
    if solution["status"] != "optimal" or solution["x"] is None:
        return None
    command = np.asarray(solution["x"]).reshape(4)
    if not np.isfinite(command).all() or np.any(rows @ command < bounds - 1e-6):
        return None
    return command


def pose_components(pose):
    p, q = pose.position, pose.orientation
    position = np.array([p.x, p.y, p.z])
    quaternion = np.array([q.x, q.y, q.z, q.w])
    if not (np.isfinite(position).all() and np.isfinite(quaternion).all()
            and np.linalg.norm(quaternion) > 1e-8):
        raise ValueError("Invalid pose")
    return position, euler_from_quaternion(quaternion)[2]


class UavCbf:
    def __init__(self):
        robot = rospy.get_param("~robot", rospy.get_param("~profile", "pelican"))
        if robot not in (*DIMENSIONS, "custom"):
            raise ValueError("robot must be pelican or custom")
        dimensions = positive_vector("dimensions", DIMENSIONS.get(robot, []), 3)
        shape = rospy.get_param("~shape", "power4")
        if shape not in SHAPES:
            raise ValueError("shape must be circular, elliptical, power2, or power4")
        self.exponent = SHAPES[shape]
        self.mode = rospy.get_param("~mode", "per_point")
        if self.mode not in ("per_point", "composite"):
            raise ValueError("mode must be per_point or composite")
        margin = positive_param("obstacle_margin", 0.15)
        self.axes = dimensions / 2.0 + margin
        if shape == "circular":
            self.axes[:] = self.axes.max()
        self.self_filter = positive_vector("self_filter_half_extents", (dimensions / 2.0).tolist(), 3)

        self.clearance = positive_param("min_ground_clearance", rospy.get_param("~clearance", 0.40))
        fixed_ground = rospy.get_param("~fixed_ground_height", None)
        self.fixed_ground = None if fixed_ground is None else float(fixed_ground)
        if self.fixed_ground is not None and not math.isfinite(self.fixed_ground):
            raise ValueError("fixed_ground_height must be finite")
        self.ground_radius = positive_param("ground_radius", 2.0)
        self.ground_cell = positive_param("ground_cell_size", 0.25)
        self.ground_tolerance = positive_param("ground_tolerance", 0.04)
        self.ground_cells = rospy.get_param("~ground_min_cells", 6)
        if not isinstance(self.ground_cells, int) or self.ground_cells < 3:
            raise ValueError("ground_min_cells must be an integer of at least three")
        self.range = positive_param("range_limit", 4.5)
        self.voxel = positive_param("obstacle_voxel_size", 0.15)
        self.gain = positive_param("barrier_gain", 1.0)
        self.altitude_gain = positive_param("altitude_gain", 1.0)
        self.sharpness = positive_param("composite_sharpness", 8.0)
        self.rate = positive_param("rate_hz", 20.0)
        self.timeout = positive_param("input_timeout", 0.5)
        self.position_gain = positive_vector("position_gain", [0.8, 0.8, 1.5], 3)
        self.yaw_gain = positive_param("yaw_gain", 2.3)
        self.limits = positive_vector("command_limits", [0.5, 0.5, 0.5, 0.6], 4)
        self.position_tolerance = positive_param("position_tolerance", 0.10)
        self.yaw_tolerance = positive_param("yaw_tolerance", 0.08)

        self.lock = RLock()
        self.odometry = self.cloud = self.goal = None
        self.stopped = False
        self.status = 0
        self.ground_available = None
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        namespace = rospy.get_param("~namespace", robot if robot != "custom" else "").strip("/")

        def topic(parameter, default, legacy=None):
            if legacy is not None:
                default = rospy.get_param("~" + legacy, default)
            name = rospy.get_param("~" + parameter, default)
            if name.startswith(("/", "~")):
                return name
            return f"/{namespace}/{name}" if namespace else f"/{name}"

        self.velocity_pub = rospy.Publisher(topic("velocity_topic", "vel_msg"), TwistStamped, queue_size=1)
        self.ground_pub = rospy.Publisher("~ground_height", Float64, queue_size=1)
        self.obstacle_pub = (rospy.Publisher("~obstacle_points", PointCloud2, queue_size=1)
                             if rospy.get_param("~viz", True) else None)
        self.subscribers = [
            rospy.Subscriber(topic("odometry_topic", "odometry_sensor1/odometry"), Odometry,
                             self.on_odometry, queue_size=1),
            rospy.Subscriber(topic("obstacle_topic", "velodyne_points", "points_topic"), PointCloud2,
                             self.on_cloud, queue_size=1),
            rospy.Subscriber(topic("pose_topic", "command/pose"), PoseStamped, self.on_goal, queue_size=1),
            rospy.Subscriber(topic("stop_topic", "stop"), String, self.on_stop, queue_size=1),
        ]
        setpoint_topic = rospy.get_param("~setpoint_topic", "/setpoint_position")
        if setpoint_topic:
            self.subscribers.append(
                rospy.Subscriber(setpoint_topic, Odometry, self.on_teleop_goal, queue_size=1),
            )
        self.status_service = rospy.Service(topic("status_service", "control_status"), ControlStatus,
                                            self.on_status)
        rospy.on_shutdown(self.shutdown)

    def on_odometry(self, message):
        with self.lock:
            self.odometry = message

    def on_cloud(self, message):
        with self.lock:
            self.cloud = message

    def on_goal(self, message):
        self.set_goal(message.pose, message.header.frame_id)

    def on_teleop_goal(self, message):
        # Legacy teleop sends absolute setpoints with a hard-coded base_link header.
        self.set_goal(message.pose.pose, "")

    def set_goal(self, pose, frame):
        try:
            position, yaw = pose_components(pose)
        except ValueError as error:
            rospy.logwarn_throttle(2.0, str(error))
            return
        with self.lock:
            self.goal = frame, position, yaw
            self.status = 0

    def on_stop(self, message):
        with self.lock:
            self.stopped = bool(message.data)
            if self.stopped:
                self.status = 0
                self.publish_command(np.zeros(4), "")

    def on_status(self, _request):
        with self.lock:
            return ControlStatusResponse(status=self.status)

    def shutdown(self):
        with self.lock:
            self.stopped = True
            self.publish_command(np.zeros(4), "")

    def fresh(self, stamp, now):
        return stamp != rospy.Time(0) and 0 <= (now - stamp).to_sec() <= self.timeout

    def transform(self, points, target, source, stamp):
        if target == source:
            return points
        message = self.tf.lookup_transform(target, source, stamp).transform
        q, t = message.rotation, message.translation
        rotation = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        return points @ rotation.T + [t.x, t.y, t.z]

    def read_points(self, cloud, odometry):
        if not cloud.header.frame_id or not odometry.child_frame_id or not odometry.header.frame_id:
            raise ValueError("Cloud and odometry require frame IDs")
        if not {"x", "y", "z"}.issubset(field.name for field in cloud.fields):
            raise ValueError("Point cloud requires x, y and z fields")
        points = np.asarray(list(pc2.read_points(
            cloud, field_names=("x", "y", "z"), skip_nans=True,
        )), dtype=float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        if not len(points):
            raise ValueError("Point cloud has no finite XYZ samples")
        points = points[np.linalg.norm(points, axis=1) <= self.range]
        stamp = cloud.header.stamp
        body = self.transform(points, odometry.child_frame_id, cloud.header.frame_id, stamp)
        body = body[np.any(np.abs(body) > self.self_filter, axis=1)]
        return self.transform(body, odometry.header.frame_id, odometry.child_frame_id, stamp)

    def compute(self, odometry, cloud, goal):
        frame = odometry.header.frame_id
        if goal[0] and goal[0] != frame:
            raise ValueError(f"Goal frame must match odometry frame {frame!r}")
        position, yaw = pose_components(odometry.pose.pose)
        rotation = yaw_rotation(yaw)
        points = self.read_points(cloud, odometry)
        ground = self.fixed_ground
        if ground is None:
            ground = ground_height(points, position, self.ground_radius, self.ground_cell,
                                   self.ground_tolerance, self.ground_cells)
        ground_available = ground is not None
        if ground_available != self.ground_available:
            if ground_available:
                rospy.loginfo("Ground height available. Ground clearance constraint active.")
            else:
                rospy.logwarn("Ground height unavailable. Ground clearance constraint inactive.")
            self.ground_available = ground_available

        obstacles = points
        if ground_available:
            obstacles = points[np.abs(points[:, 2] - ground) > self.ground_tolerance]
        relative = (obstacles - position) @ rotation
        if len(relative):
            # Keep the lowest-barrier point in each voxel.
            h = np.sum((relative / self.axes) ** self.exponent, axis=1)
            order = np.argsort(h)
            cells = np.floor(relative[order] / self.voxel)
            _, indices = np.unique(cells, axis=0, return_index=True)
            selected = order[indices]
            relative, obstacles = relative[selected], obstacles[selected]

        self.ground_pub.publish(Float64(data=math.nan if ground is None else ground))
        if self.obstacle_pub is not None and self.obstacle_pub.get_num_connections():
            header = Header(stamp=cloud.header.stamp, frame_id=frame)
            self.obstacle_pub.publish(pc2.create_cloud_xyz32(header, obstacles.tolist()))

        floor = None if ground is None else ground + self.clearance
        target = goal[1].copy()
        if floor is not None:
            target[2] = max(target[2], floor)
        error = target - position
        yaw_error = math.atan2(math.sin(goal[2] - yaw), math.cos(goal[2] - yaw))
        reached = (np.linalg.norm(error) <= self.position_tolerance
                   and abs(yaw_error) <= self.yaw_tolerance
                   and (floor is None or position[2] >= floor))
        desired = (self.position_gain * error) @ rotation
        nominal = np.zeros(4) if reached else np.append(desired, self.yaw_gain * yaw_error)
        rows, bounds = barrier_constraints(
            relative, self.axes, self.exponent, self.gain, self.mode, self.sharpness,
        )
        command = filter_command(nominal, rows, bounds, self.limits, position[2], floor, self.altitude_gain)
        if command is None:
            raise ValueError("CVXOPT could not satisfy the obstacle, altitude and velocity limits")
        command[:3] = rotation @ command[:3]
        return command, int(reached and np.linalg.norm(command) < 0.01)

    def publish_command(self, command, frame):
        message = TwistStamped(header=Header(stamp=rospy.Time.now(), frame_id=frame))
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = map(float, command[:3])
        message.twist.angular.z = float(command[3])
        self.velocity_pub.publish(message)

    def step(self):
        with self.lock:
            odometry, cloud, goal, stopped = self.odometry, self.cloud, self.goal, self.stopped
        now = rospy.Time.now()
        frame = odometry.header.frame_id if odometry is not None else ""
        command, status = np.zeros(4), 0
        if not stopped and goal is not None:
            if (odometry is not None and cloud is not None and self.fresh(odometry.header.stamp, now)
                    and self.fresh(cloud.header.stamp, now)):
                try:
                    command, status = self.compute(odometry, cloud, goal)
                except (tf2_ros.TransformException, struct.error, ValueError) as error:
                    rospy.logwarn_throttle(2.0, str(error))
                    status = 2
            else:
                status = 2
        with self.lock:
            if self.stopped or self.goal is not goal:
                command, status = np.zeros(4), 0
            self.status = status
            self.publish_command(command, frame)

    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("uav_cbf")
    try:
        UavCbf().run()
    except rospy.ROSInterruptException:
        pass
    except ValueError as error:
        rospy.logfatal(str(error))
        raise SystemExit(1)
