#!/usr/bin/env python3
"""ROS 1 planar velocity controller with point-cloud CBFs solved by CVXOPT."""

import argparse
import json
import math
import sys
import time
from pathlib import Path
from threading import Lock

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from cvxopt import matrix, solvers
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64, String
from tf.transformations import euler_from_quaternion, quaternion_matrix
from visualization_msgs.msg import Marker

from ss_workshop.srv import ControlStatus, ControlStatusResponse


DOWNSAMPLED_CLOUD_FIELDS = [
    PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
    for index, name in enumerate(("x", "y", "z", "distance"))
] + [PointField(name="rgb", offset=16, datatype=PointField.UINT32, count=1)]


def load_profile(config, robot, shape, mode):
    if mode not in ("per_point", "composite"):
        raise ValueError("mode must be per_point or composite")
    defaults = config["defaults"]
    robot_settings = config["robots"][robot]
    profile = {**defaults, **robot_settings, **config["shapes"][shape], **config["modes"][mode]}
    profile["topics"] = {**defaults["topics"], **robot_settings["topics"]}
    profile["mode"] = mode
    if shape == "circular":
        radius = robot_settings["circular_radius"]
        profile["semi_axes"] = [radius, radius]
    elif shape in robot_settings.get("semi_axes_by_shape", {}):
        profile["semi_axes"] = robot_settings["semi_axes_by_shape"][shape]

    if profile["obstacle_height_reference"] not in (None, "robot_relative", "world"):
        raise ValueError("obstacle_height_reference must be null, robot_relative, or world")
    for key in ("semi_axes", "output_limits"):
        values = np.asarray(profile[key], dtype=float)
        if values.shape != (2,) or not np.all(np.isfinite(values) & (values > 0)):
            raise ValueError(f"{key} must contain two positive finite values")
    positive_keys = ("rate_hz", "exponent", "range_limit", "barrier_gain", "max_speed")
    if mode == "composite":
        positive_keys += ("composite_scale", "composite_sharpness")
    for key in positive_keys:
        if not math.isfinite(profile[key]) or profile[key] <= 0:
            raise ValueError(f"{key} must be positive and finite")
    if profile["exponent"] < 2:
        raise ValueError("exponent must be at least 2")
    profile["output_smoothing_alpha"] = profile.get("output_smoothing_alpha", 1.0)
    if not 0.0 < profile["output_smoothing_alpha"] <= 1.0:
        raise ValueError("output_smoothing_alpha must be in (0, 1]")
    voxel_size = profile["voxel_size"]
    if voxel_size is not None and (not math.isfinite(voxel_size) or voxel_size <= 0):
        raise ValueError("voxel_size must be positive and finite or null")
    return profile


def preprocess_points(points, profile):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)] + profile["sensor_offset"]
    outside_robot = (np.abs(points[:, :2]) > profile["self_filter_half_extents"]).any(axis=1)
    within_range = np.linalg.norm(points, axis=1) < profile["range_limit"]
    points = points[outside_robot & within_range]

    if profile["height_crop"] is not None:
        lower, upper = profile["height_crop"]
        points = points[(points[:, 2] > lower) & (points[:, 2] < upper)]

    voxel_size = profile["voxel_size"]
    if voxel_size is not None and len(points):
        voxels = np.floor(points / voxel_size).astype(np.int64)
        _, indices = np.unique(voxels, axis=0, return_index=True)
        points = points[indices]
    return points


def barrier_constraints(points_xy, profile):
    """Return A and b for the body-frame inequality A @ velocity >= b."""
    exponent = profile["exponent"]
    axis_powers = np.asarray(profile["semi_axes"]) ** exponent
    absolute = np.abs(points_xy)
    h = np.sum(absolute ** exponent / axis_powers, axis=1) - 1
    gradients = -exponent * np.sign(points_xy) * absolute ** (exponent - 1) / axis_powers

    if profile["mode"] == "per_point":
        return gradients, -profile["barrier_gain"] * h

    scale = profile["composite_scale"]
    sharpness = profile["composite_sharpness"]
    logits = -sharpness * np.tanh(h / scale)
    shift = np.max(logits)
    weights = np.exp(logits - shift)
    total = weights.sum()
    composite = -scale / sharpness * (shift + np.log(total))
    # Preserve the existing controller's weighted point-gradient formulation.
    row = (weights / total) @ gradients
    return row[None, :], np.array([-profile["barrier_gain"] * composite])


class QuadrupedCbf:
    def __init__(self, profile, autostart, viz=False):
        self.profile = profile
        self.lock = Lock()
        self.odometry = None
        self.body_frame = ""
        self.goal = (np.array(profile["initial_goal"]), 0.0)
        self.goal_received = autostart
        self.points = None
        self.points_header = None
        self.stopped = False
        self.status = 0
        self.stall_count = 0
        self.previous_command = np.zeros(3)

        topics = profile["topics"]
        namespace = profile["namespace"].strip("/")

        def topic(key):
            name = topics[key]
            if name.startswith(("/", "~")):
                return name
            return f"/{namespace}/{name}" if namespace else f"/{name}"

        self.velocity_pub = rospy.Publisher(topic("velocity"), Twist, queue_size=1)
        self.marker_pub = rospy.Publisher("/cbf_safe_set", Marker, queue_size=8) if viz else None
        self.downsampled_pub = (
            rospy.Publisher("/cbf/downsampled_points", PointCloud2, queue_size=1) if viz else None
        )
        if viz:
            from matplotlib.cm import magma_r

            self.distance_colormap = magma_r
        self.timing_pub = None
        if profile["report_solve_time"]:
            self.timing_pub = rospy.Publisher(topic("solve_time"), Float64, queue_size=1)
        self.subscribers = [
            rospy.Subscriber(topic("odometry"), Odometry, self.on_odometry, queue_size=1),
            rospy.Subscriber(topic("points"), PointCloud2, self.on_points, queue_size=1),
            rospy.Subscriber(topic("setpoint"), PoseStamped, self.on_setpoint, queue_size=1),
            rospy.Subscriber(topic("stop"), String, self.on_stop, queue_size=1),
        ]
        self.status_service = rospy.Service(topic("status"), ControlStatus, self.on_status)

    @staticmethod
    def pose(pose):
        p, q = pose.position, pose.orientation
        return np.array([p.x, p.y, p.z]), [q.x, q.y, q.z, q.w]

    def on_odometry(self, msg):
        position, quaternion = self.pose(msg.pose.pose)
        with self.lock:
            self.odometry = position, quaternion
            self.body_frame = msg.child_frame_id

    def on_setpoint(self, msg):
        position, quaternion = self.pose(msg.pose)
        yaw = euler_from_quaternion(quaternion)[2]
        with self.lock:
            previous_position, previous_yaw = self.goal
            if (np.linalg.norm(position - previous_position) >= self.profile["setpoint_position_threshold"]
                    or abs(yaw - previous_yaw) >= self.profile["setpoint_yaw_threshold"]):
                self.goal = position, yaw
                self.status = 0
                self.stall_count = 0
            self.goal_received = True

    def on_points(self, msg):
        xyz = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
        points = preprocess_points(xyz, self.profile)
        with self.lock:
            self.points = points
            self.points_header = msg.header
        if self.downsampled_pub is not None:
            distance = np.linalg.norm(points, axis=1)
            colors = self.distance_colormap(distance / self.profile["range_limit"], bytes=True)
            red, green, blue = colors[:, :3].astype(np.uint32).T
            rgb = (red << 16) | (green << 8) | blue
            cloud_points = [
                (x, y, z, radius, int(color))
                for (x, y, z), radius, color in zip(points - self.profile["sensor_offset"], distance, rgb)
            ]
            self.downsampled_pub.publish(pc2.create_cloud(msg.header, DOWNSAMPLED_CLOUD_FIELDS, cloud_points))

    def on_stop(self, msg):
        with self.lock:
            self.stopped = bool(msg.data)
            if self.stopped:
                self.previous_command = np.zeros(3)
                self.velocity_pub.publish(Twist())

    def on_status(self, _request):
        with self.lock:
            return ControlStatusResponse(status=self.status)

    def filter_velocity(self, nominal, points):
        if not len(points):
            return nominal
        coefficients, bounds = barrier_constraints(points, self.profile)
        if not (np.isfinite(nominal).all() and np.isfinite(coefficients).all()
                and np.isfinite(bounds).all()):
            rospy.logwarn_throttle(1.0, "CVXOPT CBF received non-finite QP data")
            return None

        # CVXOPT expects G @ velocity <= h, so negate both sides of A @ velocity >= b.
        # P = 2I and q = -2 * nominal give the same squared-distance objective.
        G = matrix(-coefficients, tc="d")
        h = matrix(-bounds, tc="d")
        start = time.perf_counter()
        try:
            solution = solvers.qp(
                matrix(2.0 * np.eye(2)),
                matrix(-2.0 * nominal, tc="d"),
                G,
                h,
                options={"show_progress": False},
            )
        except (ArithmeticError, ValueError) as error:
            self.warn_solver_failure(G, h, str(error))
            return None
        finally:
            if self.timing_pub is not None:
                self.timing_pub.publish(Float64(data=time.perf_counter() - start))

        if solution["status"] != "optimal" or solution["x"] is None:
            self.warn_solver_failure(G, h, solution["status"])
            return None
        velocity = np.asarray(solution["x"]).reshape(2)
        if not np.isfinite(velocity).all():
            rospy.logwarn_throttle(1.0, "CVXOPT CBF returned non-finite velocity")
            return None
        return velocity

    @staticmethod
    def warn_solver_failure(G, h, reason):
        # A zero-cost LP checks whether the barrier inequalities admit any velocity.
        try:
            check = solvers.lp(
                matrix(0.0, (2, 1)), G, h, solver="glpk",
                options={"glpk": {"msg_lev": "GLP_MSG_OFF"}},
            )
            status = check["status"]
        except (ArithmeticError, ImportError, ValueError):
            status = "unavailable"
        rospy.logwarn_throttle(
            1.0, "CVXOPT CBF QP failed (%s). Barrier feasibility check: %s (%d constraints).",
            reason, status, G.size[0],
        )

    def step(self):
        profile = self.profile
        with self.lock:
            points = self.points
            points_header = self.points_header
            odometry = self.odometry
            body_frame = self.body_frame
            goal = self.goal
            previous_command = self.previous_command
            if (self.stopped or odometry is None or not self.goal_received
                    or (profile["wait_for_lidar"] and points is None)):
                self.previous_command = np.zeros(3)
                self.velocity_pub.publish(Twist())
                if self.marker_pub is not None and body_frame:
                    self.publish_markers(body_frame)
                return

        position, quaternion = odometry
        target, target_yaw = goal
        yaw = euler_from_quaternion(quaternion)[2]
        yaw_error = (target_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        error = target[:2] - position[:2]
        reached = (np.linalg.norm(error) <= profile["goal_position_tolerance"]
                   and abs(yaw_error) <= profile["goal_yaw_tolerance"])

        cosine, sine = math.cos(yaw), math.sin(yaw)
        world_to_body = np.array([[cosine, sine], [-sine, cosine]])
        nominal = world_to_body @ (profile["position_gain"] * error)
        axis_limits = profile["nominal_axis_limits"]
        if axis_limits is not None:
            limits = np.array(axis_limits)
            nominal = np.clip(nominal, -limits, limits)
        else:
            speed = np.linalg.norm(nominal)
            if speed > profile["max_speed"]:
                nominal *= profile["max_speed"] / speed
        yaw_rate = np.clip(profile["yaw_gain"] * yaw_error, -profile["yaw_limit"], profile["yaw_limit"])
        if reached:
            nominal = np.zeros(2)
            if profile["zero_yaw_at_goal"]:
                yaw_rate = 0.0

        if points is None:
            points = np.empty((0, 3))
        rotation = quaternion_matrix(quaternion)[:3, :3]
        if profile["obstacle_height_reference"] is not None and len(points):
            height = points @ rotation[2]
            if profile["obstacle_height_reference"] == "world":
                height += position[2]
            points = points[height > profile["obstacle_min_height"]]
        points_xy = points[:, :2]
        if profile["project_points_to_world_plane"]:
            points_xy = (points @ rotation[:2].T) @ world_to_body.T
        velocity = self.filter_velocity(nominal, points_xy)

        solve_failed = velocity is None
        low_speed = solve_failed or np.linalg.norm(velocity) < profile["min_speed"]
        if low_speed:
            velocity = np.zeros(2)

        output_limits = np.array(profile["output_limits"])
        clipped_velocity = np.clip(velocity, -output_limits, output_limits)
        raw_command = np.array([clipped_velocity[0], clipped_velocity[1], yaw_rate])
        alpha = profile["output_smoothing_alpha"]
        smoothed_command = alpha * raw_command + (1.0 - alpha) * previous_command
        if solve_failed or reached:
            smoothed_command[:2] = clipped_velocity
        if reached and profile["zero_yaw_at_goal"]:
            smoothed_command[2] = 0.0

        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = smoothed_command

        with self.lock:
            if self.stopped or goal is not self.goal or previous_command is not self.previous_command:
                return
            self.previous_command = smoothed_command
            yaw_threshold = profile["stall_yaw_error"]
            low_yaw = (abs(yaw_error) < yaw_threshold if yaw_threshold is not None
                       else abs(yaw_rate) < profile["stall_yaw_rate"])
            if reached:
                self.status = 1
                self.stall_count = 0
            elif self.status != 1 and low_speed and low_yaw:
                self.stall_count += 1
                if self.stall_count >= profile["stall_ticks"]:
                    self.status = 2
            else:
                self.stall_count = 0
            if profile["publish_velocity"]:
                self.velocity_pub.publish(command)
            if self.marker_pub is not None and body_frame:
                self.publish_markers(
                    body_frame, nominal, (command.linear.x, command.linear.y), points, points_header,
                )

    def publish_markers(self, body_frame, nominal=None, command=None, points=(), points_header=None):
        stamp = rospy.Time.now()

        def marker(namespace, kind, color):
            msg = Marker()
            msg.header.frame_id = body_frame
            msg.header.stamp = stamp
            msg.ns = namespace
            msg.type = kind
            msg.pose.orientation.w = 1.0
            msg.frame_locked = True
            msg.lifetime = rospy.Duration(3.0 / self.profile["rate_hz"])
            msg.color.r, msg.color.g, msg.color.b = color
            msg.color.a = 1.0
            return msg

        footprint = marker("cbf_safe_set", Marker.LINE_STRIP, (0.0, 1.0, 0.0))
        footprint.scale.x = 0.02
        theta = np.linspace(0.0, 2.0 * np.pi, 101)
        unit_circle = np.column_stack((np.cos(theta), np.sin(theta)))
        outline = np.sign(unit_circle) * np.abs(unit_circle) ** (2.0 / self.profile["exponent"])
        outline *= self.profile["semi_axes"]
        footprint.points = [Point(float(x), float(y), 0.0) for x, y in outline]
        self.marker_pub.publish(footprint)

        obstacles = marker("cbf_constraint_points", Marker.POINTS, (1.0, 0.3, 0.2))
        obstacles.scale.x = obstacles.scale.y = 0.04
        if points_header is not None and len(points):
            # Use the scan's frame and timestamp so RViz does not move old returns with the robot.
            obstacles.header = points_header
            obstacles.frame_locked = False
            lidar_points = points - self.profile["sensor_offset"]
            obstacles.points = [Point(float(x), float(y), float(z)) for x, y, z in lidar_points]
        else:
            obstacles.action = Marker.DELETE
        self.marker_pub.publish(obstacles)

        for namespace, vector, color, height in (
            ("cbf_nominal_velocity", nominal, (0.2, 0.6, 1.0), 0.06),
            ("cbf_command_velocity", command, (1.0, 0.8, 0.0), 0.11),
        ):
            arrow = marker(namespace, Marker.ARROW, color)
            if vector is None or not np.any(vector):
                arrow.action = Marker.DELETE
            else:
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.02, 0.04, 0.07
                arrow.points = [Point(0.0, 0.0, height), Point(float(vector[0]), float(vector[1]), height)]
            self.marker_pub.publish(arrow)

    def run(self):
        rate = rospy.Rate(self.profile["rate_hz"])
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("quadruped_cbf.json"))
    parser.add_argument("--robot", default="spot", help="Robot profile from the config (default: spot)")
    parser.add_argument("--shape", choices=("circular", "power2", "power4"), default="power4")
    parser.add_argument("--mode", choices=("per_point", "composite"), default="per_point")
    parser.add_argument("--namespace", help="Override the robot namespace")
    parser.add_argument("--autostart", action="store_true", help="Use the configured initial goal")
    parser.add_argument("--viz", action="store_true", help="Publish RViz markers and downsampled LiDAR points")
    parser.add_argument("--max-speed", "--max_speed", type=float, help="Override the norm-based speed limit")
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    try:
        config = json.loads(args.config.read_text())
        if args.robot not in config["robots"]:
            parser.error(f"unknown robot {args.robot!r}; choose from {', '.join(config['robots'])}")
        profile = load_profile(config, args.robot, args.shape, args.mode)
        if args.namespace is not None:
            profile["namespace"] = args.namespace
        if args.max_speed is not None:
            if not math.isfinite(args.max_speed) or args.max_speed <= 0:
                parser.error("--max-speed must be positive and finite")
            if profile["nominal_axis_limits"] is not None:
                parser.error("--max-speed requires a profile with norm-based limiting")
            profile["max_speed"] = args.max_speed
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(f"{args.config}: {error}")

    rospy.init_node("quadruped_cbf_cvxopt")
    rospy.loginfo("Quadruped CBF (CVXOPT) robot=%s shape=%s mode=%s", args.robot, args.shape, args.mode)
    try:
        QuadrupedCbf(profile, args.autostart, args.viz).run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
