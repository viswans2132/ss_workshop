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


def clear_scan_disks(targets, radius, scan, scan_origin, scan_yaw):
    """Check that the scan rays cover the disks and reach beyond their far edge."""
    ranges = np.asarray(scan.ranges, dtype=float)
    finite = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    free_range = np.where(finite, ranges, np.where(np.isposinf(ranges), scan.range_max, 0.0))
    angles = scan_yaw + scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    relative = targets - scan_origin
    distance = np.linalg.norm(relative, axis=1)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    along = relative @ rays.T
    across = relative @ np.column_stack((-rays[:, 1], rays[:, 0])).T
    intersects = (along > 0.0) & (np.abs(across) <= radius)
    far_edge = along + np.sqrt(np.maximum(0.0, radius ** 2 - across ** 2))

    # A partial scan cannot certify a disk that extends beyond its field of view.
    step = abs(scan.angle_increment)
    span = step * (len(ranges) - 1)
    center_angle = np.arctan2(relative[:, 1], relative[:, 0])
    center_index_angle = np.mod(
        np.sign(scan.angle_increment) * (center_angle - angles[0]), 2.0 * math.pi,
    )
    half_width = np.arcsin(np.minimum(1.0, radius / np.maximum(distance, radius)))
    covered = ((span + step >= 2.0 * math.pi - 1e-6)
               | ((center_index_angle >= half_width) & (center_index_angle + half_width <= span)))
    return ((distance > radius) & covered & intersects.any(axis=1)
            & np.all(~intersects | (free_range > far_edge), axis=1))


def escape_path_clear(target, points, axes, exponent, offset, allow_reverse):
    """Check the offset footprint during a pivot and straight translation."""
    distance = np.linalg.norm(target)
    heading = math.atan2(target[1], target[0])
    if allow_reverse and abs(heading) > math.pi / 2:
        heading -= math.copysign(math.pi, heading)

    turn = np.linspace(0.0, heading, math.ceil(abs(heading) / 0.08) + 1)
    progress = np.linspace(0.0, 1.0, math.ceil(distance / 0.04) + 1)
    positions = np.vstack((np.zeros((len(turn), 2)), progress[:, None] * target))
    yaw = np.r_[turn, np.full(len(progress), heading)]
    x, y = (points[None] - positions[:, None]).transpose(2, 0, 1)
    cosine, sine = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    body_points = np.stack((cosine * x + sine * y, -sine * x + cosine * y), axis=-1)
    values = np.sum(((body_points - offset) / axes) ** exponent, axis=-1)
    # A recovery may start inside a virtual boundary, but must not deepen it.
    return np.all(values >= np.minimum(1.0, values[0]) - 1e-8)


def scan_discontinuities(scan, scan_origin, scan_yaw, minimum_width):
    """Return finite edge bearings, distances, and directions into openings."""
    ranges = np.asarray(scan.ranges, dtype=float)
    finite = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max))
    if len(finite) < 2:
        return np.empty((0, 3))
    distances = ranges[finite]
    angles = scan_yaw + scan.angle_min + finite * scan.angle_increment
    endpoints = scan_origin + distances[:, None] * np.column_stack((np.cos(angles), np.sin(angles)))

    full_scan = len(ranges) * abs(scan.angle_increment) >= 2.0 * math.pi - 1e-6
    first = np.arange(len(finite) if full_scan else len(finite) - 1)
    second = (first + 1) % len(finite)
    wide = np.linalg.norm(endpoints[first] - endpoints[second], axis=1) >= minimum_width
    first, second = first[wide], second[wide]
    first_is_near = distances[first] <= distances[second]
    near = np.where(first_is_near, first, second)
    into_gap = np.sign(scan.angle_increment) * np.where(first_is_near, 1.0, -1.0)
    # When beams lie between two finite returns, both endpoints can bound the
    # opening. For a depth jump between adjacent beams, keep only the near edge.
    spans_beams = (finite[second] - finite[first]) % len(ranges) > 1
    other = np.where(first_is_near, second, first)
    near = np.r_[near, other[spans_beams]]
    into_gap = np.r_[into_gap, -into_gap[spans_beams]]
    return np.column_stack((angles[near], np.linalg.norm(endpoints[near], axis=1), into_gap))


def escape_corridor_clear(target, points, scan, scan_view, radius):
    """Require room along the approach, including at the narrowest crossing."""
    length = np.linalg.norm(target)
    if length <= 1e-8:
        return False
    direction = target / length
    closest = np.clip(points @ direction, 0.0, length)[:, None] * direction
    start_clearance = np.minimum(radius, np.linalg.norm(points, axis=1))
    if np.any(np.linalg.norm(points - closest, axis=1) < start_clearance - 1e-8):
        return False

    fractions = np.linspace(0.0, 1.0, math.ceil(length / (radius / 4.0)) + 1)[1:]
    along = fractions[:, None] * target
    visible = along[np.linalg.norm(along - scan_view[0], axis=1) > radius]
    return np.all(clear_scan_disks(visible, radius, scan, *scan_view))


def gap_approach_clear(target, points, scan, scan_view, radius, axes, exponent, offset, allow_reverse):
    return (escape_corridor_clear(target, points, scan, scan_view, radius)
            and escape_path_clear(target, points, axes, exponent, offset, allow_reverse))


def staged_gap_approach(targets, points, scan, scan_view, radius, axes, exponent, offset,
                        allow_reverse, allow_rescan):
    """Try a verified staging move, with a fresh scan if the second leg is hidden."""
    headings = np.radians([0, -30, 30, -60, 60, -90, 90, -120, 120, -150, 150, 180])
    directions = np.column_stack((np.cos(headings), np.sin(headings)))
    stages = []
    initial_clearance = np.min(np.linalg.norm(points, axis=1))
    # The straight staging motion needs lateral clearance. The separate
    # swept-ellipse test still checks the full body, including the pivot.
    staging_radius = axes[1] + abs(offset[1])
    for distance in radius * np.array([1.05, 1.5, 2.0]):
        for heading, stage in zip(headings, distance * directions):
            if not gap_approach_clear(stage, points, scan, scan_view, staging_radius, axes,
                                      exponent, offset, allow_reverse):
                continue
            if allow_reverse and abs(heading) > math.pi / 2:
                heading -= math.copysign(math.pi, heading)
            rotation = world_to_body(np.array([*stage, heading]))
            staged_points = (points - stage) @ rotation.T
            staged_scan = rotation @ (scan_view[0] - stage), scan_view[1] - heading
            stages.append((stage, rotation, staged_points, staged_scan))

    # Keep one representative target per ten-degree sector for the fallback.
    sectors = set()
    for target in targets:
        bearing = math.atan2(target[1], target[0])
        sector = round(math.degrees(bearing) / 10) % 36
        if sector in sectors:
            continue
        sectors.add(sector)
        for stage, rotation, staged_points, staged_scan in stages:
            remaining = rotation @ (target - stage)
            if gap_approach_clear(remaining, staged_points, scan, staged_scan, radius, axes,
                                  exponent, offset, allow_reverse):
                return stage, target
    if allow_rescan:
        # A scan from beside a corner may not observe the entire second leg.
        # Move only if the first leg is clear and the staging pose gains room.
        gap = targets[0]
        options = []
        for stage, _, staged_points, _ in stages:
            clearance = np.min(np.linalg.norm(staged_points, axis=1))
            if clearance > initial_clearance + 0.05:
                options.append((min(clearance, radius), -np.linalg.norm(gap - stage), stage))
        if options:
            return max(options, key=lambda option: option[:2])[2], gap
    return None, None


def find_escape_point(nominal_heading, points, scan, scan_origin, scan_yaw, axes, exponent, offset,
                      search_range, allow_reverse, diagnostics, *, allow_rescan=True):
    """Use the nearest scan discontinuity that leads to a reachable clear disk."""
    radius = 2.0 * np.max(axes) * 2.0 ** (0.5 - 1.0 / exponent) + np.linalg.norm(offset)
    corridor_radius = np.max(axes) * 2.0 ** (0.5 - 1.0 / exponent) + np.linalg.norm(offset)
    edges = scan_discontinuities(scan, scan_origin, scan_yaw, 2.0 * axes[1])
    diagnostics.update(radius=radius, discontinuities=len(edges), gaps=0, gap_after_stage=None, candidate=None)
    if search_range <= radius or not len(edges):
        return None

    angles = np.r_[0.0, np.column_stack((-np.arange(5, 180, 5), np.arange(5, 180, 5))).ravel(), 180.0]
    headings = nominal_heading + np.radians(angles)
    directions = np.column_stack((np.cos(headings), np.sin(headings)))
    distances = np.linspace(radius, search_range, 12)
    targets = (directions[:, None, :] * distances[None, :, None]).reshape(-1, 2)
    clear = clear_scan_disks(targets, radius, scan, scan_origin, scan_yaw)
    offsets = targets[:, None] - points
    clear &= np.all(np.sum(offsets ** 2, axis=-1) > radius ** 2, axis=1)
    candidates = targets[clear]
    relative = candidates - scan_origin
    candidate_angles = np.arctan2(relative[:, 1], relative[:, 0])
    delta = (candidate_angles[:, None] - edges[:, 0] + math.pi) % (2.0 * math.pi) - math.pi
    into_opening = delta * edges[:, 2]
    open_angles = np.where(into_opening >= 0.0, into_opening, np.inf)
    edge_index = np.argmin(open_angles, axis=1)
    usable = np.isfinite(open_angles[np.arange(len(candidates)), edge_index])
    candidates, edge_distance = candidates[usable], edges[edge_index[usable], 1]
    diagnostics["gaps"] = len(candidates)
    bearings = np.arctan2(candidates[:, 1], candidates[:, 0])
    heading_error = np.abs((bearings - nominal_heading + math.pi) % (2.0 * math.pi) - math.pi)
    order = np.lexsort((np.linalg.norm(candidates, axis=1), heading_error, edge_distance))
    ordered = candidates[order]
    if len(ordered):
        diagnostics["candidate"] = ordered[0]
    scan_view = scan_origin, scan_yaw
    for target in ordered:
        if gap_approach_clear(target, points, scan, scan_view, corridor_radius, axes,
                              exponent, offset, allow_reverse):
            diagnostics["candidate"] = target
            return target
    if not len(ordered):
        return None
    stage, gap = staged_gap_approach(
        ordered, points, scan, scan_view, corridor_radius, axes, exponent, offset, allow_reverse, allow_rescan,
    )
    diagnostics["gap_after_stage"] = gap
    if gap is not None:
        diagnostics["candidate"] = gap
    return stage


def world_to_body(pose):
    cosine, sine = math.cos(pose[2]), math.sin(pose[2])
    return np.array([[cosine, sine], [-sine, cosine]])


def goal_corridor_clear(goal, points, scan, scan_view, radius, axes, exponent, offset,
                        allow_reverse):
    distance = np.linalg.norm(goal)
    if distance > scan.range_max:
        return False
    along = np.linspace(0.0, 1.0, math.ceil(distance / 0.10) + 1)[1:, None] * goal
    visible = along[np.linalg.norm(along - scan_view[0], axis=1) > radius]
    return (len(visible) > 0 and np.all(clear_scan_disks(visible, radius, scan, *scan_view))
            and escape_path_clear(goal, points, axes, exponent, offset, allow_reverse))


def local_wall_normal(points, scan_origin, ending_angle, side, max_neighbor_gap):
    """Fit the first contiguous wall segment from the wall-facing ray toward the goal."""
    beginning_angle = ending_angle + side * math.pi / 2.0
    relative = points - scan_origin
    bearings = np.arctan2(relative[:, 1], relative[:, 0])
    sweep = np.mod(side * (beginning_angle - bearings) + 1e-10, 2.0 * math.pi) - 1e-10
    sector = np.flatnonzero(sweep <= math.pi / 2.0 + 1e-10)
    patch = points[sector[np.argsort(sweep[sector], kind="stable")]]
    gaps = np.flatnonzero(np.linalg.norm(np.diff(patch, axis=0), axis=1) >= max_neighbor_gap)
    if len(gaps):
        patch = patch[:gaps[0] + 1]
    if len(patch) < 3:
        return None

    center = patch.mean(axis=0)
    centered = patch - center
    eigenvalues, vectors = np.linalg.eigh(centered.T @ centered)
    if eigenvalues[-1] <= 1e-8:
        return None
    normal = vectors[:, 0]
    if normal @ center > 0.0:
        normal = -normal
    return center, normal


def wall_follow_target(ending_angle, side, points, scan, scan_view, radius, stand_off, lookahead,
                       axes, exponent, offset, allow_reverse, max_neighbor_gap):
    fit = local_wall_normal(points, scan_view[0], ending_angle, side, max_neighbor_gap)
    if fit is None:
        return None, None
    center, normal = fit
    wall_range = -float(normal @ center)
    tangent = side * np.array([-normal[1], normal[0]])
    correction = np.clip(stand_off - wall_range, -lookahead, lookahead)
    advances = np.array([lookahead, 1.5 * lookahead, 0.75 * lookahead, 0.5 * lookahead])
    candidates = advances[:, None] * tangent + correction * normal
    clear = clear_scan_disks(candidates, radius, scan, *scan_view)
    alignment = candidates[:, 0] / np.maximum(np.linalg.norm(candidates, axis=1), 1e-8)
    if allow_reverse:
        alignment = np.abs(alignment)
    order = np.argsort(alignment < 0.5, kind="stable")
    for candidate in candidates[order[clear[order]]]:
        if (escape_corridor_clear(candidate, points, scan, scan_view, radius)
                and escape_path_clear(candidate, points, axes, exponent, offset, allow_reverse)):
            return candidate, fit
    return None, fit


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
        self.deadlock_recovery_speed = self.positive_param("deadlock_recovery_speed", 0.10)
        self.escape_search_range = self.positive_param("escape_search_range", 1.50)
        self.wall_follow_lookahead = self.positive_param("wall_follow_lookahead", 0.45)
        self.wall_follow_margin = self.positive_param("wall_follow_margin", 0.08)
        # A wall gap must fit two full footprint widths, regardless of the override.
        self.wall_follow_point_gap = max(
            4.0 * self.axes[1], self.positive_param("wall_follow_point_gap", 0.10),
        )
        self.footprint_radius = (np.max(self.axes) * 2.0 ** (0.5 - 1.0 / self.exponent)
                                 + np.linalg.norm(self.footprint_offset))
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
        self.intermediate_goal_pub = rospy.Publisher("unicycle_cbf/intermediate_goal", PoseStamped, queue_size=1)
        self.marker_pub = self.downsampled_pub = self.intermediate_marker_pub = self.wall_normal_pub = None
        self.gap_marker_pub = None
        if self.param("viz", True):
            from matplotlib.cm import magma_r

            self.distance_colormap = magma_r
            self.marker_pub = rospy.Publisher("unicycle_cbf_footprint", Marker, queue_size=8)
            self.intermediate_marker_pub = rospy.Publisher(
                "unicycle_cbf/intermediate_goal_marker", Marker, queue_size=1,
            )
            self.wall_normal_pub = rospy.Publisher("unicycle_cbf/wall_normal_marker", Marker, queue_size=1)
            self.gap_marker_pub = rospy.Publisher("unicycle_cbf/gap_candidate_marker", Marker, queue_size=1)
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

    def nominal_control(self, pose, goal, position_tolerance=None):
        return nominal_command(
            pose, goal, self.position_tolerance if position_tolerance is None else position_tolerance,
            self.yaw_tolerance,
            self.position_gain, self.yaw_gain, allow_reverse=self.lower[0] < 0,
        )

    def intermediate_pose(self, pose, target):
        direction = target - pose[:2]
        heading = math.atan2(direction[1], direction[0])
        error = wrap_angle(heading - pose[2])
        if self.lower[0] < 0 and abs(error) > math.pi / 2:
            error -= math.copysign(math.pi, error)
        if abs(error) > math.pi / 3:
            # Use a yaw goal at the current position before asking to translate.
            target = pose[:2]
        return np.array([*target, wrap_angle(pose[2] + error)])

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
        scan_view = (np.asarray(translation[:2]), math.atan2(rotation[1, 0], rotation[0, 0])) if is_scan else None
        return xy[keep], scan_view

    def step(self):
        with self.lock:
            odometry, goal, obstacles, stopped = self.odometry, self.goal, self.obstacles, self.stopped
            recovery = previous_recovery = self.recovery

        nominal = command = None
        observed_points = scan_view = None
        wall_normal = None
        gap_debug = None
        valid_update = False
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
                observed_points, scan_view = self.obstacle_points(obstacles, header.frame_id, header.stamp)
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
                valid_update = True
                rotation = world_to_body(pose)
                target_pose = goal[1]
                if recovery is not None:
                    target, side, hit, retry_after, travel_heading, gap_after_stage, used_staging = recovery
                    goal_body = rotation @ (goal[1][:2] - pose[:2])
                    goal_distance = np.linalg.norm(goal_body)
                    allow_reverse = self.lower[0] < 0
                    if goal_distance <= self.position_tolerance or (
                        scan_view is not None and np.linalg.norm(pose[:2] - hit) > 0.05
                        and goal_corridor_clear(
                            goal_body, observed_points, obstacles, scan_view, self.footprint_radius,
                            self.axes, self.exponent, self.footprint_offset, allow_reverse,
                        )
                    ):
                        recovery = None
                    else:
                        remaining = None if target is None else rotation @ (target - pose[:2])
                        path_clear = remaining is not None and escape_path_clear(
                            remaining, observed_points, self.axes, self.exponent, self.footprint_offset,
                            allow_reverse,
                        )
                        if path_clear and scan_view is not None:
                            corridor_radius = self.footprint_radius
                            if gap_after_stage is not None:
                                corridor_radius = self.axes[1] + abs(self.footprint_offset[1])
                            path_clear = escape_corridor_clear(
                                remaining, observed_points, obstacles, scan_view, corridor_radius,
                            )
                        arrived = remaining is not None and np.linalg.norm(remaining) <= 0.05
                        advanced_stage = False
                        if gap_after_stage is not None and (arrived or not path_clear):
                            if arrived and scan_view is not None:
                                remaining = rotation @ (gap_after_stage - pose[:2])
                                path_clear = gap_approach_clear(
                                    remaining, observed_points, obstacles, scan_view, self.footprint_radius,
                                    self.axes, self.exponent, self.footprint_offset, allow_reverse,
                                )
                                if path_clear:
                                    target = gap_after_stage
                                    travel_heading = pose[2] + math.atan2(remaining[1], remaining[0])
                                    advanced_stage = True
                            if not advanced_stage:
                                target = side = None
                                path_clear = False
                            gap_after_stage = None
                        if scan_view is not None and side is None and len(observed_points) and now >= retry_after:
                            diagnostics = {}
                            desired, _ = self.nominal_control(pose, goal[1])
                            nominal_heading = desired[1] / self.yaw_gain
                            if desired[0] < 0.0:
                                nominal_heading = wrap_angle(nominal_heading + math.pi)
                            next_target = find_escape_point(
                                nominal_heading, observed_points, obstacles, *scan_view,
                                self.axes, self.exponent, self.footprint_offset,
                                min(self.escape_search_range, self.range), allow_reverse, diagnostics,
                                allow_rescan=not used_staging,
                            )
                            candidate = diagnostics["candidate"]
                            center = None if candidate is None else pose[:2] + rotation.T @ candidate
                            gap_debug = center, diagnostics["radius"]
                            retry_after = now + rospy.Duration(0.5)
                            if next_target is not None:
                                gap = diagnostics["gap_after_stage"]
                                closest = observed_points[np.argmin(np.sum(observed_points ** 2, axis=1))]
                                direction = next_target if gap is None else gap
                                side = math.copysign(1.0, direction[0] * closest[1] - direction[1] * closest[0])
                                target = pose[:2] + rotation.T @ next_target
                                gap_after_stage = None if gap is None else pose[:2] + rotation.T @ gap
                                used_staging = used_staging or gap_after_stage is not None
                                travel_heading = pose[2] + math.atan2(next_target[1], next_target[0])
                                path_clear = True
                                kind = "staging" if gap_after_stage is not None else "free-space"
                                rospy.loginfo("Unicycle CBF %s recovery point: x=%.2f, y=%.2f", kind, *target)
                            else:
                                if not diagnostics["discontinuities"]:
                                    reason = "no scan discontinuity wide enough for the footprint"
                                elif not diagnostics["gaps"]:
                                    reason = f"no observed gap with {diagnostics['radius']:.2f} m clearance radius"
                                else:
                                    reason = "observed gaps are blocked along the approach"
                                rospy.logwarn_throttle(2.0, f"Local-minima recovery waiting: {reason}")
                        elif (scan_view is not None and target is not None
                              and gap_after_stage is None and not advanced_stage):
                            if np.linalg.norm(remaining) > 0.05:
                                travel_heading = pose[2] + math.atan2(remaining[1], remaining[0])
                            next_target, wall_normal = wall_follow_target(
                                wrap_angle(travel_heading - pose[2]), side, observed_points,
                                obstacles, scan_view, self.footprint_radius,
                                self.footprint_radius + self.wall_follow_margin, self.wall_follow_lookahead,
                                self.axes, self.exponent, self.footprint_offset, allow_reverse,
                                self.wall_follow_point_gap,
                            )
                            if next_target is not None:
                                target = pose[:2] + rotation.T @ next_target
                                travel_heading = pose[2] + math.atan2(next_target[1], next_target[0])
                                path_clear = True
                            elif arrived:
                                path_clear = False
                        recovery = target, side, hit, retry_after, travel_heading, gap_after_stage, used_staging
                        target_pose = (self.intermediate_pose(pose, target)
                                       if scan_view is not None and path_clear else None)
                if target_pose is not None:
                    nominal, reached = self.nominal_control(
                        pose, target_pose, position_tolerance=0.05 if recovery is not None else None,
                    )
                    reached = reached and recovery is None
                    nominal = np.clip(nominal, self.lower, self.upper)
                    if recovery is None:
                        command = self.filtered_control(nominal, points)
                    else:
                        # Follow only scan-checked targets at a bounded recovery speed.
                        command = nominal.copy()
                        speed = self.deadlock_recovery_speed
                        command[0] = np.clip(command[0], -speed, speed)
                    if command is None and len(observed_points):
                        # The published velocity is zero when the obstacle-constrained solve fails.
                        command = np.zeros(2)

        with self.lock:
            if self.stopped or stopped or goal is not self.goal or previous_recovery is not self.recovery:
                nominal = command = None
                valid_update = False
            twist = Twist()
            if command is None:
                self.stall_count = 0
            else:
                if (previous_recovery is None) != (recovery is None):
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
                                and scan_view is not None and len(observed_points)):
                            self.stall_count = 0
                            recovery = None, None, pose[:2].copy(), now, None, None, False
                            rospy.loginfo("Unicycle CBF entered local-minima recovery")
                else:
                    self.status = self.stall_count = 0
            if valid_update:
                self.recovery = recovery
            self.velocity_pub.publish(twist)
            active_recovery = self.recovery
        if active_recovery is not None and valid_update:
            self.publish_intermediate_goal(active_recovery[0], odometry[0].frame_id, now)
        elif previous_recovery is not None:
            self.publish_intermediate_goal(None, self.body_frame, now)
        if self.marker_pub is not None:
            self.publish_footprint(now)
            self.publish_control_arrows(now, nominal, command)
            self.publish_goal_marker(goal, odometry)
            if active_recovery is not None and wall_normal is not None and valid_update:
                self.publish_wall_normal(wall_normal, odometry[0].stamp)
            elif previous_recovery is not None:
                self.publish_wall_normal(None, now)
            if gap_debug is not None and valid_update:
                self.publish_gap_candidate(*gap_debug, odometry[0].frame_id, now)
            elif previous_recovery is not None and active_recovery is None:
                self.publish_gap_candidate(None, 0.0, self.body_frame, now)

    def publish_gap_candidate(self, center, radius, frame, stamp):
        marker = Marker(
            header=Header(frame_id=frame, stamp=stamp),
            ns="unicycle_cbf_gap_candidate", type=Marker.LINE_STRIP,
        )
        marker.pose.orientation.w = 1.0
        if center is None:
            marker.action = Marker.DELETE
        else:
            marker.pose.position = Point(float(center[0]), float(center[1]), 0.04)
            angles = np.linspace(0.0, 2.0 * math.pi, 65)
            marker.points = [Point(radius * math.cos(angle), radius * math.sin(angle), 0.0)
                             for angle in angles]
            marker.scale.x = 0.02
            marker.color.r, marker.color.b, marker.color.a = 0.75, 1.0, 1.0
            marker.lifetime = rospy.Duration(1.0)
        self.gap_marker_pub.publish(marker)

    def publish_wall_normal(self, fit, stamp):
        marker = Marker(
            header=Header(frame_id=self.body_frame, stamp=stamp),
            ns="unicycle_cbf_wall_normal", type=Marker.ARROW,
        )
        marker.pose.orientation.w = 1.0
        if fit is None:
            marker.action = Marker.DELETE
        else:
            center, normal = fit
            tip = center + 0.25 * normal
            marker.points = [Point(float(x), float(y), 0.06) for x, y in (center, tip)]
            marker.scale.x, marker.scale.y, marker.scale.z = 0.015, 0.04, 0.06
            marker.color.r, marker.color.g, marker.color.a = 1.0, 0.55, 1.0
            marker.lifetime = rospy.Duration(3.0 / self.rate)
        self.wall_normal_pub.publish(marker)

    def publish_intermediate_goal(self, target, frame, stamp):
        header = Header(frame_id=frame, stamp=stamp)
        if target is not None:
            goal = PoseStamped(header=header)
            goal.pose.position = Point(float(target[0]), float(target[1]), 0.0)
            goal.pose.orientation.w = 1.0
            self.intermediate_goal_pub.publish(goal)

        if self.intermediate_marker_pub is None:
            return
        marker = Marker(header=header, ns="unicycle_cbf_intermediate_goal", type=Marker.SPHERE)
        marker.pose.orientation.w = 1.0
        if target is None:
            marker.action = Marker.DELETE
        else:
            marker.pose.position = Point(float(target[0]), float(target[1]), 0.06)
            marker.scale.x = marker.scale.y = marker.scale.z = 0.12
            marker.color.g, marker.color.b, marker.color.a = 0.9, 1.0, 1.0
            marker.lifetime = rospy.Duration(3.0 / self.rate)
        self.intermediate_marker_pub.publish(marker)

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
    rospy.init_node("unicycle_cbf_local_minima")
    try:
        UnicycleCbf().run()
    except rospy.ROSInterruptException:
        pass
