# CBF controllers for ground and aerial robots

`ss_workshop` is a ROS 1 package with control barrier function (CBF) controllers
for robot simulation and hardware experiments. The repository includes
point-cloud-based pose tracking for quadrupeds, wall avoidance and landing
controllers for multirotors, and Gazebo worlds and RViz configurations for
testing and visualizing controller behavior.

| Platform | Controller or workflow | Environment |
| --- | --- | --- |
| Unitree Go1 | Point-cloud CBF pose tracking with per-point or composite constraints | [Gazebo and RViz](#go1-simulation) |
| Boston Dynamics Spot | Point-cloud CBF pose tracking with a robot-specific sensor and command profile | [ROS 1 hardware integration](#spot-hardware-profile) |
| Clearpath Husky | Nonholonomic point-cloud CBF pose tracking | [Gazebo and ROS 1 hardware integration](#husky-point-cloud-cbf) |
| Multirotors | Experimental LiDAR avoidance, wall avoidance, and landing controllers | [RotorS and Gazebo scenarios](#multirotor-experiments) |

## Setup

Place this package in the `src` directory of a ROS 1 catkin workspace, build
the workspace, and source its setup script before running the examples.
The package dependencies are listed in [package.xml](package.xml). Install
the simulator or robot driver for the workflow you plan to use. The Go1
simulation uses `ros_unitree`, and the multirotor simulations use RotorS.

## Quadruped controllers

The [quadruped profiles](config/quadruped_cbf.json) define each robot's
topics, LiDAR offset, footprint, and velocity limits. The CVXPY/OSQP and CVXOPT
controllers share these profiles. Both support circular, elliptical
(`power2`), and superelliptical (`power4`) footprints, with per-point and
composite barrier modes.

For the LiDAR-based composite CBF formulation used by `quadruped_cbf`, see
the [BibTeX entries](#citations).

### Go1 simulation

The ROS 1 launch file starts Gazebo through `unitree_gazebo` and opens the
[Go1 RViz configuration](rviz_config/go1_cbf.rviz) from this package.
The Go1 simulation must publish `/velodyne_points` as `sensor_msgs/PointCloud2`.
The profile assumes an aligned LiDAR mounted at `[0.25, 0, 0.10]` m in the body
frame. The launch uses the Go1 model and world provided by the installed
`ros_unitree` checkout.

```bash
roslaunch ss_workshop go1_sim.launch
```

In another terminal, run `rosrun unitree_guide junior_ctrl` and press **2**, then
**5**, to enter MoveBase mode. Start the CVXPY/OSQP controller in a third
terminal. It needs CVXPY and OSQP available to the ROS Python interpreter.
Install `python3-matplotlib` for the RViz markers and colored point cloud
published by default. Use `viz:=false` to disable both publishers.

```bash
roslaunch ss_workshop quadruped_cbf.launch
```

The controller defaults to `robot:=go1_sim`, `shape:=power2`, and
`mode:=composite`. Use `mode:=per_point` for per-point constraints or
`shape:=power4` or `shape:=circular` to change the footprint. The simulation
launch accepts `rviz:=false` to disable the viewer. Send reference poses as
`geometry_msgs/PoseStamped` on `/command/pose` in the `odom` frame.

For the CVXOPT workflow with RViz visualization markers, start the simulation
and put Go1 into MoveBase mode as above. Install `python3-cvxopt` and
`python3-matplotlib`, then run this from the package's `src/scripts` directory:

```bash
python3 quadruped_cbf_cvxopt.py --robot go1_sim --shape power2 --mode per_point --viz
```

For the CVXOPT node, use `--mode composite` for the composite barrier.

- The CVXOPT node uses the distro Python package and shares the robot, shape,
  and barrier configuration with the CVXPY/OSQP node. CVXOPT receives
  `(-A)u <= -b` for the CBF constraint `Au >= b`. On solver failure, a
  feasibility check distinguishes conflicting constraints from a failed solve
  with feasible constraints.
- Both nodes apply output limits and optional exponential smoothing after the
  solve. Go1 uses `output_smoothing_alpha = 0.65`, so 65% of each smoothed
  command comes from the newest clipped output. Stop commands clear the
  smoothing history. Smoothing after the solve can change the barrier residual
  of the published command.
- The Go1 semi-axes are `[0.70, 0.55]` m for `power2` and `[0.60, 0.45]` m
  for `power4`. Its body-centered self-filter has half-extents `[0.40, 0.25]` m.
  The shared voxel size is 0.20 m. Go1 crops body-frame height to
  `[-0.15, 0.15]` m so nearby front-wall returns at LiDAR height survive.
- RViz shows raw LiDAR in white and the downsampled cloud in reversed Magma.
  Style the downsampled cloud separately on `/cbf/downsampled_points`. Its
  points retain the original scan frame, timestamp, and height. The markers
  on `/cbf_safe_set` show the footprint and velocity arrows.

### Spot hardware profile

The `spot` profile subscribes to `/spot/odometry/imu`,
`/spot/ouster/points`, and `/spot/command/pose`, and publishes velocity commands
to `/spot/cmd_vel`. Use the robot's ROS 1 driver and verify that the sensor
mount, odometry frame, footprint, and command topic match your setup.

```bash
roslaunch ss_workshop quadruped_cbf.launch robot:=spot shape:=power4 mode:=per_point
```

## Husky point-cloud CBF

The [unicycle controller](src/scripts/unicycle_cbf.py) tracks a pose using a
nonholonomic unicycle model. CVXOPT filters forward speed and yaw rate
against a body-fixed footprint. The Husky profile defaults to `power4` and
the Burger profile defaults to `power2`. Both default to `per_point` mode.

For the standard Husky Noetic simulation, enable the 3D LiDAR. Leave
joystick and RViz teleop idle while testing pose tracking.

```bash
HUSKY_LASER_3D_ENABLED=1 roslaunch husky_gazebo empty_world.launch
roslaunch ss_workshop unicycle_cbf.launch
```

Install `python3-cvxopt` through your system package manager or rosdep.
The launch defaults to `/points` for `PointCloud2`, `/odometry/filtered` for
odometry, and `/cmd_vel` for output through the Husky velocity mux. Override
`points`, `odometry`, `velocity`, and `body_frame` for another setup. Send a
goal in the odometry frame, after confirming the cloud and TF are available.

```bash
rostopic pub -1 /command/pose geometry_msgs/PoseStamped \
  '{header: {frame_id: odom}, pose: {position: {x: 1.0}, orientation: {w: 1.0}}}'
rosservice call /control_status
```

Status codes are `0` for tracking or pending, `1` for reached, and `2` for
stalled. Publish a nonempty string on `/stop` to hold and an empty string
to resume. The node commands zero when it lacks a fresh cloud or odometry,
TF fails, or the QP cannot produce a feasible command. Visualize the
inflated footprint on `/unicycle_cbf_footprint`.

### TurtleBot3 Burger simulation

Start the Burger simulation from this package:

```bash
roslaunch ss_workshop turtlebot3_sim.launch
```

In another terminal, with teleop idle, select the `sensor_msgs/LaserScan`
input and use the simulation's odometry:

```bash
roslaunch ss_workshop unicycle_cbf.launch profile:=burger
```

Set `body_frame` to the odometry message's `child_frame_id` if it differs.
Check that TF connects that frame to the scan's `header.frame_id`, typically
`base_scan`. If it is missing, run the robot state publisher with the Burger
URDF from the simulation. Check the transform with
`rosrun tf tf_echo base_footprint base_scan`.
The [JSON profiles](config/unicycle_cbf.json) supply the initial topics,
body frame, footprint, and self-filter settings. The default profile is
`husky`. Launch arguments such as `obstacle_type`, `obstacle_topic`,
`odometry`, `body_frame`, and `semi_axes` override profile values.
Choose `shape:=circular`, `shape:=power2` (ellipse), or `shape:=power4`
(superellipse). `mode:=per_point` applies a constraint per obstacle point.
`mode:=composite` combines the point barriers into one smooth-minimum
constraint. For example:

```bash
roslaunch ss_workshop unicycle_cbf.launch profile:=burger mode:=per_point shape:=power2
```

To try the near-identity diffeomorphism (NID) controller, launch:

```bash
roslaunch ss_workshop unicycle_cbf.launch profile:=burger controller:=nid
```

The NID controller solves in planar velocity coordinates for a virtual point
ahead of the robot. The `nid_lookahead` profile parameter defaults to 0.10 m
for Burger and 0.40 m for Husky. Its
forward speed and yaw-rate limits default to 0.30 m/s and 0.80 rad/s.
The CBF still uses the selected body-fixed footprint.
The Burger NID profile uses a position gain of 2.0, a 0.05 m position
tolerance, a 0.33 m/s nominal virtual speed limit, and a 0.25 m/s filtered
virtual component limit. That last limit can reduce the effective forward
speed below the configured command limit.

The Burger's `footprint_offset` centers the CBF footprint and self-filter
0.032 m behind the wheel axle, at the chassis collision center in the URDF.
RViz draws the footprint at the same offset.
RViz opens with the robot model, the CBF footprint, the downsampled obstacle points on
`/unicycle_cbf/downsampled_points`, and a yellow arrow showing the goal pose.
Use **2D Nav Goal** to publish a target to `/command/pose`.
The controller keeps the return with the lowest footprint barrier value in
each planar cell, including nearby returns. The cell width starts at
`voxel_size` and doubles at twice `voxel_band_range`, then doubles again
each time the range doubles. Burger uses 20 cm cells below 1.20 m and 40 cm
cells from 1.20 to 2.40 m. Husky uses 14 cm cells below 4.00 m.
Both barrier modes use this reduced set, and RViz shows the same points.
Point colors use reversed Magma based on distance from the robot. The blue
nominal and magenta filtered arrows show one second of projected translation
under each command.
Enable **Laser scan** or **Point cloud** to see the raw input.
Use `rviz:=false` to skip the viewer.
If you change `first_tb3` in the simulation launch, set the **Robot model**
display's **TF Prefix** to match.
Laser scans use the same planar range and self filters as point clouds.
The height crop applies to point clouds only.

When a nonzero nominal command produces near-zero filtered motion for about
one second and the goal is more than 0.30 m away, the controller tries a
temporary escape velocity. A failed solve also counts as stalled motion if a
return is inside the footprint. Recovery uses the closest filtered return
before voxel downsampling. It chooses an outward diagonal for a front
obstacle, a mostly forward heading with an outward component for a side
obstacle, or forward travel when the obstacle is behind. It turns in place
for large heading errors and limits yaw rate while translating according to
`deadlock_min_turn_radius`. The controller commands up to 0.10 m/s and
bypasses the CBF for that maneuver. Speed limits and
fresh-input checks still apply. Normal CBF-filtered goal tracking resumes
after 0.30 m of displacement or a 5-second timeout.
Set `deadlock_recovery_enabled:=false` at launch to disable the maneuver
for either controller, or change `deadlock_recovery_enabled` in the profile.

The experimental `local_minima` variant selects a temporary point in free
space observed by the laser scan:

```bash
roslaunch ss_workshop unicycle_cbf.launch profile:=burger controller:=local_minima
```

It checks consecutive finite returns across the entire scan for
discontinuities wide enough for the footprint. Infinite ranges do not create
gap edges. It chooses the nearest discontinuity that leads
to a clear target disk and uses alignment with the nominal travel heading
to break ties. A candidate also needs a footprint-width corridor throughout
the approach, so a clear target beyond a narrow slit is rejected. If a
direct approach is blocked, it can first move to a staging point in free
space before turning toward the gap. If the second leg is occluded, it can
make one clearance-increasing staging move and check again from the new
scan. While tracking the temporary
target, it estimates the wall normal
by sweeping from the wall-facing perpendicular to the
intermediate-goal bearing. It fits only the consecutive scan results before
the first gap at least twice the full lateral footprint width, or the end
of the sweep. `wall_follow_point_gap` can raise that threshold.
The normal sets the clearance, and the wall tangent advances the intermediate
goal along the chosen side.
The controller temporarily bypasses the CBF during recovery. Speed limits,
fresh-input checks, and the geometric path check still apply. The original
goal and CBF filtering resume when the scan shows a clear corridor to the goal.
Gap recovery requires `LaserScan` because the range readings distinguish
observed free space from unobserved directions.
While recovery is active, the controller publishes the intermediate point as
a `PoseStamped` on `/unicycle_cbf/intermediate_goal`. The bundled RViz view
shows it as a cyan marker alongside the original goal. **Wall normal**
shows the fitted normal as an orange arrow.
**Gap candidate** shows the clearance disk in purple, including when the
approach check rejects it.

Reverse is disabled by default. Set `max_reverse_speed:=0.10` to allow the
tracker to back toward goals behind the robot and align to the final yaw
after reaching the target position. The QP applies the barrier constraints.
The controller applies the yaw-rate limit first, then the signed linear speed
limit. Each limit scales both velocities together to preserve their ratio.
The published command can violate the CBF after scaling.

Before hardware use, tune the private
`semi_axes`, `self_filter_half_extents`, and `height_crop` parameters for the
actual footprint and sensor. Use speed and clearance margins appropriate
for skid and braking, and route the rover's motion commands through the
filter so other publishers cannot bypass it.

## UAV point-cloud CBF

In a sourced ROS 1 workspace, start the Pelican simulator or driver so it
provides odometry, Velodyne PointCloud2 data, and timestamped TF connecting
the LiDAR, UAV body, and odometry frames. Then launch the controller:

```bash
roslaunch ss_workshop uav_cbf.launch robot:=pelican shape:=power4 mode:=composite
rostopic pub -1 /pelican/command/pose geometry_msgs/PoseStamped \
  '{header: {frame_id: "odom"}, pose: {position: {x: 1.0, z: 1.0}, orientation: {w: 1.0}}}'
```

Use the frame from the odometry header in the pose command. The controller
also accepts the legacy UAV teleoperator's `nav_msgs/Odometry` setpoints on
`/setpoint_position` and interprets their coordinates in the odometry frame.
Use `setpoint_topic` to route those setpoints to a specific UAV or
`setpoint_topic:=''` to disable the legacy subscriber. The controller
publishes `TwistStamped` on `/pelican/vel_msg`. Choose `mode:=per_point` or
`mode:=composite` with `shape:=circular` (sphere), `elliptical`, `power2`, or
`power4`. For another UAV, set `robot:=custom` and provide full X, Y, Z
dimensions in metres with `'dimensions:=[0.6, 0.4, 0.2]'`. Set `namespace`
and topic overrides to match the driver.

The controller filters a locally level ground band from the obstacle cloud
and defaults to `min_ground_clearance:=0.40` m at the odometry origin.
Inspect `/uav_cbf/ground_height` and `/uav_cbf/obstacle_points` to check the
estimate and retained returns. When ground height is unavailable, the
controller keeps all usable returns in the obstacle filter and allows
descent subject to the obstacle constraints and velocity limits. The
ground-clearance constraint resumes when a ground estimate is available.
The node logs when ground availability changes. Ground height reports NaN
while the estimate is unavailable. Stale inputs still produce a zero command.

For a known flat floor, `fixed_ground_height` optionally supplies its
elevation in the odometry frame.

### UAV validation still open

In the Pelican Gazebo scene, verify that the LiDAR and TF are available, then
test pose and teleop goals in open space. Fly toward a visible wall in both
barrier modes, then compare descent with ground returns present, missing,
and restored. Check that the warning and recovery message each appear once
per transition. Live flight validation remains pending.

## Multirotor experiments

The [launch directory](launch/) contains RotorS and Gazebo scenarios, including
[wall](launch/mav_with_wall.launch), [box](launch/mav_with_box.launch), and
[multi-vehicle avoidance](launch/uav_avoidance.launch) setups. The
[controller scripts](src/scripts/) include LiDAR-based CBF experiments and
a dedicated script for [wall avoidance](src/scripts/wall_cbf.py).

## Support

Report bugs and setup problems in [GitHub Issues](https://github.com/viswans2132/ss_workshop/issues).
Use [GitHub Discussions](https://github.com/viswans2132/ss_workshop/discussions)
for questions and ideas.

## AERO-TRAIN summer school

This repository originated in work for the AERO-TRAIN summer school HRI day.
The workshop covered camera theory, target detection, and an introductory
ROS tutorial.

## Citations

Quadruped CBF is from my recent work on robot-centric safety for autonomous navigation in constrained and dynamic environments. [arXiv:2605.15782](https://arxiv.org/abs/2605.15782)

```bibtex
@misc{sankaranarayanan2026reactive,
  author        = {Sankaranarayanan, Viswa Narayanan and Viswanathan, Vignesh K. and Saradagi, Akshit and Satpute, Sumeet and Nikolakopoulos, George},
  title         = {Reactive Robot-Centric Safety for Autonomous Navigation in Constrained and Dynamic Environments},
  year          = {2026},
  archivePrefix = {arXiv},
  eprint        = {2605.15782},
  url           = {https://arxiv.org/abs/2605.15782}
}
```
The CBF-based controllers for UAVs are from the original tutorial and AERO-TRAIN summer school: [Original tutorial citations](https://github.com/AERO-TRAIN/exercises_summer_school_hri_day#citation)
```bibtex
@inproceedings{sankaranarayanan2023paced,
  author    = {Sankaranarayanan, V. N. and Damigos, G. and Seisa, A. S. and Satpute, S. G. and Lindgren, T. and Nikolakopoulos, G.},
  title     = {{PACED-5G}: Predictive Autonomous Control Using Edge for Drones over {5G}},
  booktitle = {2023 International Conference on Unmanned Aircraft Systems (ICUAS)},
  year      = {2023},
  pages     = {1155--1161},
  organization = {IEEE}
}

@inproceedings{seisa2025cloud,
  author    = {Seisa, Achilleas Santi and Sankaranarayanan, Viswa Narayanan and Damigos, Gerasimos and Satpute, Sumeet Gajanan and Nikolakopoulos, George},
  title     = {Cloud-Assisted Remote Control for Aerial Robots: From Theory to Proof-of-Concept Implementation},
  booktitle = {2025 IEEE 25th International Symposium on Cluster, Cloud and Internet Computing Workshops (CCGridW)},
  year      = {2025},
  pages     = {171--176},
  organization = {IEEE}
}
```
