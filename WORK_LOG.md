# Work log

## 2026-12-08

### Burger short recovery and scan downsampling

- Applied range-dependent voxel downsampling to nearby returns as well as
  distant ones. Burger starts at 0.20 m per cell, and both CBF modes use the
  same reduced cloud shown in RViz.
- Added a short recovery maneuver to both direct and NID control for stalls
  such as a noisy return appearing inside the footprint. The controller
  uses the closest return to choose an escape heading and temporarily
  bypasses the CBF, retaining speed limits, fresh-input checks, and stop
  handling. The original goal resumes after 0.30 m of displacement or 5 s.
- Set the Burger barrier gain to 0.3. The direct limits are 0.33 m/s forward
  and 0.8 rad/s yaw. The NID nominal and filtered virtual velocity limits
  are 0.33 m/s and 0.25 m/s, respectively.
- Synthetic checks covered the recovery trigger, front and side escape
  directions, the turning-radius limit, and resuming normal filtering.
  The isolated ROS NID smoke test produced an in-place turn for the front
  case and forward motion away from the side return. Live Gazebo behavior
  remains unverified.

### Earlier work

- Added the TurtleBot3 Burger simulation launch and the Burger unicycle CBF
  profile. The controller accepts LaserScan and PointCloud2 and uses timestamped
  TF to project obstacles into the robot frame.
- Added circular, power2, and power4 footprints with per-point and composite
  barriers (`a30293a`). The RViz view shows the selected footprint, reversed
  Magma obstacle points, and the blue nominal and magenta filtered commands.
- Added opt-in reverse pose tracking. The QP now uses only CBF inequalities.
  The controller limits the nominal and solved commands outside the QP and
  stops if the limited result violates the barrier. This can stop the robot
  even when another command within the actuator limits would satisfy the CBF.
- Verified with synthetic inputs that the controller tracks a rear goal in
  reverse, slows for a rear obstacle, aligns to goal yaw, and rejects commands
  that violate the barrier after saturation. Tested both barrier modes.
- Next, test forward and reverse tracking in Burger Gazebo, first in open space
  and then near a rear obstacle. Use
  `roslaunch ss_workshop unicycle_cbf.launch profile:=burger shape:=power2 mode:=per_point max_reverse_speed:=0.10`.
  Live validation of the reverse tracking and RViz changes remains open.

## 2026-12-07

### Completed

- **ROS 1, `ss_workshop`** (`dev_resolve` at `8c043d8`). Added
  [`unicycle_cbf.py`](src/scripts/unicycle_cbf.py) and its
  [launch file](launch/unicycle_cbf.launch). Husky is the first documented setup.
  The pose tracker turns toward the goal, drives forward, and aligns to the final
  heading. CVXOPT filters forward speed and yaw rate using one constraint per
  point and a body-fixed `power4` footprint. Timestamped TF compensates for
  rover motion since the cloud was captured. Reverse is disabled by default.
- **Documentation** (`67c206f`, `0c290ad`). Reworked the workshop README around
  the robot controllers and moved the AERO-TRAIN background to the end.
- **ROS 2, `pcl_cbf`** (`main` at `8350340`). Ported the quadruped controller,
  switched to CVXOPT via rosdep, and pushed the controller and service interface
  packages to the private repository. Both packages sit directly under the
  repository root.

### Verified

- ROS 1 solver checks covered the unicycle barrier derivative, forward and yaw
  constraints, infeasibility, and a goal to the rover's side. A live ROS 1 smoke
  test with synthetic TF, odometry, and clouds passed clear-path motion, obstacle
  braking, and stopping on stale data. Verified launch discovery again after
  renaming the node to `unicycle_cbf`.
- ROS 2 standalone solver checks passed for all 12 robot, footprint, and CBF mode
  combinations. The ROS 2 build and Gazebo run remain open.

### Start here on 2026-12-08

1. **Bring up Husky and its 3D LiDAR in ROS 1 Gazebo.** In two sourced
   terminals, run the following commands. Keep joystick and RViz teleop idle
   during pose tracking.

   ```bash
   HUSKY_LASER_3D_ENABLED=1 roslaunch husky_gazebo empty_world.launch
   roslaunch ss_workshop unicycle_cbf.launch
   ```

2. Check that `/points` publishes `PointCloud2`, `/odometry/filtered` publishes
   odometry in `odom` with child frame `base_link`, and the cloud frame has a TF
   path to `base_link`. Inspect the footprint in RViz on
   `/unicycle_cbf_footprint`.
3. Send a goal to the rover's side in open space. Confirm it turns, drives, and
   aligns with the final yaw while `/cmd_vel` carries only `linear.x` and
   `angular.z`. Then add a wall for a straight approach and place an obstacle
   near a front corner for an in-place turn. Check that the filter limits a
   turn toward the obstacle and permits a turn away when there is clearance.
4. Tune the footprint, self-filter, and height crop against the simulated rover
   and point cloud. Gazebo and hardware behavior are still unverified.
