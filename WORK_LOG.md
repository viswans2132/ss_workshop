# Work log

## 2026-12-11

- Added the ROS 1 `uav_cbf` workflow on `dev_resolve`. The 3D CVXOPT node
  supports Pelican and custom dimensions, per-point and composite barriers,
  timestamped LiDAR TF, and both pose commands and legacy UAV teleop setpoints.
- Ground clearance defaults to 0.40 m when the floor is known. When ground
  returns are insufficient, the controller retains obstacle and velocity
  constraints and permits descent. Ground availability is logged once per
  transition. A known floor height can also be supplied explicitly.
- Synthetic checks covered ground and obstacle separation, descent with
  unknown ground, recovery of the floor constraint, and log transitions.
- **Pending UAV validation:** Run the LiDAR-equipped Pelican in Gazebo. Verify
  hover, teleop, wall braking in both barrier modes, and descent as the floor
  estimate is lost and regained. Hardware testing remains pending.

## 2026-12-08

### Completed

- Tested `unicycle_cbf` with TurtleBot3 Burger and created separate robot profiles for Husky and TurtleBot3 Burger.
- Ported all functionalities from `quadruped_cbf` to `unicycle_cbf`, including:
  - Circular, `power2`, and `power4` safety footprints.
  - Per-point and composite CBF formulations.
  - Range-dependent voxel downsampling.
  - LaserScan and PointCloud2 compatibility.
  - RViz visualization of safety footprints, obstacle points, and nominal and filtered velocity commands.
- Added reverse pose tracking with configurable forward and reverse velocity limits.
- Observed frequent local minima with the direct unicycle CBF formulation. Implemented and tested the Nonholonomic Integrator Dynamics (NID) transformation in `unicycle_cbf_nid`, which improved navigation in most tested scenarios.
- Identified a limitation of the NID-based approach in the presence of sensor noise. When an obstacle point accidentally enters the safety region, particularly along the lateral (Y) axis of the robot frame, the limited lateral maneuverability of the UGV can cause persistent trapping, even when the goal is directly ahead.
- Implemented a short recovery mechanism for both direct and NID-based controllers. The mechanism:
  - Identifies the closest obstacle point and determines an escape direction.
  - Temporarily bypasses CBF filtering while retaining velocity limits, input freshness checks, and stop handling.
  - Resumes nominal goal tracking after 0.30 m of displacement or 5 s.
- Applied range-dependent voxel downsampling to both nearby and distant obstacle points. Both CBF modes use the same reduced point cloud visualized in RViz.

### Controller parameters — TurtleBot3 Burger

| Parameter | Value |
|---|---:|
| Initial voxel size | 0.20 m |
| CBF gain | 0.3 |
| Direct maximum forward velocity | 0.33 m/s |
| Direct maximum yaw rate | 0.8 rad/s |
| NID nominal virtual velocity limit | 0.33 m/s |
| NID filtered virtual velocity limit | 0.25 m/s |
| Recovery displacement | 0.30 m |
| Recovery timeout | 5 s |

### Observations and limitations

- The NID-based controller handles most tested navigation scenarios better than the direct unicycle formulation.
- The short recovery mechanism resolves most observed trapping scenarios caused by noisy obstacle points entering the safety footprint.
- The recovery mechanism temporarily bypasses the CBF and therefore does not retain its formal safety guarantees during recovery.
- The current recovery mechanism is insufficient for environment-induced local minima, such as U-shaped obstacles.
- The QP considers only CBF inequalities, with actuator limits imposed outside the optimization. Consequently, post-optimization saturation can lead to unnecessary stops even when a feasible control input exists within the actuator limits.

### Verified

- Tested unicycle CBF navigation with TurtleBot3 Burger.
- Synthetic tests covered recovery triggering, front and lateral escape directions, turning-radius limits, and resumption of normal CBF filtering.
- Isolated ROS tests of the NID controller demonstrated in-place rotation for frontal obstacles and forward motion away from lateral obstacles.
- Synthetic tests verified reverse goal tracking, rear obstacle avoidance, final yaw alignment, and rejection of commands that violate CBF constraints after saturation.

### Ongoing work

- Investigate frontier-based and Bug2-based local minima recovery mechanisms to address geometrically induced trapping.
- Integrate systematic local minima detection and recovery with the existing CBF framework.
- Further validate reverse tracking and recovery behavior in simulation.
- Investigate incorporating actuator limits directly into the QP.

### Start here on 2026-12-09

1. **ROS 2 — `quadruped_cbf`**
   - Build and launch the ported controller.
   - Verify sensor inputs, TF transformations, CBF filtering, and velocity commands.
   - Test obstacle avoidance and pose tracking in simulation.

2. **ROS 2 — `unicycle_cbf_nid`**
   - Build and launch the NID-based unicycle controller.
   - Verify functionality against the ROS 1 implementation.
   - Test nominal navigation, obstacle avoidance, and short recovery behavior.

3. Document the ROS 2 validation results and identify any inconsistencies between the ROS 1 and ROS 2 implementations.

Frontier-based and Bug2-based local minima recovery will be addressed later.

## 2026-12-07

### Completed

- **ROS 1, `ss_workshop`** (`dev_resolve` at `8c043d8`). Added [`unicycle_cbf.py`](src/scripts/unicycle_cbf.py) and its [launch file](launch/unicycle_cbf.launch). Husky is the first documented setup. The pose tracker turns toward the goal, drives forward, and aligns to the final heading. CVXOPT filters forward speed and yaw rate using one constraint per point and a body-fixed `power4` footprint. Timestamped TF compensates for rover motion since the cloud was captured. Reverse is disabled by default.
- **Documentation** (`67c206f`, `0c290ad`). Reworked the workshop README around the robot controllers and moved the AERO-TRAIN background to the end.
- **ROS 2, `pcl_cbf`** (`main` at `8350340`). Ported the quadruped controller, switched to CVXOPT via rosdep, and pushed the controller and service interface packages to the private repository. Both packages sit directly under the repository root.

### Verified

- ROS 1 solver checks covered the unicycle barrier derivative, forward and yaw constraints, infeasibility, and a goal to the rover's side.
- A live ROS 1 smoke test with synthetic TF, odometry, and clouds passed clear-path motion, obstacle braking, and stopping on stale data.
- Verified launch discovery after renaming the node to `unicycle_cbf`.
- ROS 2 standalone solver checks passed for all 12 robot, footprint, and CBF mode combinations.

### Pending

- Husky Gazebo validation with 3D LiDAR.
- ROS 2 build and simulation validation.
- Hardware validation.

## **TO DO NEXT**

- Complete the porting of `quadruped_cbf` and `unicycle_cbf` (including the NID-based formulation) to ROS 2.
- Build and test both controllers inside a Docker container.
- Integrate the controllers with the onboard sensors on the respective hardware platforms.
- Validate obstacle avoidance, pose tracking, and recovery mechanisms through hardware experiments.
