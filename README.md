# AEROTRAIN SUMMER SCHOOL - HRI day

## Preparing the environment
**Before the start of the workshop, the student should have proper setup the laptop with the following:**
1. Docker
    - Install Docker on Ubuntu: [Docker installation guide for Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
    - In case the laptop has an Nvidia GPU, it's nice to have as well installed Nvidia Docker: [Nvidia container toolkit installation guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
    - Check docker is properly setup on laptop: open a terminal and run`docker run hello-world`
2. Foxglove
    - [Download Foxglove](https://foxglove.dev/download)
3. Terminator
    - `sudo apt-get install terminator`

## Download support files 
For convenience, a script file is provided that handles downloading the necessary data and Docker images, placing them in the correct location on your laptop. The script uses [gdown](https://github.com/wkentaro/gdown) for automatic file download.
```
./download.sh
```

## Plan for the day

- Introduction to summer school 
- Camera theory
- Target detection
- [ROS Tutorial](ros_tutorial/README.md)


## Go1 simulation and quadruped CBF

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
  The [front](in_the_front.png) and [rear](in_the_back.png) screenshots record
  the asymmetry before the height crop was widened.
- RViz shows raw LiDAR in white and the downsampled cloud in reversed Magma.
  Style the downsampled cloud separately on `/cbf/downsampled_points`. Its
  points retain the original scan frame, timestamp, and height. The markers
  on `/cbf_safe_set` show the footprint and velocity arrows.

## Troubleshooting

Consider opening an Issue if you have [troubles](https://github.com/AERO-TRAIN/summer_school_perception_day/issues) with the exercises of the repo.\
Feel free to use the [Discussions](https://github.com/AERO-TRAIN/summer_school_perception_day/discussions) tab to exchange ideas and ask questions.
