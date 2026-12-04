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
sudo apt install python3-cvxopt python3-matplotlib
roslaunch ss_workshop go1_sim.launch
```

In another terminal, run `rosrun unitree_guide junior_ctrl` and press **2**, then
**5**, to enter MoveBase mode. From this package's `src/scripts` directory, run:

```bash
python3 quadruped_cbf_cvxopt.py --robot go1_sim --shape power2 --mode per_point --viz
```

Use `--mode composite` for the composite barrier. Send reference poses as
`geometry_msgs/PoseStamped` on `/command/pose` in the `odom` frame.
`rviz:=false` disables the viewer when launching the simulation.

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
- RViz shows raw LiDAR in white and the downsampled cloud in reversed Magma,
  with brighter colors for points closer to the body origin. The downsampled
  cloud and red constraint points retain the original scan frame, timestamp,
  and height to stay aligned during rotation. The green outline shows the
  configured footprint, and the blue and yellow arrows show the nominal and
  final planar commands.

## Troubleshooting

Consider opening an Issue if you have [troubles](https://github.com/AERO-TRAIN/summer_school_perception_day/issues) with the exercises of the repo.\
Feel free to use the [Discussions](https://github.com/AERO-TRAIN/summer_school_perception_day/discussions) tab to exchange ideas and ask questions.
