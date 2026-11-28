# FollowMap

A robot maps an indoor area by following a walking person, in ROS 2 Humble and Gazebo
Classic. The full plan is in [followmap-project-plan.md](followmap-project-plan.md).

**Status:** Phase 1 (simulation) is built. Packages for later phases are added when
their phase starts.

## Setup

```bash
docker build -t followmap:humble docker/
./docker/run.sh colcon build
```

`docker/run.sh [command]` runs a command, or opens a shell, in the container. If the
container is already running, it opens another session in the same one.

## Run

```bash
# Terminal 1. world: corridor | l_junction | office | cluttered
./docker/run.sh ros2 launch followmap_bringup sim.launch.py world:=corridor rviz:=true

# Terminal 2: drive the robot
./docker/run.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Add `gui:=false` to run without the Gazebo window. The cameras still need an X display;
on a machine without one, put `xvfb-run -a` before `ros2 launch`.

The person waits 15 s (sim time), then walks at 0.8 m/s. They loop forever, except in
`l_junction`, which is a dead end where they stop. The person **does not avoid the
robot**, so that their path is the same however the robot drives.

## Test

```bash
# Worlds and ground-truth maps (no simulator)
./docker/run.sh bash -c 'colcon test --packages-select followmap_gazebo && colcon test-result --verbose'

# Phase 1 exit criteria: run within 15 s of launching, with teleop closed
./docker/run.sh ros2 run followmap_gazebo check_sim.py
```

## Topics

| Topic | Type | Rate |
|---|---|---|
| `/cmd_vel` | Twist (input; the robot stops after 0.5 s without one) | |
| `/scan` | LaserScan, 270°, 0.1–12 m | 10 Hz |
| `/camera/image_raw`, `/camera/depth/image_raw` (32FC1, metres) | Image, 640×480 | 30 Hz |
| `/camera/points` | PointCloud2 | 30 Hz |
| `/odom`, TF `odom` → `base_footprint` | Odometry | 50 Hz |
| `/ground_truth/robot`, `/ground_truth/person` | Odometry, evaluation only | 50 Hz |

- **Subscribe to images with reliable QoS.** With best-effort, dropped UDP fragments cut
  `/camera/image_raw` from 30 Hz to about 3 Hz (`net.core.rmem_max` was 208 KB).
- `/ground_truth/person` has a valid pose, but its twist is always zero. Differentiate
  the pose to get a velocity.

## Worlds and ground truth

Edit the layouts in `followmap_gazebo/scripts/make_worlds.py`, then regenerate:

```bash
./docker/run.sh bash -c 'cd src/followmap_gazebo && python3 scripts/make_worlds.py \
  && python3 scripts/export_ground_truth.py maps worlds/*.world'
```

The robot spawns at the world origin, so SLAM's `map` frame lines up with the
ground-truth maps in `followmap_gazebo/maps`. The insides of solid obstacles are marked
unknown, because a LiDAR can't see them.

## The person

Gazebo actors have no physics, so a CPU LiDAR can't see them. Our
[plugin fork](followmap_ws/src/gazebo_sfm_plugin/README.md) moves an invisible collision
cylinder (radius 0.2 m) with the actor. The LiDAR sees the cylinder, not two separate
legs; the camera sees the animated person.
