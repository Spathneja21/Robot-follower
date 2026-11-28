# FollowMap

A robot maps an indoor area by following a walking person, in ROS 2 Humble and Gazebo
Classic.

**Status:** Phase 1 (simulation) is built. The robot doesn't follow the person or make
maps yet.

- [NEXT_STEPS.md](NEXT_STEPS.md): what to build next. **Start here to continue the project.**
- [followmap-project-plan.md](followmap-project-plan.md): the original plan and goals.

## Set up a new computer

You need x86-64 Linux, about 10 GB of free disk space and an internet connection. ROS
and Gazebo run inside Docker, so you don't need to install them. Later phases need about
40 GB and an NVIDIA GPU.

### 1. Install Git and Docker

On Ubuntu:

```bash
sudo apt-get update
sudo apt-get install -y git docker.io
sudo usermod -aG docker $USER
```

Log out and back in, then run `docker run --rm hello-world`. Members of the `docker`
group effectively have root access, so only add users you trust. If Docker is already
installed, skip `docker.io`. For other systems, see
[Docker's install guide](https://docs.docker.com/engine/install/).

### 2. Get the code

```bash
git clone https://github.com/Spathneja21/Robot-follower.git
cd Robot-follower
```

Run the rest of the commands from this folder.

### 3. Build the Docker image

```bash
docker build -t followmap:humble docker/
```

The first build downloads the base image, `osrf/ros:humble-desktop-full`. The finished
image is about 4.2 GB. It adds Gazebo Classic, `gazebo_ros2_control`, slam_toolbox and
Xvfb (a virtual display). Rebuild it only after changing a file in `docker/`.

### 4. Build the workspace

```bash
./docker/run.sh colcon build
```

Your code is mounted into the container, not copied, so `build/`, `install/` and `log/`
are saved in `followmap_ws/`. Run this again after changing anything in
`followmap_ws/src`, then restart the simulation.

### 5. Check that it works

```bash
# World and map tests (no simulator)
./docker/run.sh bash -c 'colcon test --packages-select followmap_gazebo && colcon test-result --verbose'
```

Then start the simulation in one terminal:

```bash
./docker/run.sh ros2 launch followmap_bringup sim.launch.py gui:=false
```

**Within 15 seconds**, run the check in a second terminal, with teleop closed:

```bash
./docker/run.sh ros2 run followmap_gazebo check_sim.py
```

It should end with `All checks passed`. The check moves the robot, so restart the
simulation before running it again.

### 6. Set up the GPU (optional for now)

Phase 1 doesn't need this. TensorRT does, and it may also help if Gazebo is slow on an
NVIDIA-only computer.

1. Install the NVIDIA driver and check that `nvidia-smi` works.
2. Install the toolkit packages using
   [NVIDIA's guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
3. Set up Docker to use it. **This restarts Docker, which can stop running containers:**

   ```bash
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker
   docker run --rm --gpus all osrf/ros:humble-desktop-full nvidia-smi
   ```

4. Add `FOLLOWMAP_GPU=1` to the command that **starts** the container:

   ```bash
   FOLLOWMAP_GPU=1 ./docker/run.sh ros2 launch followmap_bringup sim.launch.py
   ```

`FOLLOWMAP_GPU=1` hasn't been tested yet, because the first computer didn't have the
toolkit. This image doesn't include CUDA or TensorRT; NEXT_STEPS.md covers those.

## Run

```bash
# Terminal 1. world: corridor | l_junction | office | cluttered
./docker/run.sh ros2 launch followmap_bringup sim.launch.py world:=corridor rviz:=true

# Terminal 2: drive the robot
./docker/run.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`docker/run.sh [command]` runs a command in the container, or opens a shell if you don't
give one. If the container is already running, it opens another session there. The
container is deleted when its **first** command ends, which also closes the other
sessions. Your code and build files are kept.

Add `gui:=false` to hide the Gazebo window. The cameras still need a display, so if the
computer doesn't have one, use a virtual one:

```bash
./docker/run.sh xvfb-run -a ros2 launch followmap_bringup sim.launch.py gui:=false
```

The person waits 15 s (simulation time), then walks at 0.8 m/s. They keep walking laps,
except in `l_junction`, where they stop at the dead end. The person **doesn't avoid the
robot**, so how it drives doesn't change their path.

## Files

| Path | Purpose |
|---|---|
| `docker/Dockerfile` | Adds the simulation packages to the ROS 2 Humble image |
| `docker/env.sh` | Loads ROS, Gazebo and the workspace in each container session |
| `docker/run.sh` | Starts or joins the container, with display, graphics and file access |
| `followmap_ws/src/followmap_description` | Robot model, sensors and wheel controller settings |
| `followmap_ws/src/followmap_gazebo` | Worlds, ground-truth maps, map tools, tests and `check_sim.py` |
| `followmap_ws/src/followmap_bringup` | Launch file and RViz layout |
| `followmap_ws/src/gazebo_sfm_plugin` | Walking-person plugin ([our changes](followmap_ws/src/gazebo_sfm_plugin/README.md)) |

## Topics

| Topic | Type | Rate |
|---|---|---|
| `/cmd_vel` | Twist (input; the robot stops after 0.5 s without one) | |
| `/scan` | LaserScan, 270°, 0.1–12 m | 10 Hz |
| `/camera/image_raw`, `/camera/depth/image_raw` (32FC1, metres) | Image, 640×480 | 30 Hz |
| `/camera/points` | PointCloud2 | up to 30 Hz (not measured) |
| `/odom`, TF `odom` → `base_footprint` | Odometry | 50 Hz |
| `/ground_truth/robot`, `/ground_truth/person` | Odometry, evaluation only | about 50 Hz |

- **Subscribe to images with reliable QoS.** With best-effort, dropped UDP fragments cut
  `/camera/image_raw` from 30 Hz to about 3 Hz (`net.core.rmem_max` was 208 KB).
- `/ground_truth/person` has a valid pose, but its twist is always zero. Differentiate
  the pose to get a velocity.

## Worlds and ground truth

Edit the layouts in `followmap_gazebo/scripts/make_worlds.py`, then regenerate the
worlds and maps, and rebuild:

```bash
./docker/run.sh bash -c 'cd src/followmap_gazebo && python3 scripts/make_worlds.py \
  && python3 scripts/export_ground_truth.py maps worlds/*.world \
  && cd /followmap_ws && colcon build'
```

The robot spawns at the world origin. If SLAM starts before the robot moves, its `map`
frame should line up with the ground-truth maps in `followmap_gazebo/maps`. The insides
of solid obstacles are marked unknown, because a LiDAR can't see them.

Gazebo actors have no physics, so a CPU LiDAR can't see them. The plugin moves an
invisible cylinder (radius 0.2 m) with the actor. The LiDAR sees the cylinder, not two
separate legs; the camera sees the animated person.

## Troubleshooting

| Problem | Try |
|---|---|
| `permission denied` for the Docker socket | Log out and back in after the `usermod` command |
| `cannot connect to X server` or no window | Run `xhost +si:localuser:$USER` on the host, or use `xvfb-run` as shown above |
| `could not select device driver ... [[gpu]]` | Finish the GPU setup above, or leave out `FOLLOWMAP_GPU=1` |
| `Package 'followmap_bringup' not found` | Run `./docker/run.sh colcon build` |
| The container is stuck | Run `docker stop followmap`, then start it again |
| `check_sim.py` says it started too late | Restart the simulation and run the check within 15 s |
| `check_sim.py` finds strange data or extra topics | The container shares your network, so stop other ROS programs on this computer or network |
| CMake errors after moving or copying the folder | Delete `build/`, `install/` and `log/` in `followmap_ws/`, then rebuild |
