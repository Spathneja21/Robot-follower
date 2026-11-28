# FollowMap: next steps

How to carry on from Phase 1 on a new computer. The goals and claims are in
[followmap-project-plan.md](followmap-project-plan.md). **Where the two files differ,
follow this one**; the reasons are given below. Setup is in the [README](README.md).

## 1. Where things stand

Phase 1 (simulation) is done: robot, four worlds, ground-truth maps and walking person.
`check_sim.py` checks it automatically, but has only been run in `corridor`.

Still to check by hand:

- [ ] `office`, `cluttered` and `l_junction` start, and `check_sim.py` passes in each
- [ ] The person completes a lap in Gazebo, including the office doorways. This has only
      been tested offline, with the same force model.
- [ ] The walk looks natural. If the feet slide, change `animation_factor` in
      `make_worlds.py`.
- [ ] RViz and keyboard teleop work

Nothing from Phases 2–6 exists yet. slam_toolbox is installed but not configured.

## 2. Moving to the new computer

- [ ] Push the latest commit from the old computer, then clone it on the new one.
- [ ] Follow the README up to and including `check_sim.py`. Don't start new work until
      it passes.
- [ ] Have at least 40 GB free, as a rough allowance for CUDA, TensorRT, PyTorch and
      rosbags.
- [ ] Set up GPU access in Docker (see the README). Only Step D onwards needs it.
- [ ] Write down the GPU model, driver version and free disk space. Step D's versions
      depend on the GPU.
- [ ] **Find the PPO agent.** Claim 1 compares against it, but on 2026-11-29 the old
      computer's `AMR_RL_Mapping` folder held only a few logs: no code, models or `.git`.
      Look for a backup or a GitHub copy. If there isn't one, retrain it or compare
      against `explore_lite` alone and reword Claim 1.
- [ ] If you need `AMR_Practice_project` (the PPO containers mounted it), push its
      latest work too.

## 3. Order of work

Build the controller and SLAM first, using the simulator's true person position. A bug
is then clearly in control or mapping, not in the detector. Swap in real perception
later, without changing the interfaces.

| Step | Work | Original phase | Needs GPU | Estimate |
|---|---|---|---|---|
| A | Stand-in for person tracking | 2 (part) | No | 1–2 days |
| B | Follow controller and safety governor | 3 | No | 2 weeks |
| C | Scan filtering, SLAM and the A/B study | 4 | No | 2 weeks |
| D | Detector, distance estimates, EKF, TensorRT | 2 | Yes | 2–3 weeks |
| E | Nav2, `explore_lite` and PPO comparisons | 3, 4 | No | 1–2 weeks |
| F | Jetson | 5 | Jetson | 1 week |
| G | Robustness scenarios and report | 6 | Yes | 2 weeks |

Create each package when its step starts. Finish a step's exit criteria before moving on.

### Interfaces to keep fixed

| Topic | Type | Published by |
|---|---|---|
| `/person/state` | `nav_msgs/Odometry` | stand-in (A), then the EKF (D) |
| `/cmd_vel_nominal` | `geometry_msgs/Twist` | `follow_controller` |
| `/cmd_vel` | `geometry_msgs/Twist` | **only** `safety_governor` |
| `/scan_filtered`, `/scan_removed` | `sensor_msgs/LaserScan` | `scan_sanitizer` |

- `/person/state` is in the `odom` frame, at the person's **centre**, with covariance.
  Set both `frame_id` and `child_frame_id` to `odom`, so position and velocity use the
  same axes. No custom message is needed.
- Use each message's timestamp, not its arrival time. At 0.8 m/s, a 150 ms delay is a
  12 cm error.
- Subscribe to images with reliable QoS (see the README).
- Robot nodes must never use `/ground_truth/*`. Only the Step A stand-in and the
  evaluation code may.

## 4. Steps

### A. Person-tracking stand-in (`followmap_perception`)

A node that publishes `/person/state` at 50 Hz from ground truth.

- **Frames:** ground truth is in `world`, and `odom` drifts away from it. Find the person
  relative to the true robot pose, then use TF to move that into `odom`:
  `T_odom_base · T_world_base⁻¹ · p_world`. Copying the world position only works while
  odometry is perfect.
- **Velocity:** differentiate and filter the position, because `/ground_truth/person`
  always reports zero twist.
- **Parameters:** noise, delay and dropouts. Step B uses them to find how much
  perception error the controller can take, which sets the targets for Step D.

**Done when:** with noise off, it matches ground truth within 2 cm, including while the
robot turns and with odometry error switched on (Step C).

### B. Follow controller and safety governor (`followmap_control`)

#### Controller: use this law, not the original

Let `e = ρ − ρ*`, with `α` the person's bearing from the robot. `v_r` is the person's
velocity along the line of sight (positive = moving away), and `v_t` is their velocity
across it (positive = counter-clockwise):

```
ρ̇ = −v·cos α + v_r
α̇ = −ω + (v·sin α + v_t)/ρ
```

The original law only has `V̇ ≤ 0` when the person **stands still**. Once they move, it
leaves out the `v_t/ρ` turn and part of the feedforward. `v̂_person` must also be the
signed `v_r`: if it's plain speed, the robot drives into someone walking towards it. Use:

```
v = (k_ρ·e + v_r)·cos α
ω = k_α·α + (v·sin α + v_t)/ρ
```

This gives `α̇ = −k_α·α` and `ė = −k_ρ·e·cos²α + v_r·sin²α`. Since `sin²α ≤ α²`:

```
V̇ ≤ −k_ρ·cos²α·e² − (k_α − |e|·|v_r|)·α²
```

**Gain region:** take the set `V ≤ c`, with `k_ρ > 0`, `√(2c) < ρ*` (keeps `ρ > 0`, and
`|α| < π/2` because `ρ* = 1.5`) and `k_α > √(2c)·v̄`, where `v̄` is the person's top speed.
`V̇` is then negative everywhere in the set except at the target, so a trajectory that
starts inside stays inside and converges.

Ideal simulation: person walks a 2 m radius circle at 0.8 m/s, `k_ρ = 0.8`, `k_α = 2`,
with exact velocity and no limits on the robot's speed:

| Law | Final distance error | Final heading error | V ever increases? |
|---|---|---|---|
| Original, `v̂` = speed | 10.7 cm | 11.8° | yes |
| Original, `v̂` = `v_r` | 3.2 cm | 11.4° | yes |
| **Corrected** | 0.02 cm | 0.00° | no |

State what the proof doesn't cover:

- **Speed limit (1.2 m/s):** at 0.8 m/s with `k_ρ = 0.8`, `v` saturates once `e > 0.5 m`.
- **No reversing:** if the robot is too close to someone standing still, it can't back
  away, so `e` stays negative.
- **Deadband, velocity errors and the 100 Hz wheel controller:** expect the error to
  settle near zero, not exactly at it. Measure how near.

#### Safety governor

The original barrier measures distance from the robot's centre. Turning doesn't change
that distance directly, so the filter can't use `ω`, and can do nothing about something
approaching from the side. Instead, measure from a point `l = 0.10 m` ahead of
`base_footprint`. Transform scan points into the robot frame first, because the LiDAR is
at `x = 0.15`.

For each nearby obstacle point `i`, at distance `d_i` in unit direction `n_i = (n_x, n_y)`
from that point, let `h_i = d_i − d_safe`:

```
minimise   (v − v_nom)² + w·(ω − ω_nom)²
subject to n_x·v + n_y·l·ω ≤ λ·h_i + n_i·v_obs,i     for every i
           0 ≤ v ≤ 1.2,   |ω| ≤ 2
```

Rotate `v_obs` (zero for walls) into the robot frame. This is a small QP with two
variables and several constraints, not a 1-D one.

| Parameter | Start with | Why |
|---|---|---|
| `d_safe`, scan points | 0.50 m | The farthest body corner is 0.39 m from the look-ahead point, plus a 0.11 m margin. Fits the 1.4 m doors. |
| `d_safe`, person's centre | 0.80 m | Leaves 0.6 m of slack at the 1.5 m following distance |
| `λ` | 1.0 /s | Head-on, staying on the limit needs a deceleration of `λ·v`. So `λ ≤ a_max/v_max` = 1.5/1.2 = 1.25, with some left for delay. |

- **Keep `v ≥ 0`.** The LiDAR can't see the 90° behind the robot, so reversing is blind.
  Turning can also swing the tail towards something unseen. Allow reversing only after
  adding rear sensing or a short-term obstacle map.
- **Stop the robot** (`v = ω = 0`) if the QP has no solution or the last scan is over
  0.3 s old. Count each of these as a metric.
- If the person's track is lost, stop using their velocity but keep the scan constraints.
- **Don't claim an unconditional guarantee.** The simulated person ignores the robot, so
  they can walk into it when it can't move away. The result holds only while the QP has
  a solution, and depends on sensor coverage, tracking accuracy, delay and braking.
  Report those limits.

**If the person is lost:** go to where they were last seen, through the governor. Then
turn to search, and finally stop and wait. Stopping straight away, as the original plan
does once the track runs out, would strand the robot at every sharp corner.

**Tests without Gazebo:** convergence inside the gain region; a person walking in a
curve and towards the robot; and the QP with obstacles ahead, beside, in a doorway and
with no solution.

**Done when:** over five runs in each world, the robot:
- never touches a wall or the person, in runs where the person doesn't walk into it
- keeps the distance error under 0.2 m RMS on the straight `corridor` legs
- finds the person again after each `office` corner

These are starting targets. If you change one, record why.

### C. Scan filtering, SLAM and the A/B study (`followmap_slam`, `followmap_eval`)

1. **Add odometry error first.** Simulated odometry is almost perfect (0.600 m against
   0.600 m), which makes SLAM too easy. Set the multipliers in `controllers.yaml`,
   for example `wheel_separation_multiplier: 1.03`, and report the values used.
2. **`scan_sanitizer`:** remove returns near the predicted person at the scan's
   timestamp. The mask radius is 0.2 m, plus a margin that grows with the tracking
   uncertainty. Check range as well as angle, so walls in front of the person are kept.
   Beams that hit the person must become **unknown**, not free: don't replace them with
   the maximum range, which could clear the wall behind them. Test how the installed
   slam_toolbox handles `NaN` and `inf` before choosing one. `/scan_removed` holds only
   the removed points.
3. **Run the A/B on recorded data.** Two live runs never match. Record one bag per run,
   then run SLAM on it twice, once with `/scan` and once with `/scan_filtered`. Record
   `/scan`, `/tf`, `/tf_static`, `/odom`, `/person/state` and `/ground_truth/*`, with no
   SLAM running, so the bag has no `map → odom` transform. Play it back with `--clock`
   and `use_sim_time`. Use slam_toolbox's synchronous mode so a slow computer doesn't
   skip scans, and use `online_async` for live demos.
4. **Metrics** (compare against `followmap_gazebo/maps`):
   - **Ghost cells (main result):** cells SLAM marks occupied that are free in the ground
     truth and more than two cells from any true obstacle.
   - Occupied IoU, both exact and with a one-cell tolerance, because walls are thin.
     Also free-space IoU, coverage over time, final ATE and loop closures.
   - Start SLAM before the robot moves, so `map` lines up with the world. Compare using
     map coordinates, not array positions. Ignore cells that are unknown in the ground
     truth.
5. Make at least five recordings per world. Report the mean and spread of the **paired**
   differences.
6. Only add ray persistence voting if filtering alone leaves ghost cells.

Test the metrics on small hand-made maps first: identical maps, one added ghost cell, and
a map shifted by one cell.

**Done when:** one command turns a folder of bags into the A/B table and plots. If
filtering doesn't help, report that.

### D. Perception and TensorRT (`followmap_perception`)

**D1. Check the detector first.** Run YOLOv8n on frames of the simulated person from
0.8 to 8 m, from several angles. It was trained on real photos and may not recognise the
model. If recall is too low for Step B's dropout limit, try a larger model or fine-tune
on simulated frames. Do this before any TensorRT work. Ultralytics code and models are
AGPL-3.0 by default, so check the licence before adding them to this repo.

**D2. PyTorch baseline.** Log accuracy, FPS and latency. Use the same frames and timing
method for every version.

**D3. Distance estimates.** Publish all three, plus the combined one:

| Method | Watch out for |
|---|---|
| Depth | Use the full 3D point and TF. The camera is pitched 0.1 rad, so depth isn't ground distance. It measures the front of the body, so correct to the centre (about 5 cm in one reading). The sensor stops at 10 m. |
| Box height | Skip it when the box touches the image edge. At 1 m the camera sees only 0.13–1.57 m of height, so the head is cut off. |
| LiDAR | Add the 0.2 m cylinder radius to get the centre. Don't just pick the nearest cluster, which may be a wall: check it against depth and the EKF. |

**D4. EKF.** Predict at 50 Hz, and use each measurement's timestamp to handle late
images. Filter matches by Mahalanobis distance. When the person isn't seen, the
covariance must grow, because the mask and lost-person behaviour depend on it. Replace
the stand-in and rerun Steps B and C without changing them.

**D5. TensorRT.** Put it in a second Dockerfile (`FROM followmap:humble`), so the
simulation image stays small.

- **Match the Jetson.** Humble's native platform is Ubuntu 22.04, so use JetPack 6.
  JetPack 6.2 has [CUDA 12.6 and TensorRT 10.3](https://docs.nvidia.com/jetson/archives/jetpack-archived/jetpack-62/release-notes/index.html).
  Ignore the original plan's TensorRT 8.2.1 advice. Use 10.3 on the desktop too if it
  supports your GPU. It may be too old for the newest cards (such as the RTX 50 series),
  so check NVIDIA's support matrix. If you need another version, only compare precisions
  within the same machine.
- **INT8 needs calibration data.** Just passing `--int8` to `trtexec` isn't a calibrated
  INT8 model. TensorRT's older implicit INT8 method is
  [deprecated](https://docs.nvidia.com/deeplearning/tensorrt/10.x.x/inference-library/work-quantized-types.html);
  NVIDIA recommends putting quantisation (Q/DQ) nodes in the ONNX model with ModelOpt.
  Use about 200 frames, kept separate from the test frames. Try building the engine
  early: one user
  [couldn't build](https://forums.developer.nvidia.com/t/unable-to-build-model-engine-for-int8-yolov8m-quantized-using-tensorrt-model-optimizer/304710)
  a ModelOpt INT8 YOLOv8m.
- Keep the exported ONNX model, but rebuild engines on each machine. Name cached engines
  by model hash, precision, GPU and TensorRT version.
- Report accuracy next to latency. Include pre- and post-processing, and give the median
  and 95th percentile after warm-up.

**Done when:** `/person/state` runs at 25 Hz or more, distance RMSE is under 10 cm out
to 5 m, and there's a table of FP32, FP16 and INT8 speed and accuracy.

### E. Comparisons

- **Nav2 following:** use the person as a moving goal. Match the speed and acceleration
  limits, person path and `/person/state`. Compare distance variation, jerk, CPU use and
  latency. Run both with the governor, or say clearly if you don't.
- **Exploration (Claim 1):** compare with `explore_lite` (check for a Humble port; it
  also needs Nav2) and, if found, the PPO agent. Match the robot, sensors, worlds and
  speed limit, and use the same coverage measure: reachable free cells in the
  ground-truth map. The person already knows a good route and walks at 0.8 m/s. Say so,
  because that's part of what's being compared. Remove the person from the
  `explore_lite` and PPO runs, so they don't add ghost obstacles.

### F. Jetson

Run perception and control on the Jetson and Gazebo on the desktop. Use wired Ethernet
and the same `ROS_DOMAIN_ID`. Build a separate Jetson image, because the current one is
for desktop x86-64.

- **Test image transfer first.** Raw RGB and depth at 30 Hz is about 65 MB/s (roughly
  520 Mbit/s). Use gigabit Ethernet and raise `net.core.rmem_max` if images are dropped.
  If you use compression, include its delay in the results.
- Simulation time comes over the network, so `/clock` delays affect timing. To measure
  latency from image to `/cmd_vel`, time both on **one computer's clock**, or sync the
  clocks (for example with PTP) and report the error.
- Record power and `jtop` data for each precision. Increase the person's speed until the
  robot can't keep up.

### G. Robustness and report

Record a bag and metrics for each scenario: sharp corner, full occlusion, two people
crossing, sudden stop, person faster than the robot, and narrow doorway.

Three need simulator work first:

- **Two people:** each needs their own proxy and ground-truth topic, and each must ignore
  the other's proxy; `make_worlds.py` creates only one. The plugin also reads other
  actors' velocities as zero, so fix that. Only add re-ID if this scenario fails without
  it.
- **Sudden stop:** the plugin can't do a mid-route stop yet. `l_junction` only covers
  stopping at the end.
- **Faster person:** `<velocity>` is fixed at 0.8 m/s in `make_worlds.py`.

Then write the 6-page report, with demo GIFs, the derivations and their limits, the A/B
study and the speed and accuracy table.

## 5. Lessons from Phase 1

- **Don't accept a check that only nearly passes.** A 98–99% LiDAR score hid a threading
  bug that made the person vanish from up to about 10% of scans. With Gazebo's physics
  lock, they vanished from 0 of 678. The check now needs 100%. Use the same lock for
  anything else a plugin moves.
- **Test without a display too** (`xvfb-run`). That's where the bug was easiest to see.
- **Keep walls unrotated, one model each.** The person avoids each model's bounding box.
- **Regenerate the maps after changing a world.** The tests fail if they don't match.
- **If the LiDAR height or wheel size changes, update the copies.** LiDAR height is also
  in `export_ground_truth.py`, its forward offset in `check_sim.py`, and wheel size and
  spacing in `controllers.yaml`.
- **URDF comments:** a `: ` in a comment broke `gazebo_ros2_control`. The launch file now
  removes comments, so do the same in any new launch file that spawns the robot.

## 6. Starting a new session

If you're using Claude Code on the new computer, it won't remember this work. Start with:

> Read NEXT_STEPS.md, README.md and followmap-project-plan.md, then start Step A. Run
> short checks yourself, but give me the commands for long simulations.

When you finish a step, update Section 1 and record its results and any changes here.
