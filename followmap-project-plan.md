# FollowMap — Person-Following Mapping Robot

**Objective:** A robot maps an unknown indoor area by following a walking human in simulation. The human's path becomes the exploration policy; the map is the deliverable.

**Stack:** ROS 2 Humble · Gazebo · slam_toolbox · control theory (Lyapunov-stable follow controller + CBF safety filter) · ONNX → TensorRT for person detection and distance estimation · NVIDIA Jetson for edge deployment

---

## 1. Existing repositories

Person-following robots in ROS 2 are well-trodden; person-following **as a mapping strategy** is not. Components can be lifted, but the framing is original.

| Repo | What to take | Gap |
|---|---|---|
| [guilinmini/ros2-human-following-sim](https://github.com/guilinmini/ros2-human-following-sim) | Gazebo sim + RGB-D perception + person tracking + Nav2 + SLAM Toolbox, with a separate `mapping.launch.py` that brings up SLAM Toolbox while following. Closest architectural twin. | Detection is OpenCV HOG — no ONNX/TensorRT, no dynamic-obstacle filtering in SLAM |
| [Hunggh06/Robot-FollowGuard](https://github.com/Hunggh06/Robot-FollowGuard) | ROS 2 Humble, YOLOv8 + IoU tracker, AprilTag identity confirmation, person-to-LiDAR association, SLAM Toolbox, Nav2, guarded velocity path. LiDAR-association and velocity-guard code directly reusable. | Hardware-centric (phone camera, ESP32), no TensorRT |
| [jack2148/navigation_stack_lab](https://github.com/jack2148/navigation_stack_lab) | Person-tracking mode that preempts Nav2 and follows via a P-controller on RealSense depth, resuming patrol when the person disappears; EKF odometry fusion, slam_toolbox, AMCL | Real hardware, no sim; controller is a bare P |
| [atom-robotics-lab/Person-Follower](https://github.com/atom-robotics-lab/Person-Follower) | ROS 2 simulation package for a differential-drive person-follower with Kinect-based detection/tracking — clean minimal sim baseline | No SLAM, no optimized inference |
| [vedantparnaik/followme-bot](https://github.com/vedantparnaik/followme-bot) | Re-ID that keeps the lock on the right person when others cross the frame, ~2.6 m standoff, plus a 2-D simulator with crossing scenarios | Not a mapping project |
| [D-Robotics/body_tracking](https://github.com/D-Robotics/body_tracking) | Gazebo + TurtleBot3 human-following demo on Humble | Toy-grade |

### Component sources

**Person in simulation**
- [robotics-upo/gazebo_sfm_plugin](https://github.com/robotics-upo/gazebo_sfm_plugin) — pedestrians driven by the Social Force Model, reacting to obstacles and other persons, with per-actor waypoint trajectories. The `galactic` branch is the ROS 2 version. **Primary choice.**
- [hunav_sim](https://github.com/robotics-upo/hunav_sim) + [hunav_gazebo_wrapper](https://github.com/wnsrl970219/hunav_gazebo_wrapper) — Gazebo plugin controls human movement through ROS 2 services
- [blackcoffeerobotics/gazebo-ros-actor-plugin](https://github.com/blackcoffeerobotics/gazebo-ros-actor-plugin) — drive actors with position or velocity commands (for manual teleop of the human)
- [JiangweiNEU/actor_collisions](https://github.com/JiangweiNEU/actor_collisions) — enabling and scaling collisions for an animated actor

**TensorRT inference**
- [NingMingHao/Yolov8TensorrtRos](https://github.com/NingMingHao/Yolov8TensorrtRos) — C++ node that converts ONNX to an engine on first launch and post-processes the YOLOv8 Nx84x8400 output; tested on Jetson Orin. **Primary choice.**
- [Isaac ROS YOLOv8](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_object_detection/isaac_ros_yolov8/index.html) — YOLOv8 ONNX converted to a TensorRT engine and run via the Isaac ROS TensorRT node. Humble only, Jetson or x86_64 with an NVIDIA GPU — matches the stack exactly.
- [mgonzs13/yolov8_ros](https://github.com/mgonzs13/yolov8_ros) — easy PyTorch fallback with 3D detection from depth images, for the Week-1 baseline

**Verdict:** no repository does follow-to-map with dynamic-aware SLAM and a TensorRT distance pipeline. Build it, forking `gazebo_sfm_plugin` for the human and `Yolov8TensorrtRos` for inference.

---

## 2. Thesis

A robot maps an unknown indoor area by following a walking human, using the human's path as the exploration policy. The human is simultaneously the goal and the biggest threat to map quality, since a moving body writes phantom obstacles into the occupancy grid. The project's real content is resolving that tension.

### Three claims to defend

1. Human-guided exploration reaches a target coverage faster than frontier exploration in corridor-dominant layouts — benchmark against the existing `RL_Area_Mapping` PPO agent and `explore_lite`.
2. Filtering the tracked human out of the LiDAR scan before SLAM measurably reduces map error, quantified as occupancy IoU against ground-truth world geometry.
3. A TensorRT-quantized distance estimator holds the safety standoff at frame rates a PyTorch pipeline cannot, on Jetson.

---

## 3. Architecture

```
gazebo_sfm_plugin (actor) ──┬─> /camera/image_raw ──> trt_person_detector ──> /person/detections_2d
                            ├─> /camera/depth      ──┘        │
                            └─> /scan ──────┬────────────────> person_state_estimator (EKF)
                                            │                        │ /person/state (x,y,vx,vy)
                                            │                        ├──> scan_sanitizer ──> /scan_filtered ──> slam_toolbox ──> /map
                                            │                        └──> follow_controller ──> /cmd_vel
                                            └────────────────────────────> safety_governor (veto layer)
```

### Package layout — one workspace, `followmap_ws`

| Package | Contents |
|---|---|
| `followmap_description` | Diff-drive URDF/xacro: 2D LiDAR + RGB-D, `gazebo_ros2_control` diff-drive plugin |
| `followmap_gazebo` | Worlds (corridor, office, L-junction, cluttered room), actor SDF with waypoints, ground-truth occupancy export script |
| `followmap_perception` | `trt_person_detector` (C++), ONNX→engine builder, depth+LiDAR fusion, EKF tracker |
| `followmap_slam` | `scan_sanitizer` node, slam_toolbox config |
| `followmap_control` | `follow_controller`, `safety_governor` |
| `followmap_eval` | Metrics, rosbag harness, plotting |
| `followmap_bringup` | Launch files, params |

---

## 4. Phase 1 — Simulation foundation (Week 1–2)

Build the URDF and worlds first; everything downstream is debugged against them.

- Diff-drive robot: LiDAR (10 Hz, 270°) + RGB-D (30 Hz, 640×480). Pitch the camera slightly down so a person at 1 m is still in frame.
- Spawn the actor with `gazebo_sfm_plugin`, cyclic waypoints through the world.
- **Critical gotcha:** Gazebo actors inherit no physics properties — no collisions, no forces. The actor is therefore invisible to the LiDAR, which breaks both person-association and the dynamic-filtering experiment. Fix with the `actor_collisions` approach, or attach an invisible collision cylinder slaved to the actor pose. Verify in RViz that a human-shaped blob appears in `/scan` before going further.
- Export ground-truth occupancy from the world SDF to a PGM. Needed for every metric later — do not defer it.
- Animations with X-axis displacement like `walk.dae` animate the skeleton while following a trajectory; ones without it won't move. If the walking animation isn't synced with the actor world pose the actor appears to slide rather than walk — set `<interpolate_x>true</interpolate_x>`.

**Exit criteria:** teleop the robot, actor walks a loop, both robot and person appear in `/scan`, TF tree clean.

---

## 5. Phase 2 — Perception baseline, then TensorRT (Week 3–4)

Two stages deliberately: get a working follower before optimizing, so there is a correctness reference for the quantized model.

1. **Baseline** — `yolov8_ros` with PyTorch, person class only. Log FPS and latency. This is the comparison row in the results table.
2. **ONNX export** — `yolo export model=yolov8n.pt format=onnx opset=12 imgsz=640`. Inspect input/output binding names in Netron; the TensorRT node needs those names and dimensions.
3. **Engine build** — `trtexec` to FP16 and INT8. INT8 needs a calibration set: ~200 frames of the sim actor, which also makes calibration domain-matched. Cache the `.plan`, keyed on GPU + TRT version.
4. **Distance estimation — three channels, fused**, because each fails differently:
   - *Depth:* median of the depth patch inside the bbox's central 50% — rejects background bleed at box edges
   - *Bbox geometry:* pinhole with assumed human height, `Z = f·H_real / h_px`. Works when depth drops out at range.
   - *LiDAR:* project the bbox bearing into the scan, cluster points in that angular sector, take the nearest cluster centroid. Most accurate laterally, and the channel that actually governs collision.

   Publish all three plus the fused estimate — the disagreement plot is a strong report figure.
5. **EKF tracker** — constant-velocity state `[x, y, vx, vy]` in `odom`, giving velocity for controller feedforward and riding through 10–20 missed detections. Gate associations by Mahalanobis distance; add an appearance embedding or re-ID only when testing with multiple actors.

**Exit criteria:** `/person/state` stable at ≥25 Hz, distance RMSE < 10 cm against Gazebo ground truth out to 5 m, measured FP32/FP16/INT8 latency table.

---

## 6. Phase 3 — Control (Week 5–6)

The differentiator: the repos above mostly use a bare P-controller or hand everything to Nav2.

**Plant.** Unicycle model, state error in the person-relative polar frame: range `ρ`, bearing `α`, desired standoff `ρ* = 1.5 m`.

**Primary controller — feedback + feedforward:**

```
v = k_ρ·(ρ − ρ*)·cos(α) + v̂_person·cos(α)      # feedforward from EKF velocity
ω = k_α·α + k_ρ·sin(α)·cos(α)·(ρ − ρ*)/ρ
```

Prove local asymptotic stability with `V = ½(ρ−ρ*)² + ½α²`; show `V̇ ≤ 0` under gain conditions and derive the admissible gain region. That derivation is the control-theory contribution — state it formally, then show the simulated trajectory converging inside the predicted region. Deadband around `ρ*` to stop limit-cycling.

**Safety layer.** Collision avoidance does not belong buried in the gains. Add a control-barrier-function filter on top: `h(x) = d_min(x) − d_safe`, solving a 1-D QP each cycle for the minimally-modified `(v, ω)` satisfying `ḣ ≥ −λh`, where `d_min` comes from the fused person distance and the raw scan. Clean separation: tracking performance in the nominal controller, hard guarantees in the filter. Falls back to in-place rotation when the person is behind the FOV edge, and to hold-and-wait when occluded past the EKF horizon.

**Comparison arm.** Also run Nav2 with the person as a continuously-updated goal pose (the `navigation_stack_lab` approach). Compare standoff variance, path smoothness, CPU load. Beating Nav2-as-follower on latency and jerk is a cheap, credible result.

---

## 7. Phase 4 — Dynamic-aware SLAM (Week 6–7)

The novel piece. `slam_toolbox` in `online_async` mode, fed `/scan_filtered`.

`scan_sanitizer` takes `/scan` and `/person/state` and masks the angular sector subtended by the tracked human — radius plus a margin scaled by range uncertainty — publishing both a filtered scan and the removed points on a debug topic. Worthwhile extension: short-horizon ray persistence voting, where a return must be seen across *k* consecutive scans from differing viewpoints before becoming occupied.

**The A/B.** Identical actor trajectory, `/scan` vs `/scan_filtered`. Metrics against the ground-truth PGM:

- Occupancy IoU and free-space IoU
- Count of spurious occupied cells in genuinely-free regions — the "ghost trail" count, and the headline number
- Pose-graph loop-closure count and final ATE
- Coverage fraction vs time, against `explore_lite` and the PPO agent

---

## 8. Phase 5 — Edge deployment (Week 8)

Run perception + control on Jetson (Orin Nano, or the AGX Orin from CAIR), Gazebo on the host, connected over DDS on one subnet.

Measure: per-stage latency, end-to-end detection→`cmd_vel`, power draw at each precision, and the largest person speed the loop can track before standoff diverges. Report `jtop` traces. A latency-vs-tracking-error curve across FP32/FP16/INT8 is the figure that makes this read as engineering rather than a demo.

---

## 9. Phase 6 — Robustness and writeup (Week 9–10)

Scripted scenarios, each a rosbag plus a metric row:

- Sharp corner — person leaves FOV
- Full occlusion behind a pillar
- Two actors crossing — tests re-ID
- Person stops abruptly — tests standoff overshoot
- Person walks faster than `v_max` — graceful degradation
- Narrow doorway — CBF against wall and person simultaneously

---

## 10. Risks

| Risk | Mitigation |
|---|---|
| Actor invisible to LiDAR (physics-free) | Collision proxy in Phase 1, verified before anything else |
| TensorRT/CUDA version conflicts on Humble | Docker from the start; pin JetPack ↔ TRT ↔ ONNX opset. TRT 8.2.1 supports ONNX 1.9.0, max opset 14 — check the TRT version's opset ceiling before exporting |
| Sim-only perception doesn't transfer | Be explicit that this is a simulation study; optionally validate the detector on one real RGB-D bag |
| Scope creep into Nav2 | Nav2 is a comparison baseline only, not a dependency |
| Controller tuning eats weeks | Derive the gain region analytically first, then sweep inside it |

---

## 11. Deliverables

- GitHub repo with the six packages and a Docker image
- The A/B map-quality study
- The precision/latency table
- A Lyapunov + CBF derivation section
- Demo GIFs per scenario
- 6-page report

The dynamic-filtering result plus the CBF safety layer is enough for a workshop paper or an ICRA late-breaking abstract.
