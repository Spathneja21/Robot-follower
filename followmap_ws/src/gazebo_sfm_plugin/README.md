# gazebo_sfm_plugin (FollowMap fork)

Forked from [robotics-upo/gazebo_sfm_plugin](https://github.com/robotics-upo/gazebo_sfm_plugin)
`galactic` @ `4e84fed`, with the header-only
[lightsfm](https://github.com/robotics-upo/lightsfm) @ `b30327c` vendored in
`include/lightsfm`. Both are BSD-3-Clause; licences are kept alongside the code.
Media, example worlds and launch files were dropped. `lightsfm` is unmodified.

Changes to the plugin:

- **Obstacle points.** Upstream passes the actor *position* as the ray *direction* to
  `BoundingBox().Intersect()`, so the returned "closest point" is wrong. It is now the
  point on each model's XY bounding box closest to the actor. Every model within 2 m
  contributes, not just the nearest, so the force doesn't flip sides mid-corridor.
  Boxes are per **model** and axis-aligned: make each wall its own unrotated model.
- **`<collision_proxy>name</collision_proxy>`** moves the named model with the actor.
  Actors have no physics, so this is what makes the person visible to a `ray` LiDAR.
  The move holds Gazebo's physics mutex. Without it, the LiDAR thread sometimes missed
  the person completely (up to about 10% of scans).
- **`<start_delay>seconds</start_delay>`** (sim time) holds the actor at its start pose.
- **`Reset()`** restores the start position and clears the goals instead of appending
  them again.
