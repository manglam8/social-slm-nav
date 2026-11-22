# A0 decision layer

Minimal A0 targets ROS 2 Humble and uses `llama3.2:3b` through Ollama by
default. It selects the nearest pedestrian ahead within `radius_m` (10 m by
default), builds a one-line scene prompt, and validates the generated JSON
`decision` as LEFT, RIGHT or STRAIGHT. Defaults are in
[configs/a0.yaml](../../../configs/a0.yaml).

## Frames and inputs

Robot position and yaw come from the latest available TF lookup
`lookup_transform('map', 'base_link', rclpy.time.Time())`, separately for scene
selection and navigation dispatch. Missing or invalid TF produces a throttled
warning and skips the affected operation. A failed lookup never falls back to
odometry coordinates or a previously returned pose.

A0 subscribes to `people_msgs/msg/People` on `/people` by default, configurable
through `people_topic`. A message must have been received and its
`header.frame_id` must equal `map` before A0 uses it. Positions and velocities
must actually be expressed in map coordinates; the frame label alone cannot
verify publisher correctness. Missing or non-map frame IDs skip processing.
Pedestrian coordinates are not transformed from other frames.

## Required corridor endpoint

A0 requires explicit `goal_x` and `goal_y` runtime parameters. Both must be finite
numbers in map coordinates; explicit zero is accepted. Missing, partial, boolean,
string, NaN or infinite coordinates fail startup before subscriptions, the Nav2
action client or inference timer are created. `goal_frame` must equal `map`;
other frames fail startup.

After sourcing the built workspace, run this template **from the repository
root**, supplying team-confirmed values through a parameter file or `-p`
overrides. It requires coordinates instead of providing example values:

```bash
ros2 run decision_node a0_node --ros-args --params-file configs/a0.yaml \
  -p "goal_x:=${A0_GOAL_X:?set the confirmed map endpoint x}" \
  -p "goal_y:=${A0_GOAL_Y:?set the confirmed map endpoint y}"
```

The robot endpoint coordinates remain pending confirmation from Tirth, who owns T1.5 corridor integration. The confirmed final heading is yaw 0 (facing +X) in both S1 and S2. Record confirmed
map coordinates and their source in
[DECISIONS.md](../../../DECISIONS.md). Pedestrian placements and corridor
dimensions do not establish the robot endpoint. The avoidance waypoint is placed in
corridor coordinates (lookahead_m further along +X, capped at the goal; LEFT/RIGHT lanes at
y = +/-offset_m; STRAIGHT keeps the current y) and faces +X; the robot's heading is ignored. The final endpoint uses the normalized identity
quaternion (x=0, y=0, z=0, w=1), including in endpoint-only fallback.

## Navigation behavior

A valid inferred decision submits one `NavigateThroughPoses` request to
`navigate_through_poses` with exactly two poses: the avoidance waypoint followed
by the fixed corridor endpoint. Both use frame `map`, a shared timestamp and
normalized orientations. Invalid Ollama replies do not trigger navigation.
Optional timing-metadata errors are reported separately and do not invalidate an
otherwise valid decision.

If a valid map-frame crowd message has arrived, TF is available, no eligible
pedestrian is within the radius, and no navigation goal has ever been attempted,
A0 submits a single endpoint pose. This also covers a received empty crowd and
pedestrians outside the radius, allowing initial progress in S2.

The fallback shares the inference reservation and worker coordination. It
rechecks TF and the crowd after waiting for the action server; an eligible target
then defers fallback so a later timer can infer normally. Server unavailability
before submission releases the reservation for a later tick. An actual
`send_goal_async` invocation consumes initial fallback eligibility, including if
it raises, is rejected, or its future fails. Goal acceptance and completion are
not implied by a local submission. Initial fallback is never automatically
retried after an attempt, including a regular inferred goal attempt.

When a pedestrian later enters range, normal inference remains enabled and can
submit a two-pose route replacing the endpoint route. The reservation prevents
overlapping inference and competing submissions; it does not wait for an active
navigation route to complete before a later inferred update.

## Inference output and phases

A0 publishes JSON in `std_msgs/msg/String` on `slm_decision` (`/slm_decision` in
the root namespace) for actual Ollama inference attempts, including invalid
replies. Fields include the model, prompt, raw response, parsed decision,
validity, timing, errors, `metadata_error` and local `dispatch_status`. A recorded
invalid reply is not a successful model decision.

Endpoint fallback does not call Ollama or publish `/slm_decision`. It logs
`Endpoint-only fallback dispatch: <status>` separately.

In phase 1, inference runs synchronously inside the world pause/resume context.
In phase 2, inference runs in a tracked worker while the world continues moving.
Fallback performs no model inference and does not pause the world.

## Integration still required

Python unit tests use isolated ROS and action stubs; they do not establish real
Gazebo, Nav2 or Ollama validation. Reproduction still requires Kumar's actual
T1.4 world/assets, launch commands, pedestrian configuration and topic/frame
contract, robot localization/TF chain, Nav2 configuration, confirmed endpoint and
world-control service. The `world_name` config remains `TODO_world_name`; confirm
it before phase-1 inference. Do not infer a world name or endpoint from scenario
ranges.

[Installation notes](../../../docs/install.md) and
[simulation notes](../../../sim/README.md) contain project setup context and
unfinished integration steps. A genuine `/slm_decision` capture requires real
`llama3.2:3b` inference through Ollama during an eligible pedestrian encounter;
fallback-only motion supplies no such evidence.
