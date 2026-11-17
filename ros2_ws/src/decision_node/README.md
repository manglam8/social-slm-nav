# A0 decision layer

Minimal A0 targets ROS 2 Humble and uses `qwen2.5:0.5b` through Ollama by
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
dimensions do not establish the robot endpoint. The avoidance waypoint retains
the latest robot yaw under the current
straight-corridor policy. The final endpoint uses the normalized identity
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
`qwen2.5:0.5b` inference through Ollama during an eligible pedestrian encounter;
fallback-only motion supplies no such evidence.

## A1 runtime framework (opt-in; not live-simulation validated)

`prompt_stage` is a read-only startup parameter: `A0` (default) or `A1`.
The node name remains `a0_decision_node`, and the executable remains `a0_node`.
`configs/a0.yaml`, A0 prompt/schema, selection and navigation behavior are
unchanged. A0 creates no odometry subscription or A1 clock-jump handler.

A1 adds a `nav_msgs/msg/Odometry` subscription only when selected. These startup
settings use read-only ROS parameter descriptors; update requests are rejected.
Restart the node to change the A1 configuration:

| Parameter | Default | Contract |
| --- | --- | --- |
| `a1_odom_topic` | empty | Must explicitly identify the measured-velocity publisher. |
| `a1_input_contract` | `unverified` | Blocks every A1 scene until publisher contracts are independently verified; only other accepted value is `verified_sim_time`. |
| `a1_max_observation_age_s` | `0.5` | Finite, positive, at least 1 ns and at most 60 s. This framework default is not calibrated for the live simulator. |
| `a1_history_size` | `100` | Integer 1–10000; bounds retained odometry records. |
| `a1_prediction_horizon_s` | `10.0` | Finite, nonnegative constant-velocity prediction horizon. |

A1 requires `use_sim_time=true` and `phase=2`. Phase 1 is rejected for A1 because
pausing/resuming HuNavSim is documented to disrupt motion; A0 phase behavior is
preserved. A1 additionally stops using inputs if simulation time is disabled
later. A sample invocation that **keeps the unverified gate closed** is:

```bash
ros2 run decision_node a0_node --ros-args --params-file configs/a0.yaml \
  -p "goal_x:=${A0_GOAL_X:?set the confirmed map endpoint x}" \
  -p "goal_y:=${A0_GOAL_Y:?set the confirmed map endpoint y}" \
  -p prompt_stage:=A1 -p phase:=2 \
  -p "a1_odom_topic:=${A1_ODOM_TOPIC:?set the confirmed odometry topic}"
```

`a1_input_contract=verified_sim_time` is an operator assertion about verified
publishers, not something the node can establish from timestamps or frame labels.
Do not set it for the currently documented HuNavSim `/people` input. Before
setting it, establish all of the following:

- People stamps represent observation time in the same ROS simulation clock as
  odometry, TF and the node, and both velocities are measured per simulation
  second. Receipt time, changing real-time factor and a guessed clock offset
  cannot establish this contract.
- People positions and absolute velocities are in `map`, with metres and m/s.
  Odometry parent is exactly `odom`, child/twist frame and twist origin exactly
  `base_link`; twist must represent measured planar robot motion, not a command
  or an unpopulated default. A measured zero is valid; no missing value is filled.
- `map` and `odom` represent fixed reference axes/origins related by a stable
  rigid transform over the observation/prediction interval. Localization jumps
  or a moving reference require upstream invalidation or a richer model. Merely
  rotating an odometry velocity cannot account for reference-frame motion.
- The robot is planar and historical `map <- base_link` TF exists at observation
  time. Odometry has zero linear z and angular x/y; observation TF has zero
  quaternion x/y. Angular z is allowed; prediction still assumes constant linear
  velocities, not a turning trajectory.

Matching is deliberately exact to the nanosecond. There is no nearest-sample
substitution, interpolation, extrapolation, restamping or clock conversion. Each
people stamp needs a matching odometry record; independent publisher schedules
may therefore produce no valid scene. Only the latest pedestrian observation is
retained: delayed odometry for a replaced pedestrian stamp cannot recover that
older pair. Publisher alignment and arrival ordering must be verified before live
use. Adding approximate matching later requires
an explicit, tested error/tolerance policy. Odometry pose is not used as map pose.
Robot twist is rotated from base_link into map axes using historical TF yaw;
`assemble_a1_features()` then subtracts robot velocity. A0's nearest-ahead/radius
rule and input-order tie behavior select the target; its snapshot index maps back
to the original map record. There is no identity tracking or group-flow estimate.

The runtime rejects zero/malformed stamps, future/stale observations, wrong
frames, absent/nonfinite fields, nonplanar data and out-of-order observations.
Malformed data invalidates outstanding scenes rather than masquerading as an
empty crowd. Odometry history is bounded by age and count. Duplicate stamps
replace deterministically, without extending elapsed-time expiry; corrected
values invalidate already assembled scenes.

Backward simulation-clock jumps and clock-source changes clear both streams and
invalidate pending scenes, including if time catches up before inference returns.
Polling also detects backward time. The node registers a ROS clock-jump callback
for jumps between polls. Stale latched samples are additionally bounded by
elapsed monotonic wall time, so a stalled simulation clock does not keep a scene
valid forever. The remaining simulation-age budget at receipt caps the wall-time
deadline; duplicate stamps cannot renew it. Freshness is inclusive at the age limit and checked during scene
assembly, before/after inference, before navigation, after action-server waiting,
and immediately before consuming goal-attempt eligibility. No automatic A0
fallback is performed. Rejected/expired scenes log throttled warnings and release
`busy`; expired replies are discarded without decision telemetry or navigation.
Unexpected exceptions still release `busy` and propagate as in A0.

A valid scene calls `a1_prompt(features=features, flow_side=None)` and the existing
Ollama `A0_SCHEMA` (`LEFT`, `RIGHT`, `STRAIGHT`). Navigation retains its latest
map-pose lookup for waypoint dispatch; this is separate from the mandatory
observation-time lookup used for features. Valid empty/out-of-range scenes retain
the once-only endpoint fallback, with fresh A1 scene/target revalidation after
waiting for Nav2. Invalid scenes cannot enable endpoint fallback. Skipping A1
inference does not cancel a previously submitted navigation route.

Live readiness remains blocked by the documented wall-time people stamps and
motion integration (`docs/install.md`, `sim/README.md`, issue #9), confirmation of
a real measured odometry publisher and its frame/origin/units, timestamp-matching
availability, appropriate age limits, and historical TF. No upstream publisher
fix, simulator validation, timestamp relay, or approximate synchronization is
supplied here. These limitations are not repaired by the runtime framework.

Validation uses isolated ROS/message/action stubs and synthetic timestamps:

```bash
PYTHONPATH=ros2_ws/src/decision_node python3 -m pytest -q \
  ros2_ws/src/decision_node/test human_ref/tests
```

### A2 recent motion history

Set `prompt_stage:=A2` at startup to use the A1 input gate and decision schema
with the A2 prompt. A0 remains the default stage. A2 requires the same phase,
clock, publisher timing/velocity contract, exact odometry pairing, and historical
TF as A1. An invalid A1 scene blocks inference and endpoint fallback. A valid
scene with unavailable identity or history can still use the A2 prompt with
its history marked unavailable.

The A2-only startup parameters are read-only:

| Parameter | Default |
| --- | --- |
| `a2_identity_contract` | `unverified` |
| `a2_identity_source` | empty |
| `a2_history_window_s` | 2.0 |
| `a2_max_observation_gap_s` | 0.5 |
| `a2_min_history_span_s` | 0.1 |
| `a2_max_samples_per_person` | 32 |
| `a2_max_people` | 32 |
| `a2_max_total_samples` | 512 |
| `a2_max_name_length` | 128 |

`verified_names` requires an expected source and a verifier that binds the
actual People message publisher to a verified run. The production resolver
currently attests no runs. A source label, topic, or publisher endpoint alone
cannot establish that a scenario has stayed in the same run. The stubbed
integration tests supply explicit run attestations. Live HuNavSim also still
requires the A1 timing and velocity verification described above.
ROS 2 Humble may deliver People messages without publisher metadata. A2
accepts that callback form with history unavailable. Loss of attestation
ends active tracks and preserves the last verified run's timestamp ordering
and conflicts until a new verified run or clock epoch is established.

History samples complete validated scenes at distinct observation stamps,
independently of the inference worker. Pending exact pairs and historical TF
are retried within the A1 freshness limits. A2 breaks continuity when a
pending scene is lost, a scene conflicts at the same timestamp, or tracking
loses identity. A history-backed inference carries the selected track and
encounter from its original snapshot. It is discarded if freshness,
publisher/run, track continuity, or selection is lost before dispatch.
