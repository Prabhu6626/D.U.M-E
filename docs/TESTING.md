# Validation record

## Completed on the authoring machine

The stock-Python review parses source syntax for the target Python version, follows local Xacro includes, inspects XML/JSON and package install paths, checks one connected kinematic tree, validates positive-definite inertia tensors, and matches robot, controller, MoveIt and named-pose definitions. It also inspects DAE topology counts, the assembled GLB header, contact sensor references, prop masses, static support margins and documentation links.

The authored model contains eight packages, 39 links, 38 joints, 29 commanded axes and 32 distinct visual assemblies. A conservative oriented-box check found and motivated a thumb saddle correction. Final endpoint checks cover the eight named arm vectors with an open hand and all seven hand synergies at the folded arm pose. The in-limit analytic nest-endpoint calculation assumes the exact named station and a level floor. Endpoint checks establish neither a collision-free swept path nor a stable grasp.

A separate static inspection parsed all 12 YAML/RViz configurations and verified the buffer ranges, attribute counts and node references in all 33 GLB files. The static audit now also resolves the six installed Python entry points to their declared functions.

Reproduce the source review with `python3 tools/static_review.py`. XML parsing is not Xacro expansion, URDF-to-SDF conversion or controller execution. All tests below require Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic.

## Ubuntu commissioning checks

The stopped-graph probe records evidence for the graph and controller portions of scenarios 1, 4 and 16. Run it before reset using the command in the simulation guide. A missing clock, stale feedback, broken TF branch or active actuator should produce a nonzero exit and identify the condition in the JSON. The startup probe has status **NOT RUN**. Physical settling, activation and stopping performance each require their own observation. [Simulation guide](SIMULATION_GUIDE.md)

In a built, sourced Ubuntu workspace, the following command exercises message construction and recovery using in-memory service replies.

```bash
python3 -m unittest discover -s src/dume_assistant/test
```

These regression cases cover cancellation with a goal-local collision matrix, interrupted attachment and release, stale or alternating fingertip contacts, controller reactivation, delayed controller readback and invalid joint samples. Their execution status is **NOT RUN**.

## Ubuntu acceptance matrix

Use the same checkout revision, simulation world and launch arguments for comparable runs. Record the revision, ROS/Gazebo package versions, scene changes, command, bag/log path, observed measurements and operator in each actual-result cell. Until that evidence exists, every actual result is unobserved.

| # | Scenario and preconditions | Procedure | Expected result | Actual result | Status | Known limitation |
|---|---|---|---|---|---|---|
| 1 | Spawn. Built workspace, clean world | Launch workshop, inspect meshes, wheel contacts, inertias and TF | One dynamic robot, four grounded wheels, connected frames, actuators inactive | Unobserved | NOT RUN | OGRE backend and fixed-joint reduction |
| 2 | Base motion. Reset succeeds, arm folded, clear 2 m corridor | Issue forward, reverse, curved and pure-yaw pulses, then cancel | Correct wheel signs, measured displacement and bounded deceleration | Unobserved | NOT RUN | Skid-steer cannot strafe |
| 3 | Odometry. Base ready and map aligned | Log a marked straight run and full turn. Compare odom, map and world pose | Feedback and TF update; characterize endpoint and yaw drift | Unobserved | NOT RUN | No measured drift bound |
| 4 | Arm controller. Startup stop checked | Reset; inspect manager interfaces and actual joint states | Four actuator controllers active, seven valid arm states | Unobserved | NOT RUN | Gazebo effort/position behaviour requires inspection |
| 5 | Named poses. Stationary robot, registered scene | Request all eight poses separately, log planned and actual endpoints | Feasible poses reached within controller tolerance or an explicit failure | Unobserved | NOT RUN | Endpoints alone do not prove a feasible path |
| 6 | Collision checking. Scene loaded | Request TCP inside solid bench, then a clear reachable target | Obstructed target rejected; clear goal planned and executed | Unobserved | NOT RUN | Untracked moved objects invalidate priors |
| 7 | Individual fingers. Open hand clear of props | Command one proximal joint on each digit, then thumb opposition | Selected motion with other targets held, feedback within bounds | Unobserved | NOT RUN | Compliance and torque gains estimated |
| 8 | Grasp families. Safe stationary pose | Request all seven synergies. Log positions/effort commands and inspect collisions | Planned transitions and actual articulations; no false object-held state | Unobserved | NOT RUN | Mechanical endpoint envelopes approximate housings |
| 9 | Pickup. Block on pickup nest, head aligned, workbench station | Request pick; record pad IDs, RGB-D height and wrist pose. Repeat with cube removed | Success only with sustained opposed contacts and measured lift; absence fails | Unobserved | NOT RUN | Visibility and contact parameters uncalibrated |
| 10 | Placement. Verified held block, empty destination nest | Request place, observe open fingers, withdrawal and block centre. Repeat with disturbed prop | Verify separation and stable observed location or return failure | Unobserved | NOT RUN | No full 6D pose or force sensor |
| 11 | Cameras. Renderer active, known calibration object visible | Inspect RGB, depth, calibration and cloud at bench; compare dimensions and frame axes | Synchronized registered samples, coherent scale and observed centre | Unobserved | NOT RUN | Idealized optics and lighting |
| 12 | Navigation. AMCL localized, no payload | Visit stations, add an obstacle, cancel mid-route; repeat with arm initially extended | Stow before travel, path/avoidance, cancellation, zero velocity on loss of authority | Unobserved | NOT RUN | Pre-dock only; incomplete rear sensing |
| 13 | Human tracking. Explicit single candidate in fixture or sensor recording | Authorize follow, move/stop candidate, introduce a jump, then stop publishing | Stand-off, bounded motion, stop on loss/jump; new selection required | Unobserved | NOT RUN | Synthetic point fixture exercises behaviour only. Test HOG separately |
| 14 | Recording. Writable dataset path and joint feedback | Start, jog, pause capture, continue, annotate, save; inspect metadata, timestamps and samples | Unique finalized dataset with segments, observations and outcome | Unobserved | NOT RUN | Optional RGB requires disk budget |
| 15 | Replay. Continuous unloaded recording, matching base/head and start posture | Replay a short inspected motion. Repeat with changed start, timing gap and obstruction | Timed arm/hand trajectory or explicit preflight rejection | Unobserved | NOT RUN | Moving-base, loaded and segmented replay unsupported |
| 16 | Emergency stop. Clear world, motion in progress | Stop independently during wheel, arm, hand and head tasks. Measure stop times, controller states and post-stop motion | Stop latched, four controllers inactive, new motion inhibited until reset | Unobserved | NOT RUN | No certified stopping time; load can move under gravity |
| 17 | Failed tasks. Ready supervisor with active goal | Inject unreachable target, missing contact, lost sensor, inactive controller and heartbeat loss. Inspect, reset and resubmit | Specific failure, no orphan motion, fresh recovery required where latched | Unobserved | NOT RUN | Failure injection and timing races unmeasured |

## Additional engineering trials

Measure wheel unloading and roll/pitch while braking and turning, including near the travel/stow threshold. Sweep static arm loads only in simulation and log tip margin and joint efforts. Characterize grasp success across pad friction, prop pose, step size, sensor delay and planner seeds. Publish trial counts and distributions only after collecting the underlying runs. Treat Ubuntu runtime evidence and subsequent hardware acceptance as separate records.
