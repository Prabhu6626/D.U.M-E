# Changelog

## Unreleased

### Ubuntu commissioning and grasp recovery

- Added the read-only `startup_check` executable and JSON observations for the stopped graph. It checks simulation time, complete joint feedback, controller states and claims, supervisor and stop status, and eight robot TF endpoints.
- Changed the safety node to acknowledge already-inactive controllers by readback, recheck the latched state, and require fresh complete feedback for recovery.
- Scoped hand contact permissions to individual MoveIt goals. Attachment and release use the registered object geometry and confirm the planning state after scene writes. Recovery reconciles an interrupted write before modifying the payload again.
- Required timestamped evidence from the same opposing pad pair for retention and distinct stable visual frames for placement. Added Ubuntu regression cases and updated the simulation, safety and manipulation guides.
- Source checks were performed on macOS. The new probe, regression cases and all 17 simulation acceptance scenarios remain **NOT RUN** on Ubuntu.

### Phase 1 • Architecture
Inspected an empty Git working tree. Defined eight package responsibilities, frame ownership, wheel contact geometry, indexed seven-axis arm, 16-axis hand and integration risks in docs/ARCHITECTURE.md. Dimensions and actuator choices are estimates. The next milestone is the articulated description. Runtime validation is NOT RUN.

### Phase 2 • Mechanical assets
Added editable component profiles, separate multi-material DAE assemblies, finish definitions, a hierarchical PBR GLB and a static design rendering. Covers, bracing, tread, fasteners and tendon routes follow estimated metric dimensions. Tooling clearances and fabrication details remain open.

### Phase 3 • Robot description
Added modular Xacro, compound mass properties, calibrated-origin arm and hand axes, optical frame, actuation interfaces and generated semantic groups. Mass properties use ideal solids. Expanded URDF and dynamics validation on Jazzy are NOT RUN.

### Phase 4 • Workshop
Added a generated Harmonic world, collision-equivalent fixture registry, navigation map, dynamic props and configured camera, lidar and pad bridges. Prop masses and contact parameters are estimates. Sensor output and physical interaction tests are NOT RUN.

### Phase 5 • Mobile base
Added feedback-based four-wheel differential drive, rate limits, an independent velocity gate, configured teleoperation, a workshop map, Nav2 parameters and station goals. Wheel separation is geometric and skid compensation needs measurement. Travel, odometry, braking and localization are NOT RUN.

### Phase 6 • Arm
Added eight named arm states, KDL IK, OMPL planning, scene primitives derived from the world, joint and Cartesian requests, controller bindings and cancellation. Workspace registration assumes the documented spawn. Reachability and execution are NOT RUN.

### Phase 7 • Hand
Added 16 effort-controlled trajectory axes, output clamps, seven finger synergies, five contact channels and a bounded block pick/place candidate using two raised nests. Software verifies opposed pad events, lift and placement observations. Friction, preload and repeatability are unmeasured. All grasp trials are NOT RUN.

### Phase 8 • Perception
Added registered RGB-D observations, camera calibration input, calibrated point cloud projection, metric checks for a single coloured block and a structured object registry. Only the block has a manipulation detector. Sensor registration and detection are NOT RUN.

### Phase 9 • Task coordination
Added the WorkshopTask action, offline grammar, exclusive motion ownership, task feedback, cancellation, independent controller stop/reset and gated navigation. General tool delivery, organization and docking alignment remain planned. Fault injection is NOT RUN.

### Phase 10 • Human interaction
Added optional OpenCV HOG proposals, single-candidate operator selection, metric stand-off Nav2 goals and cancellation on target loss. Voice adapters can submit local transcripts. Identity recognition and speech decoding are outside this release. Human-follow tests are NOT RUN.

### Phase 11 • Teaching
Added manual joint/jog and hand controls, versioned append-only observations, pause/continue, outcome annotation and timestamped, preflight-checked arm/hand replay. Replay assumes matched stationary base/head and no contacts. Dataset and replay integration tests are NOT RUN.

### Phase 12 • Static review and handoff
Added the README, subsystem guides, MIT license, contribution notes, five RViz configurations and the 17-scenario Ubuntu acceptance matrix. Static envelope inspection found thumb-to-palm interference and led to a revised saddle and fist synergy. Refined the workbench station and oblique approach for nominal in-limit nest endpoints. Added directional normal texture and link-local PBR meshes for Gazebo. Static checks cover tree, mass, controller and asset consistency, nominal reach, endpoint envelopes and support margins. Runtime acceptance and hardware gates remain open. All Ubuntu runtime scenarios are NOT RUN.

## Phase review index

The descriptions above record each phase's assumptions, delivered functionality and validation status. These are the main review entry points and remaining engineering gates.

| Phase | Files and directories to review | Remaining gate |
|---|---|---|
| 1 | docs/ARCHITECTURE.md, docs/ROBOT_DESIGN.md | Confirm physical requirements and Ubuntu package versions |
| 2 | tools/components.py, tools/mesh.py, tools/atlas.py, src/dume_description/assets/, docs/mechanical-preview.png | Check simulator material import and service clearances |
| 3 | tools/robot.py, src/dume_description/urdf/, src/dume_control/urdf/ | Expand Xacro and confirm fixed-joint reduction |
| 4 | tools/workshop.py, src/dume_simulation/worlds/, src/dume_simulation/config/, src/dume_bringup/launch/ | Spawn, settle props and verify sensors |
| 5 | src/dume_control/config/controllers.yaml, src/dume_navigation/, dume_assistant/safety.py | Measure skid, odometry, braking and map alignment |
| 6 | src/dume_motion_planning/config/, dume_assistant/planning.py | Validate IK and collision-aware trajectory execution |
| 7 | dume_assistant/config/robot.json, dume_assistant/supervisor.py, docs/HAND_CONTROL.md | Tune torque control and prove retention across trials |
| 8 | dume_assistant/observations.py, src/dume_simulation/config/objects.json | Measure detection error and false positives |
| 9 | src/dume_interfaces/action/WorkshopTask.action, dume_assistant/commands.py, dume_assistant/supervisor.py | Test task exclusivity and failure recovery |
| 10 | dume_assistant/observations.py, dume_assistant/supervisor.py, docs/HUMAN_TRACKING.md | Test lost targets, ambiguity and stand-off |
| 11 | dume_assistant/dataset.py, dume_assistant/operator.py, docs/LEARNING_FROM_DEMONSTRATION.md | Capture and replay a measured trajectory |
| 12 | tools/static_review.py, tools/clearance.py, src/dume_bringup/rviz/, README.md, docs/TESTING.md | Complete the 17 Ubuntu acceptance scenarios |

Python module paths abbreviated as dume_assistant/*.py are relative to src/dume_assistant/. Package config paths are relative to src/.
