# Simulation safety and recovery

The simulation starts with a latched software stop. Inspect the robot, TF and controller feedback before calling reset. The independent safety node uses a steady clock for communication watchdogs. The controller manager must be reachable, the supervisor idle and feedback recent before recovery activates the four motion controllers. While stopped, the node polls the manager for actual controller states. Controllers already inactive at startup can be acknowledged directly. Unexpected reactivation triggers a new deactivation request. Reset requires current acknowledgement, all 29 finite joint positions and velocities, and a new manager readback confirming the four actuators are inactive.

| Condition | Software response |
|---|---|
| Operator presses Space or calls /dume/safety/stop | Latch stop, publish zero base velocity, request deactivation of base, arm, hand and head controllers |
| Joint feedback or supervisor heartbeat older than 0.4 s | Latch stop even if simulation time pauses |
| Missing/inactive controller or manager timeout | Latch stop and revoke drive authority |
| Travel lease with any arm axis outside 0.055 rad or moving above 0.09 rad/s | Latch stop |
| Missing scan during travel | Latch stop |
| No new authorized velocity within 0.20 s | Emit zero velocity. The drive controller has a separate 0.25 s timeout |
| Detected person in the configured near field | Latch stop. Detection is optional and has incomplete coverage |
| Lost monitored payload contact | Request stop and flag the payload for inspection |
| Operator cancellation or pause | Cancel downstream action and await terminal state. Unconfirmed cancellation escalates to a stop |

## Recovery procedure

1. Read /dume/safety_status, /dume/robot_state and the failed action result. Confirm the controller states with ros2 control list_controllers.
2. Inspect the simulated robot, actual wheel motion and payload support. Deactivation can change hand preload or allow gravity-driven motion. Measure stopping time and distance during Ubuntu validation.
3. Restore feedback and correct the cause. Cancel any active operation. If the world is uncertain, restart from a known spawn with the stop latched.
4. Call /dume/safety/reset and inspect the response. The recovery path verifies controller activation. An uncertain payload allows an explicit release/recovery attempt.
5. Submit a fresh task after confirming clearance. Motion does not resume from an interrupted trajectory.

The status label EMERGENCY_STOP denotes software state. Verify controller acknowledgement separately. ROS endpoints assume a trusted, single-robot simulation. Direct MoveIt/controller clients can bypass task policy. A physical robot needs a separately engineered stop circuit, validated brakes and torque removal, sensing coverage, stopping-distance tests and a risk assessment covering dropped loads, wheel motion and pinch points.
