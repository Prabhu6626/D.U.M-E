# Task ownership and states

The public WorkshopTask action accepts one normal task under a mutex. A second normal goal is rejected while the first owns the robot. Stop, pause, cancel and resume can be admitted concurrently. Motion feedback describes the current stage. Each terminal result carries the parsed target, destination, execution outcome and failure detail.

| State | Entry condition | Allowed exit |
|---|---|---|
| IDLE | Supervisor present without a velocity lease | READY after feedback and reset |
| READY | Safety ready and no exclusive operation | Arm, navigation, grasp, teaching, replay, pause or stop |
| NAVIGATING | Safe posture confirmed, accepted travel/follow task | READY on arrival/cancel, ERROR on failure, EMERGENCY_STOP |
| ARM_MOVING | Stationary base, scene update and motion plan | READY, GRASPING, HOLDING_OBJECT, ERROR or stop |
| GRASPING | Planned hand motion or staged grasp/release | READY, ARM_MOVING, HOLDING_OBJECT, ERROR or stop |
| HOLDING_OBJECT | Sustained opposed contacts on the named target | Place/release, ERROR or stop. Base travel is inhibited |
| DELIVERING | Reserved for future authorized transport/handover | Admission currently returns PLANNED |
| TEACHING | Capture stream open | Manual tasks can run and return to teaching, or save |
| REPLAYING | Compatible recorded task submitted | READY, ERROR, cancel or stop |
| PAUSED | Operator pause cancels the active motion | Resume admits a fresh request |
| RECOVERING | Safety reset is verifying controller activation | READY after verification, EMERGENCY_STOP otherwise |
| EMERGENCY_STOP | Independent stop latched, startup or stale critical data | Explicit reset after inspection |
| ERROR | Terminal failure, uncertain payload or lost contact | Correct ordinary faults and resubmit. Uncertain payload requires inspection and authorized release |

The safety node owns controller switching and final wheel outputs. The task server owns arm, head and hand goals plus Nav2 subgoals. Authority messages distinguish manual drive, following and navigation at the velocity gate. Externally visible robot state groups them under NAVIGATING. A capture runs alongside operator commands and records the active motion mode. The displayed state gives stop and recovery highest priority.

Return home stows the arm and navigates to the origin. Charging station reaches the pre-dock pose. Block transfer is a local stationary-base experiment. Tool delivery to a person, inventory organization and autonomous retries after a dropped object remain planned. Failure results keep the reason even after the live state returns to ready.
