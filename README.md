# D.U.M-E

**Dynamic Utility & Manipulation Entity**  
*Your Workshop. Your Assistant. Your Robotic Companion.*

D.U.M-E is an original mobile workshop assistant for ROS 2 Jazzy and Gazebo Harmonic. A low battery deck carries a folded seven-axis arm, a five-finger hand and a separate pan/tilt RGB-D head. The initial manipulation experiment asks the robot to move a 45 mm calibration block between two raised fixtures. A successful trial requires evidence that the block moved with the hand and stayed at the destination.

![Static render of the authored mobile robot in transport posture](docs/mechanical-preview.png)

The illustration was rendered directly from the mechanical meshes. The articulated GLB can be opened in a glTF viewer to inspect the assemblies and finishes. [3D assembly](src/dume_description/assets/visual/dume.glb) · [Mechanical design](docs/MECHANICAL_MODEL.md)

## Development status

| Status | Scope |
|---|---|
| IMPLEMENTED | Eight ROS packages, 39-link robot description, original meshes, 29 actuator interfaces, physical workshop, station map, task grammar, versioned recording format and read-only static review |
| REQUIRES RUNTIME VALIDATION | Robot spawn, wheel feedback, collision-aware arm and hand planning, navigation, stop/recovery, RGB-D sensing, capture and replay |
| PARTIALLY IMPLEMENTED | Closed-loop grasp experiment for one block, single-candidate following, geometric pre-dock approach and simulated proximity monitoring |
| PLANNED | Tool delivery to a person, mixed-object organization, docking contact/charging, speech decoding, learned adaptation and hardware transfer |

**Runtime status is NOT RUN.** Development on the Mac used file generation and static analysis. The Ubuntu acceptance log includes preconditions, procedures, expected results and open limitations for every runtime scenario. [Testing record](docs/TESTING.md)

## Design baseline

| Property | Authored value |
|---|---|
| Transport envelope from the visual geometry | 0.621 m long × 0.552 m wide × 1.065 m high |
| Wheel geometry | Four driven wheels, 0.095 m radius, 0.40 m wheelbase, 0.46 m track |
| Estimated robot mass | 46.59 kg including battery and actuator allowances |
| Arm | Seven revolute axes, approximately 0.80 m shoulder-to-TCP chain length |
| Hand | Four three-link fingers and a four-axis thumb, 16 effort-command interfaces with position feedback |
| Sensor suite | Registered RGB-D, point cloud, planar 230° lidar, five distal contact sensors |
| Command limits | 0.24 m/s translation, 0.65 rad/s yaw, 0.32 m/s² linear acceleration |
| Reference prop | 64 g calibration block. Physical payload capacity is unmeasured |

## Architecture

```mermaid
flowchart LR
    Operator[Keyboard or local text] --> Task[WorkshopTask supervisor]
    Task --> Planner[MoveIt / KDL / OMPL]
    Task --> Nav[Nav2 / AMCL or SLAM]
    Task --> Teaching[Versioned demonstration dataset]
    Task --> Guard[Safety node]
    Nav --> Guard
    Guard --> Base[Differential drive controller]
    Planner --> Joints[Arm, head and hand controllers]
    Guard -->|Stop or recover| Manager[Controller manager]
    Base --> Sim[Gazebo Harmonic]
    Joints --> Sim
    Sim -->|RGB-D, scan, contacts and joint states| Task
```

The repository root is the colcon workspace. The eight packages are grouped by responsibility so that perception, control and teaching share one robot description and one joint vocabulary.

| Package in src/ | Contents |
|---|---|
| dume_description | Xacro, CAD-style profiles exported as DAE and PBR GLB, materials and normal texture |
| dume_simulation | SDF workshop, dynamic objects, physical contact configuration and ROS bridges |
| dume_control | gz_ros2_control hardware interfaces, skid-steer and joint controllers |
| dume_motion_planning | SRDF, named poses, KDL, OMPL, time parameterization and controller bindings |
| dume_navigation | Metric map, Nav2 footprint, localization, mapping and station poses |
| dume_interfaces | WorkshopTask action |
| dume_assistant | OpenCV observations, motion supervisor, independent safety node, operator clients and teaching |
| dume_bringup | Ordered launch, optional human detection and five RViz engineering views |

## Ubuntu setup and launch

Run the following only on the designated **Ubuntu 24.04 + ROS 2 Jazzy machine**. Install the Jazzy desktop distribution and development tools using the official Ubuntu instructions. Place this checkout at the path below with its package directories directly under src/. Initialize rosdep once on a new Ubuntu installation. [ROS 2 Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Gazebo and ROS pairings](https://gazebosim.org/docs/harmonic/ros_installation/)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Documents/Prabhu/ROS/DUM-E/dume_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch dume_bringup workshop.launch.py
```

The launch starts the world, spawns the robot, activates joint-state feedback and configures motion controllers inactive. In a second sourced terminal, check the stopped graph and save its observations. Inspect the robot at the origin and wheel contact in Gazebo before arming the simulation.

```bash
ros2 run dume_assistant startup_check --timeout 45 --report startup-check.json
ros2 service call /dume/safety/reset std_srvs/srv/Trigger '{}'
ros2 run dume_assistant keyboard
```

Space requests the independent software stop. For an explicit stop from another terminal use the service below. The stop latches across supervisor tasks. Reset requires fresh feedback and an idle supervisor. [Safety and recovery](docs/SAFETY.md)

```bash
ros2 service call /dume/safety/stop std_srvs/srv/Trigger '{}'
```

## Operator controls

| Keys | Action |
|---|---|
| W / S, A / D, Q / E | Forward/reverse pulse, left/right arc, rotate in place |
| X / Esc, Space, + / − | Cancel, latch emergency stop, adjust speed |
| Arrows, Page Up / Down | Jog the arm target in base X/Y or Z |
| Home / R | Arm home / ready |
| O / C, 1 / 2 / 3 / 4 / 5 | Open / fist, power / pinch / precision / three-finger / release |
| F / H | Authorize following the single visible candidate / return to the map origin |
| T / V, P / U | Begin / save teaching capture, pause active motion / admit new tasks |

Every keyboard motion uses the supervisor. The action accepts the same English commands and structured numeric targets through its text client.

```bash
ros2 run dume_assistant command "arm ready"
ros2 run dume_assistant command "use pinch grasp"
ros2 run dume_assistant command "go to the workbench"
ros2 run dume_assistant command "look at the workbench"
ros2 run dume_assistant command "pick up the calibration block"
ros2 run dume_assistant command "place the calibration block on the workbench"
```

These are separate Ubuntu acceptance steps. Inspect each result and use the contact, camera and planning views before advancing. A failed pickup leaves the task incomplete. [Manipulation procedure](docs/OBJECT_MANIPULATION.md)

### Teaching and replay

```bash
ros2 run dume_assistant command "record inspection"
ros2 run dume_assistant command "arm inspection"
ros2 run dume_assistant command "stop recording success"
ros2 run dume_assistant command "arm home"
ros2 run dume_assistant command "replay inspection"
```

This example assumes the recording began at home with an open hand, stationary base and matching head pose. Capture several stationary samples at both ends. Recordings include actual joint feedback, simulation timestamps, base pose, observations, commands, contacts and annotations. Replay preflights timing, limits, start state and collisions. Supply the printed capture ID if a task name has multiple recordings. [Dataset and replay](docs/LEARNING_FROM_DEMONSTRATION.md)

### Interfaces and views

The public motion action is /dume/task. Safety exposes /dume/safety/stop and /dume/safety/reset, and task cancellation is available through /dume/cancel. Observe /joint_states, /base_controller/odom, /scan, /dume/objects/calibration_block, /dume/robot_state and /dume/safety_status. RViz views are selected with view:=overview, navigation, manipulation, perception, teaching or none. [Complete ROS contract](docs/ROS_INTERFACES.md) · [Command grammar](docs/COMMAND_REFERENCE.md)

## Troubleshooting

| Symptom | Inspect |
|---|---|
| Robot appears in RViz but fails to spawn | Gazebo process output, GLB resource paths, gz_ros2_control plugin and spawner exit status |
| Reset refused | Joint-state broadcaster, controller states, /clock, safety reason and supervisor heartbeat |
| Base remains stationary | Fresh arm feedback near transport pose, fresh scan, task authority, odometry and Nav2 localization |
| MoveIt rejects a pose | Start-state contacts, joint bounds, scene frame and controller availability |
| Block is missed or grip aborts | Head orientation, depth alignment, visible green region and collision names in pad events |
| Replay is rejected | First posture, capture segments, joint timing, base/head motion, payload contacts and current scene |

## Development and milestones

The reusable static audit runs with stock Python and has no robotics dependency.

```bash
python3 tools/static_review.py
```

The first machine milestone is an Ubuntu spawn, consistent TF and verified stop/recovery. After that, calibrate skid odometry, check named arm poses, then validate repeated contact-based pickup and placement. Hardware migration depends on load measurement, independent stopping hardware and physical risk assessment. [Roadmap](docs/ROADMAP.md) · [Known limitations](docs/LIMITATIONS.md) · [Hardware migration](docs/HARDWARE_MIGRATION.md) · [Changelog](CHANGELOG.md) · [Contributing](CONTRIBUTING.md) · [MIT license](LICENSE)
