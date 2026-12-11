# ROS graph contract

All names are absolute for the initial single-robot workshop. Frame IDs omit a leading slash. Times are ROS simulation time except for independent communication watchdogs. Public task clients use the supervisor so that the ownership and safety checks apply.

## Operator actions and services

| Name | Type | Contract |
|---|---|---|
| /dume/task | dume_interfaces/action/WorkshopTask | Goal command string. Feedback state and stage. Result success, intent, target, destination, final_state and detail. Accepts standard action cancellation |
| /dume/cancel | std_srvs/srv/Trigger | Asynchronously request cancellation of the active task and zero manual velocity |
| /dume/safety/stop | std_srvs/srv/Trigger | Latch stop, revoke velocity, request controller deactivation |
| /dume/safety/reset | std_srvs/srv/Trigger | Check fresh idle supervisor/joint feedback and controller states, activate and verify |

```bash
ros2 action send_goal /dume/task dume_interfaces/action/WorkshopTask "{command: 'arm ready'}" --feedback
```

## Measurements and state

| Topic | ROS type | Producer and meaning |
|---|---|---|
| /clock | rosgraph_msgs/msg/Clock | Gazebo clock bridge |
| /robot_description | std_msgs/msg/String | State publisher's transient-local URDF |
| /tf, /tf_static | tf2_msgs/msg/TFMessage | Kinematics, base odometry and active localization |
| /joint_states | sensor_msgs/msg/JointState | All actuated joint positions/velocities |
| /base_controller/odom | nav_msgs/msg/Odometry | Feedback-based wheel odometry |
| /scan | sensor_msgs/msg/LaserScan | Front planar scanner in laser_link |
| /dume/camera/image_raw, /dume/camera/depth | sensor_msgs/msg/Image | Registered colour and depth |
| /dume/camera/camera_info | sensor_msgs/msg/CameraInfo | Intrinsics and frame |
| /dume/camera/points | sensor_msgs/msg/PointCloud2 | RGB-D point cloud |
| /dume/contact/{thumb,index,middle,ring,little} | ros_gz_interfaces/msg/Contacts | Named collision events for individual distal links |
| /dume/objects/calibration_block | geometry_msgs/msg/PointStamped | Observed centre at acquisition time |
| /dume/human/candidate | geometry_msgs/msg/PointStamped | Optional sole candidate. Consumers expire stale samples |
| /dume/robot_state, /dume/safety_status | std_msgs/msg/String | Display state, independent interlock state and reason |
| /dume/status_marker | visualization_msgs/msg/Marker | Engineering text overlay |
| /dume/arm/target | geometry_msgs/msg/PoseStamped | Most recent requested Cartesian pose |

## Internal actuation and planning

| Interface | ROS type | Owner |
|---|---|---|
| /dume/authority | std_msgs/msg/String | Supervisor heartbeat and operation class |
| /dume/teleop/velocity, /cmd_vel | geometry_msgs/msg/Twist | Manual pulse or Nav2 output before gating |
| /base_controller/cmd_vel | geometry_msgs/msg/TwistStamped | Safety node output to drive controller |
| /move_action, /execute_trajectory | moveit_msgs/action/MoveGroup, ExecuteTrajectory | Planner and checked replay |
| /apply_planning_scene, /get_planning_scene, /check_state_validity | moveit_msgs/srv/ApplyPlanningScene, GetPlanningScene, GetStateValidity | Planning geometry and attachments, matrix readback for individual contact goals, and replay validation |
| /{arm,hand,head}_controller/follow_joint_trajectory | control_msgs/action/FollowJointTrajectory | MoveIt execution to ros2_control |
| /controller_manager/list_controllers, /controller_manager/switch_controller | controller_manager_msgs/srv/ListControllers, SwitchController | Independent health and stop/reset path |
| /navigate_to_pose | nav2_msgs/action/NavigateToPose | Station and stand-off goals |
| /map, /plan, /local_costmap/costmap, /global_costmap/costmap | nav_msgs/msg/OccupancyGrid, Path, OccupancyGrid, OccupancyGrid | Nav2 engineering views |
| /display_planned_path, /monitored_planning_scene | moveit_msgs/msg/DisplayTrajectory, PlanningScene | MoveIt RViz views |

Standard controller and Nav2 servers also expose their upstream diagnostic and lifecycle interfaces. Direct low-level commands bypass task ownership on a trusted ROS graph. Use the public task action for operation and teaching.
