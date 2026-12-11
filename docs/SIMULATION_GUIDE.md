# Ubuntu simulation guide

Prerequisites are Ubuntu 24.04, a sourced ROS 2 Jazzy installation and the workspace built as described in the README. A Gazebo Harmonic binary paired with Jazzy is the target. The Mac is for authoring and static analysis. [Jazzy simulation integration](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)

## Launch profiles

| Ubuntu launch arguments | Purpose |
|---|---|
| Default | Workshop, controllers, MoveIt, AMCL/Nav2, observation node and overview RViz |
| gui:=false view:=none | Server and sensors without interactive windows. A compatible rendering backend is still needed |
| navigation:=false view:=manipulation | Stationary-arm engineering. Fixture frame is odom and assumes the documented spawn |
| view:=navigation mapping:=true | Build a fresh map with SLAM Toolbox |
| view:=perception people:=true | RGB, depth, point cloud and optional person proposals |
| view:=teaching record_images:=true recordings:=/absolute/path | Record joint observations and optional timestamped RGB JPEGs |

The initial world is self-contained. No Fuel download or external model is required. The robot spawns at the origin with 2 mm initial vertical clearance. The world uses a 1 ms requested timestep, directional lights, a floor, enclosed walls, a door, bench, desk, chair, storage, racks, two raised nests, a charger and five free props. Static model geometry also supplies MoveIt and the conservative map.

The spawn process must finish before the joint-state broadcaster loads. Actuators are configured inactive, with per-controller parameters supplied to the Jazzy spawner. The application nodes then start. Use the stop and reset services directly during bringup and inspect manager state. [Jazzy controller parameter migration](https://control.ros.org/jazzy/doc/ros2_control/doc/migration.html)

## First inspection

1. Check world units, tyre contact, hub orientation, folded elbow and sensor mast from multiple viewpoints. Compare RViz DAE with Gazebo GLB in the same posture.
2. Check /clock, /joint_states, /base_controller/odom after reset, map registration and all optical frames. Inspect the head for self-occlusion.
3. Interrupt a short motion with the stop service. Confirm all four actuator controllers inactive, fresh wheel feedback and explicit recovery.
4. Execute the acceptance scenarios in order, recording package versions, time traces, photos or bags in a separate results directory on Ubuntu.

If startup fails, inspect the first failing process and Gazebo plugin logs. Check GZ_SIM_RESOURCE_PATH contains the parent share directory of dume_description. For a missing controller, inspect the name in controllers.yaml and the spawner output. For grasp timeouts inspect each opposed pad stream and the visible block before changing gains. For a pose rejection inspect the planning scene, TCP and target timestamp. Runtime validation is NOT RUN.
