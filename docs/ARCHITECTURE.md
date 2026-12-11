# System design

D.U.M-E targets a single robot in an indoor, level workshop. Coordinates use metres, radians and SI seconds. X points forward, Y left and Z up. Camera optical axes are right, down and forward. The workspace root contains src/ and may be checked out directly as dume_ws on Ubuntu.

| Package | Ownership | Consumer contract |
|---|---|---|
| dume_description | Mechanical source, original visual assets, contact envelopes and Xacro | Installed robot_description and joint names |
| dume_simulation | Workshop, physical props and Gazebo bridges | Clock, calibrated camera, scans and fingertip contacts |
| dume_control | ros2_control hardware and controller parameters | One base velocity input and joint trajectory action servers |
| dume_motion_planning | SRDF, kinematics, limits, environment and MoveIt configuration | Collision-aware planning, execution and state validity |
| dume_navigation | Map, footprint, named stations and Nav2 integration | NavigateToPose, AMCL or SLAM |
| dume_interfaces | Typed operator task action | Goal, feedback, result and cancellation |
| dume_assistant | Operator dispatcher, motion arbitration, observations and teaching | One public command endpoint, latched stop and measured state |
| dume_bringup | Launch ordering, optional planning/navigation and RViz | Single simulation entry point |

Traversing the workshop and reaching are mutually exclusive activities. The controller manager owns joint actuation. The base controller publishes odom → base_footprint, robot_state_publisher owns the kinematic subtree, and AMCL or SLAM owns map → odom. MoveIt and the command server consume these transforms. Targets of uncertain identity or position do not grant motion authority.

## Design baseline

Wheel centres form a 0.40 × 0.46 m rectangle with a nominal 95 mm rolling radius. The battery sits between the axles below the compute bay. A structural column supports the arm toward the right side and a separate aft-left mast supports the camera. Seven arm axes provide yaw, pitch, lateral roll, elbow flexion, wrist pitch, wrist deviation and tool roll. A mechanically indexed elbow lets an all-zero vector describe the folded transport posture. Four three-link fingers and a four-axis opposed thumb use independently addressable joints with software grasp synergies. Visible tendon runs represent proposed routing. Actuator packaging and tendon loads require separate mechanical design.

The first milestone is a complete connected articulated model, matching command interfaces, a workshop spawn path and a static consistency check. Subsequent milestones add controlled motion, observation, operator tasks and versioned demonstration capture. Initial unsupported operations must return an explicit failure.

## Integration risks

1. Check wheel slip, deck clearance and load transfer on turns. The support polygon shrinks on uneven floors. A flat-floor static moment calculation cannot establish dynamic stability.
2. Measure segment mass properties, gearbox torque, holding current and fingertip compliance. Finger contact integration is sensitive to step size and controller mode.
3. Check fixed-joint reduction, sensor frame IDs, image/depth registration and contact collision names in Harmonic.
4. Check the installed Jazzy diff-drive stamped velocity input, Nav2 output type and controller switching semantics on Ubuntu. Use one velocity arbiter.
5. Calibrate the planning scene to the workshop. Localization drift, hidden obstacles and delayed observations limit manipulation.
6. Record task timing against the simulation clock. Clock resets, missing joint samples and different start poses invalidate exact replay.

The supported simulator pairing and velocity interface are documented upstream. [Gazebo integration](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) · [Jazzy differential drive controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)
