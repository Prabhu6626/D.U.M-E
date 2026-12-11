# Mobile base

The four continuous wheel joints use a common positive Y axis. Positive wheel speed produces forward rolling along +X. The controller uses both front and rear wheel encoders on each side. The ideal left and right wheel rates are (v − ωb/2)/r and (v + ωb/2)/r, with track b = 0.46 m and rolling radius r = 0.095 m. Pure yaw has a zero nominal centreline turning radius. The body corners still sweep a circle.

The safety node is the publisher to /base_controller/cmd_vel (TwistStamped). It grants bounded manual pulses or a Nav2 lease, clamps velocity and sends zeros between requests. Both input paths require fresh measured arm position and velocity in transport posture. Manual drive also checks for a close return in the forward scan sector. Rear visibility and side coverage are incomplete. Inspect clearance before manual reverse or rotation.

The differential controller limits translation and yaw acceleration, times out stale commands after 250 ms and integrates wheel feedback. Wheel odometry remains available on /base_controller/odom and wheel feedback on /joint_states. The skid model can accumulate yaw and lateral drift. Calibrate radius and effective separation with measured straight runs and turns. Compare mapped pose to odometry at repeatable workshop fiducials.

Jazzy expects stamped velocity at the controller input. [Controller contract](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)
