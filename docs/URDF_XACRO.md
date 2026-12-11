# Robot description

dume_description/urdf/dume.urdf.xacro includes the base, body, head, arm, hand and sensor fragments, then the dume_control hardware fragment. The editable engineering inputs live under tools/. Generated fragments enumerate every physical joint so reviewers can inspect the shipped description directly.

The root base_footprint is at the centre of the four ground contacts. base_link is at axle height. body_link locates the service enclosure. arm_base_link, shoulder_link, elbow_link, wrist_link, tool_flange and palm_link form the main manipulation chain. tool0 is a task frame offset 33 mm towards the pads and 93 mm along the hand. Four digits branch at the knuckles. The thumb branches through an opposition saddle. The camera optical transform rotates the mechanical frame by roll −π/2 and yaw −π/2.

There are 39 links and 38 joints, including nine fixed joints. Four wheels expose continuous velocity actuation. The seven arm and two neck axes use position commands. The 16 hand joints use effort commands under trajectory feedback. Joint state interfaces expose position and velocity. Only the wheel controller publishes odom → base_footprint. Only one localization source may own map → odom.

On Ubuntu expand the model and inspect URDF-to-SDF reduction before changing sensor names. The contact sensors refer to the SDF collision name formed from the authored URDF collision name with its conversion suffix. Verify that fixed-joint reduction retained the RGB-D and lidar poses.

```bash
xacro "$(ros2 pkg prefix --share dume_description)/urdf/dume.urdf.xacro" > /tmp/dume.urdf
check_urdf /tmp/dume.urdf
gz sdf -p /tmp/dume.urdf > /tmp/dume.converted.sdf
```

The optional check_urdf utility is provided by liburdfdom-tools on Ubuntu. Expanded URDF and converted SDF checks are NOT RUN.
