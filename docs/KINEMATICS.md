# Kinematics

The arm coordinate order is shoulder_yaw (+Z), shoulder_pitch (+Y), shoulder_roll (+X), elbow_flex (+Y), wrist_pitch (+Y), wrist_yaw (+X), wrist_roll (+Z). Joint origins are expressed in parent coordinates. The elbow has a 2.62 rad mounting pitch before its commanded rotation. A straightened arm therefore has a negative elbow command.

The arm group runs from arm_base_link to tool0. The upper link is 255 mm and the forearm 235 mm between primary axes. Shoulder stacking, wrist segments and the palm offset extend the kinematic chain to approximately 0.80 m. Summing link lengths gives a geometric upper bound. Joint stops, the body, table, target orientation and hand clearance reduce the reachable volume.

For each revolute link compose the parent transform, fixed joint origin and rotation about the local joint axis. TF2 provides current FK through the state publisher. KDL solves pose constraints on the chain. OMPL can use the redundant joint to find a collision-free configuration. The finger group has multiple branches and uses joint targets. It does not use the arm's KDL chain solver.

On Ubuntu compare TF at tool0 with FK for each named vector, then test IK around the two nests at different wrist orientations. Record failed seeds, residuals and minimum clearances. No reachability map has been measured.

At the nominal workbench station, the calibration-block candidate uses a 2.22 rad tool pitch and shoulder-relative azimuth. The static audit accounts for the eccentric TCP and wrist stack, solves the two-link radial plane and checks reconstructed tool positions against the two nest coordinates. It covers the specified pregrasp, grasp, lift, deposit and withdrawal heights. These endpoint solutions assume exact registration and still require full MoveIt scene planning and controller validation.
