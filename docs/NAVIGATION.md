# Navigation

The supplied map covers an 8 × 6 m workshop at 50 mm/cell, with origin (−4, −3). Static fixture projections include tabletops, which over-approximate occupied space for the mobile envelope. The Nav2 footprint is 0.64 × 0.58 m in folded posture. Scan hits update both local and global obstacle layers. AMCL initializes at the world spawn. Wheel slip and discrepancies between lidar-height surfaces and projected furniture require calibration.

The launch adapts the installed Jazzy Nav2 parameters with a regulated pure pursuit controller, conservative speed/acceleration, an explicit footprint, wheel-odometry topic and unstamped velocity output. Nav2 collision monitoring precedes the independent base gate. The task server is the owner of accepted navigation goals. Publishing straight to Nav2 without task authority leaves the base gate closed.

| Station | Map X, Y, yaw |
|---|---|
| home | 0, 0, 0 |
| workbench | 0.65, 0.085, 0 |
| computer desk | −2.64, 0.20, 1.57 |
| tool storage | −2.68, −0.93, −1.57 |
| shelves | 2.90, 0.94, 1.57 |
| charging station | −1.25, 0, 3.14159 |

Travel requests check the measured arm state and plan a stow if required. A held object inhibits travel. Cancel interrupts the Nav2 goal and revokes velocity authority. Repeated station commands provide operator-directed waypoints. Autonomous multistop missions require a task-level completion policy.

Use mapping:=true for SLAM Toolbox in place of AMCL. On Ubuntu, drive the robot around clear corridors and save a map with `ros2 run nav2_map_server map_saver_cli -f ~/dume_survey`. Check map-origin registration before attempting manipulation with a replacement map. The charging-station goal is a pre-dock pose. Final alignment, contact sensing and charging-state confirmation are planned.
