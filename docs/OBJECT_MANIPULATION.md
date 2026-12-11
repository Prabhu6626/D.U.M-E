# Object manipulation

The first workpiece is the green calibration_block, a 45 mm cube of estimated mass 64 g. A 24 mm square riser under each nest provides free space for finger overhang. The bench is 730 mm high. The pickup centre is initially at (1.13, −0.04, 0.837) m and the placement centre at (1.19, 0.19, 0.837) m. Initial positions build the collision scene. A pick requires a fresh RGB-D observation.

1. Navigate to workbench and let the base settle. Request look at the workbench and inspect the registered block point.
2. Request pick up the calibration block. The server opens the hand, plans a pregrasp 110 mm above the observed centre and refreshes the observation before approach.
3. MoveIt permits contact between the target and designated hand links. The hand advances through four bounded power-grasp targets. Timestamps from the thumb and the same opposing digit must span at least 0.30 simulation seconds on the named cube.
4. The payload enters the planning model and the arm requests a 60 mm lift. The observed block must rise by at least 40 mm. Contact retention is monitored while held.
5. Place the calibration block on the workbench requests lowering at the other nest. The server opens the hand, withdraws, then checks measured opening, tool-to-object separation and distinct post-withdrawal observations spanning 0.35 simulation seconds. The observed centre must stay within 35 mm of the requested point and within 12 mm of the first observation in the stable interval.
6. Inspect the action result and the actual object trajectory. Record displacement, pose error, pad events and any solver instability on Ubuntu.

Object identity mismatch, unavailable TF, stale depth, failed planning, missed contact, lost retention and unconfirmed placement all prevent success. Lost retention requests the independent stop. Uncertain retention blocks destination moves. After inspecting the scene, reset if needed and authorize release/recovery with open hand. A blind or occluded release may require operator intervention. Return the world to a known state before retrying after a dropped object.

The grip command stops after verified contact. Hold is active only for the supported block. Payload navigation, hand-to-person release, screwdriver delivery and sorting are planned. The stock screwdriver, wrench, box and bottle are physical props with registry entries. They have no validated perception/grasp pipeline.
