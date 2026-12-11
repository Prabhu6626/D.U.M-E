# Motion planning

The SRDF defines arm, hand, head and a combined arm_hand replay group. A planar virtual joint connects odom to the mobile root. Trajectory requests plan only the requested group. Adjacent links are excluded from self-collision checks. Non-adjacent links remain checked. Static endpoint envelope tests exercise every named pose and grasp separately.

The OMPL pipeline runs start-state bound and collision checks, RRTConnect, time parameterization, final validation and trajectory display. The task server scales joint velocity to 30% and acceleration to 24% for planned motion. Joint and Cartesian requests use toleranced goal constraints. Cartesian requests may follow a curved path to the pose.

Before manipulation, ApplyPlanningScene installs fixture geometry, the floor and props in the registered workshop frame. Fixed geometry comes from the same layout as the world. Unobserved props retain spawn priors. Moving an untracked prop invalidates those assumptions. The known block receives fresh depth updates when visible.

For the final approach, finger closure, release opening and withdrawal, the planner copies the current allowed collision matrix into the individual MoveGroup goal and permits contact between the named block and the hand links. Each goal owns its exception. Cancelling the goal needs no shared collision-rule cleanup. [Jazzy MoveIt plan execution](https://github.com/moveit/moveit2/blob/jazzy/moveit_ros/planning/plan_execution/src/plan_execution.cpp)

After sustained opposed contacts, one attachment operation transfers the registered block geometry into the robot planning state. Its measured centre and fixture-aligned orientation are expressed in the fixture frame. MoveIt reports the attached link before lifting. During release the supervisor waits for outstanding scene writes, checks the actual attachment, opens the hand, and confirms detachment before refreshing world geometry. The simulator continues to calculate all object forces. Unknown environment geometry and moving people do not have continuous 3D collision coverage.

A planning failure returns through /dume/task. Inspect /monitored_planning_scene and the goal marker before changing limits or collision exclusions. [MoveIt controller integration](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html)
