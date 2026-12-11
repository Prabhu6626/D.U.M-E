# Arm control

The task supervisor accepts named states, seven-element joint vectors, a single joint edit, incremental Cartesian jogs and Cartesian TCP goals. It requests a current planning scene and a stationary base first. The MoveGroup action checks start/goal validity, plans and time-parameterizes a path. The trajectory controller handles execution. Reported subsystem errors and timeouts abort the task.

| Request | Meaning |
|---|---|
| arm home, arm safe | Folded zero vector, also used for transport |
| arm rest, arm ready | Relaxed and approach postures |
| arm reach, arm pick, arm place | Candidate joint configurations for evaluation |
| arm inspection | Elevated inspection posture |
| joint elbow_flex -0.8 | Change one named axis with remaining targets sampled from feedback |
| arm-joints 0 0.17 0 -0.70 -0.16 0 0 | Seven targets in controller order |
| xyz 0.42 -0.09 0.84 | Target in base_footprint, preserving current tool orientation |
| jog 0.025 0 0 | Increment current TCP in base coordinates |

Named pick and place postures move the arm. Use the object task to request a feedback-verified pickup. To stop, cancel the top-level action or call /dume/cancel. Pause cancels motion and holds admission. Resume admits a new command. A suspended trajectory must be replanned from actual feedback. The independent safety stop deactivates controllers.
