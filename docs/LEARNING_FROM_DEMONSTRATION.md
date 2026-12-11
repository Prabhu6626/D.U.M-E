# Teaching and replay

Manual teaching uses the normal arm, hand and base command paths. Start with record TASK_NAME. A new unique directory is allocated under ~/.local/share/dume/recordings, or the recordings launch argument. Joint feedback drives sampling at up to 20 simulation Hz. Pause recording and continue recording split the capture into segments. Stop recording success, failure or unrated finalizes it. Save this demonstration finalizes an open capture or repeats the last saved ID.

## Schema 1

| Artifact | Contents |
|---|---|
| metadata.json | Task label, unique ID, version, units, first/last sample time, segment count, command history, outcome and sample count |
| samples.jsonl | One JSON object per measured frame. Nanosecond ROS simulation stamp, joint position and velocity dictionaries, odometry-frame X/Y/yaw, held object, current named-block contact digits, timestamped optical observations, sensor timestamps and active mode |
| rgb/ | Optional JPEG observations at up to 2 simulation Hz when record_images:=true. Each referenced image has its own timestamp |

An active capture uses a .partial directory. Finalization flushes the streams and renames the directory on the same filesystem. Readers ignore unfinished captures. A backward or repeated sample time pauses capture and marks the session unsuitable for replay. An absent object observation or base pose is stored explicitly through missing keys or null. Recording does not interpolate missing measurements.

## Replay contract

Replay resolves an exact ID or a unique label. It accepts continuous, stationary-base/head, unloaded captures of 2–3,600 samples. The first joint posture must match current feedback within 0.025 rad. Preflight checks timestamps, finite values, joint bounds, sample velocities, velocity differences, endpoint speed and scene validity at interpolated joint intervals no larger than 0.015 rad. MoveIt dispatches a single timed arm/hand RobotTrajectory. A paused segment, failure annotation, contact capture, moving base or changed starting posture prevents replay.

Position-only waypoints preserve the recorded intervals after a 100 ms initial offset. Exact commanded positions and times can be reproduced, while physical tracking depends on the controllers. Monitor feedback and record failure when divergence exceeds the test tolerance. Replay does not move the base to match a recording.

## Future policy boundary

A future dataset reader consumes versioned timestamped observations and the command/outcome metadata. An offline policy may propose a named task, joint target or object goal to /dume/task. The supervisor retains motion ownership, collision checks and cancellation. Hold out whole tasks and scene configurations when evaluating adaptation to pose or lighting changes. Behavior cloning, diffusion policies, reinforcement learning and vision-language-action models require separate training and evaluation. No training has been performed.
