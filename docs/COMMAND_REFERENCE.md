# Command reference

Run `ros2 run dume_assistant command "COMMAND"` in a sourced Ubuntu terminal. The parser is case-insensitive and accepts an optional DUM-E prefix. All numeric values use metres, radians and seconds. Long-running requests return feedback on the task action. Ctrl-C in the text client requests cancellation.

| Capability | Accepted examples |
|---|---|
| Bounded base motion | move forward, move backward, turn left, turn right, drive 0.12 0.20 |
| Stations | return home, go to the workbench, go to the shelves, go to the charging station |
| Arm | arm home, arm rest, move to ready position, reach forward, joint elbow_flex -0.8 |
| Cartesian | move arm up, move arm left, jog 0.025 0 0, xyz 0.42 -0.09 0.84 |
| Full arm target | arm-joints 0 0.17 0 -0.70 -0.16 0 0 |
| Hand | open hand, close your hand, release it, use pinch grasp, use power grasp, use three-finger grasp, use precision grasp |
| Finger | finger index_proximal_joint 0.35, finger thumb_opposition 0.40 |
| Manipulate | grip the calibration block, pick up the calibration block, place the calibration block on the workbench |
| Placement point | place 1.19 0.19 0.837, interpreted in the registered fixture frame |
| Head and follow | look forward, look at the workbench, look at me, follow me |
| Learning | record inspection, pause recording, continue recording, stop recording success, save this demonstration, replay inspection |
| Priority | stop, cancel, stop finger movement, pause, resume, stop everything |

Bring me the screwdriver and organize the components produce a planned-task failure. Targets such as “this” require an identified object. Unsupported names, unknown commands, missing observations and unavailable capabilities return a reason or busy rejection. Voice clients may pass a locally transcribed string through the same action. Speech decoding is planned.

The keyboard map lives in dume_assistant/config/keys.json. Override it with `ros2 run dume_assistant keyboard --ros-args -p keymap:=/absolute/path/keys.json`. Unbound keys do nothing. Base translation and yaw are bounded even if a mapping requests a larger speed. Space goes directly to /dume/safety/stop. Esc and X request cancellation. P cancels and pauses admission. U resumes admission. No key resumes an interrupted trajectory automatically.
