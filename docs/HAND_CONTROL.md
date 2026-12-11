# Hand control

Each of the four fingers has proximal, middle and distal flexion. The thumb adds opposition at a separate saddle. Joint names combine digit and segment with the suffix _joint. thumb_opposition addresses the saddle. The palm carries machined knuckles, a flange, raised pad surfaces and visible tendon paths. Tendon elasticity and motor packaging are future mechanical work.

The hand controller accepts a full 16-axis trajectory through MoveIt. Its ros2_control command interface is effort, with position/velocity feedback and per-axis proportional/derivative control. Controller output clamps and URDF limits cap requested joint torques at 0.23 or 0.42 Nm for finger flexion and 0.8 Nm for opposition. These estimates require contact tuning. Joint torque alone cannot measure a fingertip's normal force.

Open, fist, power, pinch, precision, three_finger and release are software synergies in config/robot.json. Different finger subsets flex for each grasp. Individual edits use commands such as `finger index_proximal_joint 0.35`. Planning checks the entire group and sends a full vector. Opening or closing in free space reports trajectory completion. A grip task additionally requires two distinct digits, including the thumb, to report the same target continuously.

Each distal segment has its own simplified collision body and contact sensor. Contact covers the distal collision envelope, including its edges. A smaller instrumented pad, calibrated pressure map and slip estimation would improve discrimination. Finger physics, grip stability and commanded-force accuracy remain NOT RUN.
