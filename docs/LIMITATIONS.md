# Current limits

| Area | Boundary in this revision |
|---|---|
| Execution evidence | Build, startup, controllers, dynamics and all integration scenarios await Ubuntu execution |
| Mechanical design | Estimated masses, simplified collision solids, fixed axle brackets, conceptual cable routes and no measured payload rating |
| Rendering | Original production assets and static mechanical preview exist. Actual OGRE/RViz rendering, materials and frame alignment await inspection |
| Stability | Gravity-only sampled margins and one flat-floor model. No measured wheel load, slope, braking or transient tipping validation |
| Arm and hand | Endpoint envelope and kinematic checks only. Controller tuning, swept paths, grip torque, contact reliability and reach under load remain open |
| Perception | One coloured block with a fixture-specific centre estimate. Lighting, motion, occlusion and other tools can cause rejection |
| Manipulation | One proposed block transfer and holding state. Visibility is required during lift/release. No validated repeatability or general tool selection |
| Travel | Static map and wheel odometry, partial scan coverage, no payload travel. Charger goal ends at a pre-dock pose |
| Interaction | Single optional human proposal, no persistent identity or automatic reacquisition. Local speech decoding, multi-person tracking and handover remain planned |
| Teaching | Timestamped arm/hand replay with matched starting context. Loaded, segmented, moving-base or contact-intensive recordings remain useful as datasets |
| Safety | Trusted ROS graph and software stop. Low-level controller access, process failure, blind zones and gravity-driven motion require independent hardware safeguards |
| Hardware | Electrical design, production CAD, safety-rated devices and physical tests remain outstanding |

Supported operations may return a failure when sensor data, planner solutions or contact evidence are missing. An explicit failure is part of the implemented contract. The validation matrix records the acceptance work still required.
