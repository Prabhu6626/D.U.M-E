# Hardware migration

1. Freeze a mechanically validated revision. Weigh each module, locate its centre of mass, measure wheel compliance, estimate inertias from CAD and compare with physical pendulum measurements.
2. Size bearings, gearboxes and brakes for stalled, accelerated, extended and power-off loads. Route tendon and electrical paths through full travel with service loops and mechanical stops. Verify support polygon and stability on the intended floor.
3. Specify voltage, motor drivers, BMS, fusing, isolation, current limits and charge interlock. Establish the energy budget from measured load cycles. The simulator has no validated battery runtime.
4. Implement a ros2_control hardware system with the existing joint names and units. Preserve encoder timestamps, sign conventions, limit enforcement, current/torque reporting, communication watchdogs and safe state on driver faults.
5. Install independent emergency stopping hardware, validated braking or safe torque removal as appropriate, protective sensing and manual isolation. Analyze the consequences of removing drive power while holding a load.
6. Calibrate cameras and TF extrinsics against physical targets, then validate joint zeros, odometry, braking and collision clearances at reduced speed with an exclusion zone.
7. Requalify manipulation using instrumented loads and compliant fingertips. Introduce human proximity and handover only after separate physical risk assessment and measured stopping performance.

The current meshes omit manufacturing tolerances, electrical drawings and actuator part numbers. The PBR asset is an inspection and communication aid. Hardware deployment has no acceptance evidence.
