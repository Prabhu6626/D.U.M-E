# Perception

The head publishes 640 × 480 registered RGB and depth at a requested 15 Hz. The depth camera supplies calibration. For cloud subscribers the observation node deprojects every second pixel in each dimension to an organized XYZ/RGB cloud in camera_optical_frame. The block pipeline synchronizes RGB and depth within 35 ms, checks matching optical frames and image dimensions, then segments the green region in HSV. It rejects multiple qualifying regions and implausible physical widths or depth spread.

For centroid (u,v), depth z and intrinsics fx, fy, cx, cy, the optical point is ((u−cx)z/fx, (v−cy)z/fy, z). A half-block correction estimates the centre behind the visible surface. This assumes an isolated, known cube. The pipeline emits a stamped centre point. Orientation comes from the fixed grasp fixture assumption. Complex object orientation and persistent multi-object tracking remain planned.

The registry includes mass, collision dimensions, grasp family, affordances and initial world coordinates. Live observations override the target prior for planning. The scan feeds Nav2 obstacle layers. Fixed workshop geometry comes from the world definition. Images, their metadata and the observation timestamp are available to teaching.

To add another object, author its physical properties in tools/workshop.py, declare a unique observation stream and validate depth, orientation and grasp geometry before adding a motion command. A future local detector can publish the same stamped observation contract. No custom model has been trained.
