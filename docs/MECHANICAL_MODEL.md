# Mechanical model

The transport mesh spans 621 × 552 × 1,065 mm. Wheel centre coordinates are X ±0.20 m and Y ±0.23 m. The visualization includes motor cans, tread blocks, rim spokes, rear pack connector, cover screws, an emergency-stop cap, shoulder bracing, end caps, finger pivots and pad surfaces. The model uses original generated geometry.

| Source | Output |
|---|---|
| tools/components.py and tools/mesh.py | Metric turned and bevelled profiles, gearbox and knuckle assemblies |
| tools/robot.py | Link meshes, collision envelopes, mass properties, controllers and semantic geometry |
| tools/atlas.py | Per-link PBR GLB files, assembled GLB, directional brush normal texture and design illustration |
| tools/workshop.py | Physical fixtures, props, map projection and collision scene |

Gazebo receives link-local GLB geometry. RViz uses the corresponding DAE meshes. The full GLB adds the root transformation for a Y-up glTF viewer. The finish library assigns distinct metalness, roughness, indicator emission and rubber properties. UV projections carry fine directional brushing on aluminium and titanium. Body outlines, screw heads and wheel tread are geometry. Collision computation uses the authored URDF boxes and cylinders. The visual wheel extends approximately 7 mm beyond its contact-cylinder width on each side at the hub.

## Mass and load model

The estimated robot mass is 46.586 kg. The deck allocates 72% of its 25 kg to its lower solid as a pack/drive proxy and 28% to its upper structure. The compute enclosure contributes 6.1 kg, four wheels contribute 5.4 kg and the pedestal contributes 1.8 kg. Component fractions for compound links are explicit in tools/robot.py. Each solid contributes its central box or cylinder tensor plus a parallel-axis term about the combined centre. All physical links have inertia. Coordinate-only leaves carry no physical mass.

For a level floor the static support rectangle uses the four wheel centres. The analysis sums each link mass times its transformed inertial origin and adds a hypothetical 64 g block at tool0. The shortest horizontal distance from this centre to the rectangle edge is the support margin. In transport it is about 193 mm, with a modelled centre 304 mm above the floor. Across the eight authored arm poses, with open hand and neutral head, the smallest sampled margin is about 174 mm at reach. The test does not sample the entire workspace. Braking, slopes, wheel unloading, joint acceleration, external contact and cable forces require dynamic tests.

At the configured straight-line acceleration, a rigid-body estimate of the transport load shift is 0.304 × 0.32 / 9.81 ≈ 10 mm. This is a screening calculation based on authored mass properties. It does not establish a safe payload rating. Measure actual segment masses and centres before sizing drives or approving travel with a payload.

## Editing and regeneration

From the repository root run `python3 tools/atlas.py` to regenerate robot descriptions, both visual formats and the preview. Run `python3 tools/workshop.py` after changing the world layout. Run `python3 tools/static_review.py` to inspect generated references and geometry. These commands use the Python standard library. Robot dynamics and contact testing belong on Ubuntu.
