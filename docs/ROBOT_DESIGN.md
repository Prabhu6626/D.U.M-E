# Robot design

The reference prototype fits under a 1.1 m shelf in transport posture. The driver board and battery occupy the low chassis between four fixed axle brackets. An aluminium service deck carries the vented compute enclosure. The arm pedestal bolts through the roof to a proposed internal frame. The head has a separate aft mast so the camera can observe the hand while the arm moves.

| Assembly | Design choices | Open measurement |
|---|---|---|
| Base | 190 mm wheels, 400 mm between axles, bolt-on gearmotors, rubber bumpers | Tyre compression, skid loss and continuous motor torque |
| Body | Rear pack access, charger socket, roof stop button and vented service panels | Pack voltage, usable capacity, BMS and cooling airflow |
| Head | Independent pan and tilt, central RGB lens, two depth windows | Optical alignment and occlusion at each workstation |
| Arm | Braced mount, three shoulder axes, geared elbow, three wrist axes | Backlash, bearing load, cable bend radius and thermal duty |
| Hand | Removable palm flange, exposed knuckle pins, five cable routes and rubber pads | Contact area, pad friction and transmission losses |

The simulated head uses registered RGB-D. The side windows reserve a stereo/IR baseline for hardware. A microphone, speaker, battery discharge curve and charger protocol remain design work. The shell meshes are visual reference solids. Fabrication requires tolerance drawings, interfaces and recoverable service access.
