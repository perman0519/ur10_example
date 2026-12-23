# Mobile dual-arm robot: sources and licences of the 3D models

The models used on the mobile dual-arm page (`mobile.html`) are listed in two groups: those **from official sources** and **approximate models newly made from public specifications and photos**. The full licence texts are available through the "Open-source licenses" link on the web page.

## Models from official sources

| Part | Source | Licence | What is used |
|---|---|---|---|
| AMR MiR250 | [DFKI-NI/mir_robot](https://github.com/DFKI-NI/mir_robot) `0f32785`, `mir_description` | BSD-3-Clause ([LICENSE](../models/assets/mir250/LICENSE)) | Meshes of the chassis, casters and scanners, and the wheel positions |
| 2 × UR7e | [UniversalRobots/Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) `d2d53bb`, `config/ur7e` | BSD-3-Clause ([LICENSE](../models/assets/ur7e/LICENSE)) | Kinematic dimensions, joint limits, mass and inertia, and the link meshes named by `config/ur7e` (`meshes/ur5e`) |
| 2 × CB5.6 OEM DC controller | STEP file `1005703_A.step` from Universal Robots | [Terms and Conditions for Use of Graphical Documentation](../models/assets/cb5/TERMS.txt) | Outer mesh |
| 2 × RG2 | [tonydle/OnRobot_ROS2_Description](https://github.com/tonydle/OnRobot_ROS2_Description) | MIT ([LICENSE](../models/assets/rg2/LICENSE)) | The model of the existing fixed simulator, unchanged |
| 2 × wrist D435, head D435i | [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) `realsense_d435i` | Apache-2.0 ([full text](licenses/realsense.txt)) | The model of the existing fixed simulator, unchanged. Both types look the same from outside, so they share one mesh. |

The following notice goes with the UR controller mesh. *© 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of Graphical Documentation.*

The original meshes were reduced with [tools/convert_mobile_meshes.py](../tools/convert_mobile_meshes.py). The surface may deviate from the original by at most 0.4 mm for the MiR250 chassis, 0.8 mm for the casters and scanners, and 0.5 mm for the controller. The original STEP file of 28 MB is not in the repository.

These points differ from the official sources.

- The wheels, lamps and blue lights of the MiR250 are missing from the original mesh or fused into one piece with it, so they were made from basic shapes. The 2 drive wheels and 4 casters each turn separately.
- The mass of the MiR250, 94 kg, is the value from the product specification. No values are published for the centre of mass and the inertia, so they were calculated from the positions in the URDF and an assumed box shape.
- The part of each wheel that touches the floor is a sphere. With a cylinder, MuJoCo computes a line contact, which blocks turning on the spot.
- The UR7e uses nominal dimensions, not the calibration of a particular robot.
- The controller case measures 451×168×150 mm. The original STEP file includes connectors and mounting parts, which makes the outer dimensions 492×199×196 mm, and the space in the control box was laid out for this size. The mass is 4.3 kg.

## Approximate models

These are parts for which no official CAD was found or that exist only in this project. [scripts/mobile-parts.mjs](scripts/mobile-parts.mjs) creates the solid meshes to match reference pictures and public specifications, and the dimensions are in [mjcf/mobile.json](mjcf/mobile.json). **The masses and dimensions are assumed values, not drawings of real parts.**

| Part | Size (mm) | Mass |
|---|---|---|
| Integrated control box, including vents, service door, emergency stop button and status lights | 760 × 540 × 215 | 18 kg |
| Battery | 270 × 240 × 170 | 14 kg |
| DC power supply | 240 × 200 × 90 | 3 kg |
| Centre frame, including ribs, arm mounting plates on both sides, bolts and cable hoses | Arm mounting height 820 | 22 kg |
| Head camera post and bracket | Camera height 1080 | 1.2 kg |
| Wrist camera brackets | Made to fit the existing wrist camera position | Ignored |
| Rack stand, box stands, factory floor and surrounding equipment | Made to fit the scene | Fixed |

The load on the AMR, including the arms and grippers, is about 112 kg, which is below the maximum payload of the MiR250, 250 kg. The whole robot weighs about 206 kg.

## Taken over from the existing simulator

The discs (diameter 310 mm, thickness 12 mm, 3.5 kg), the rings (outer diameter 360 mm, inner diameter 280 mm, thickness 12 mm, 1 kg) and the slotted boxes use the shape code and dimensions of the fixed simulator (`mjcf/parts.json`) unchanged. The same box stands once on the left and once on the right, with foam added at the bottom to set the height at which the plates sit (60 mm in the disc box, 10 mm in the ring box). The parts rack is made with the same code, and only its size, the number of plates and their spacing (60 mm) were changed.

## Rebuilding

```bash
python3 -I tools/convert_mobile_meshes.py ur7e   <Universal_Robots_ROS2_Description> models/assets/ur7e
python3 -I tools/convert_mobile_meshes.py mir250 <mir_robot>                         models/assets/mir250
python3 -I tools/convert_mobile_meshes.py cb5    <1005703_A.step>                    models/assets/cb5
cd web_mujoco && npm run assets
```
