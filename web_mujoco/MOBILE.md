# Mobile dual-arm robot simulator

A robot made of a MiR250 with two UR7e arms on top drives through a factory by itself. It moves the discs from the rack into the slotted box on the left and the rings (discs with a hole) into the slotted box on the right. Depth cameras find where the plates are and which slots are empty. Press **Start Mission** once and everything runs automatically to the end. There is no manual control of the AMR.

The rolling of the wheels and the grasping and insertion of the plates are all computed by MuJoCo WASM from contact and friction. Nothing plays back recorded joint motion or teleports objects.

![Both arms carrying a ring to the right box](docs/mobile.jpg)

| Ready pose | Driving route (top view) | Insertion into a slot | Phone |
|---|---|---|---|
| ![The robot from the front](docs/mobile-robot.jpg) | ![Driving along the planned route](docs/mobile-route.jpg) | ![Inserting a plate into a slot](docs/mobile-insert.jpg) | ![Phone screen](docs/mobile-phone.jpg) |

## Running

```bash
cd web_mujoco
npm ci
npm run dev        # http://127.0.0.1:5173/mobile.html
npm run build      # dist/index.html, dist/mobile.html
npm test
npm run test:e2e
```

The page consists of static files only, so it runs on GitHub Pages without a server. It downloads only the WASM and `mobile.bin` (1.2 MB), not the models of the fixed cell.

## Controls

| Button | Shortcut | Action |
|---|---|---|
| Start Mission | Enter | Runs automatically from start to end |
| Pause / Resume | Space | Also stops the physics |
| Stop | Esc | Brings the wheels and both arms to a smooth stop within 0.4 s. A held plate is not released |
| Reset | 0 | Puts the robot and the plates back in the initial layout |
| 0.5× 1× 2× 4× | | Simulation speed |
| Viewpoint | R Z X C | Initial view, top view (straight above the robot), front, side. The mouse and fingers also rotate, zoom and move the view |
| Depth / Colour | | Kind of picture shown for the three depth cameras |

`Display` switches these on and off: following the robot, the planned route, the arm target pose, the inside of the control box and the depth cameras. The robot's blue light turns yellow when paused and red after a stop or a failure. The page draws at most 60 frames per second, even on a monitor with a higher refresh rate.

The colours on the screen mean the following.

- Blue dashed line: the route the AMR is going to take
- Green dashed rectangle: the target docking position
- Translucent green arms: the pose of both arms at the end of the current step
- Orange plate: the plate being moved now
- Bright green circle: the slot the plate goes into. It is drawn so that it stays visible behind the box wall.
- White lines on the depth pictures: the plate outlines and empty slots found in the picture. Magenta marks the plate being moved and the slot it goes into.

## Work sequence and state machine

The states are in [src/mobile/mission.ts](src/mobile/mission.ts). Each one moves on only when its condition is met.

| State | Condition for moving on |
|---|---|
| `IDLE` | Start Mission |
| `PREPARE_TRAVEL` | Both arms have finished folding in towards the chassis |
| `NAVIGATE_TO_WORKSTATION` | The robot has turned towards the rack and is 0.3 m from the docking position |
| `ALIGN_AND_DOCK` | Standing still for 0.4 s with a position error within 5 mm and a heading error within 0.3°. Otherwise the robot backs off 0.6 m and docks again, at most twice |
| `SCAN_BOXES` | Both arms have taken pictures looking straight down from above their own box, and the depth pictures have given the position of both boxes, the state of their slots and the plates on the rack |
| `DETECT_TARGET` | Among the plates found in the pictures, one is chosen that stands upright and has an empty slot in its box |
| `PLAN_DUAL_ARM_PATH` | Both arms have an IK solution and the whole path from approach to return is free of collisions |
| `APPROACH` | The grasp position is reached |
| `GRASP` | For 0.12 s, both fingertips of both grippers touch the plate and the opening matches the thickness within 4 mm |
| `LIFT`, `TRANSFER_TO_LEFT_BOX` (discs), `TRANSFER_TO_RIGHT_BOX` (rings) | Both arms keep their hold and the plate has slipped no more than 12 mm in the hands |
| `ALIGN_SLOT` | Within 4.5 mm of the slot centre and 2° of tilt |
| `INSERT`, `RELEASE` | The plate rests on the bottom of the slot and is clear of both grippers |
| `RETRACT` | Both arms are back in the ready pose |
| `CHECK_REMAINING_OBJECTS` | New depth pictures confirm that the slot just used is filled. If plates to move and empty slots remain, it goes back to `DETECT_TARGET`, otherwise to `COMPLETE` |

The rack holds 5 discs and 4 rings, and each box has 4 empty slots. The discs are moved first, starting from the outside, and then the rings. After 8 plates all slots are full, so the mission completes with 1 disc left on the rack. The number and spacing of the plates and the positions of the boxes are in `mjcf/mobile.json`.

In the following cases the state becomes `FAILED`, the robot stops and the reason is shown on the screen: no IK solution, no collision-free path, joint limit, unexpected contact, failed grasp, plate lost on the way, slip, failed slot alignment, plate not resting on the bottom, no upright plate on the rack, no empty slot, box not found in the depth pictures, failed docking. Pressing Stop leads to `STOPPED`. Both states are left with Reset, which starts over.

## Structure

| Location | Role |
|---|---|
| `../models/mir250.xml`, `../models/ur7e.xml` | MJCF made from the official meshes and dimensions |
| `mjcf/mobile.json`, `scripts/mobile-parts.mjs` | Dimensions and mesh generation for the control box, frame, battery, camera brackets, rack and boxes |
| `src/mobile/plates.ts` | Names and kinds of the plates, and the lead arm and box for each kind |
| `src/mobile/scene.ts` | Combines the MiR250, the control box, two UR7e, two RG2 and the workstation with `mjSpec`. Creates the physics model and the planning model |
| `src/mobile/simulation.ts` | Drives the wheels, arms and grippers, judges contact and grasp, tracks the slot states |
| `src/mobile/route.ts`, `navigator.ts` | Route of straight lines and turns on the spot, speed planning, route following, precise docking |
| `src/robot/ur-ik.ts` | Analytic IK for the UR7e (up to 8 solutions) |
| `src/mobile/planning-arms.ts`, `planner.ts` | Collision checks for both arms and path planning for grasp, transfer and insertion |
| `src/mobile/mission.ts` | State machine and failure handling |
| `src/mobile/viewer.ts`, `solids.ts`, `decor.ts`, `overlay.ts` | 3D view, factory background, display of the route and the target pose |
| `src/mobile/sensors.ts`, `cameras.ts`, `camera-panel.ts` | Position and specification of the depth cameras, creation of the depth and colour pictures, picture panel |
| `src/mobile/perception.ts` | Computes the kind and pose of the plates, the position of the boxes and the slot states from the depth pictures |
| `src/mobile/sight.ts` | Remembers the findings and passes them to the mission as plate names, empty slots and obstacles |
| `src/mobile/main.ts`, `panel.ts`, `text.ts`, `clock.ts` | Page, panel, Korean and English texts, simulation speed |

The following are taken unchanged from the fixed simulator: discs, rings, slotted boxes, rack, RG2, wrist cameras, joint interpolation (`spline.ts`, `smooth.ts`), the base of the collision checks (`planning-robot.ts`), finger coupling and friction pads, handling of the display meshes, and the design. Parts used by both pages were moved to `src/sim/spec.ts` and `src/view/stage.ts`.

### Robot

- The chassis is a free body and moves because its 2 drive wheels and 4 casters roll on the floor. Only target angles for the wheels are commanded, and the chassis position is never changed directly. The control box, frame, cameras and both arms are child bodies fixed to the chassis, so they do not shift while driving.
- The wheel contact is stiffer than the MuJoCo default (`solref` 0.005 s). With the default (0.02 s) the tyres were pushed in and sprang back, the 206 kg robot swayed from side to side about 4 times per second, and its turning rate swung by up to 19°/s while docking. The sway during docking is now 0.1°/s or less.
- Display meshes and collision shapes are separate. Collisions between the two arms, the two hands, the chassis, the equipment and the plates are all checked.
- The arms are moved by position servos with torque limits (150, 150, 150, 28, 28, 28 Nm).

### Driving

The AMR drives straight along the aisle, stops beside the workstation, turns 90° on the spot, crosses the yellow dashed line at a right angle and goes straight into the green bay. The rack is to the side of the direction of entry, so the robot turns once more towards the rack inside the bay and docks by covering the last 0.3 m at 0.2 m/s. Straight driving and turning are never mixed. Straight driving uses an acceleration of 0.5 m/s² and a top speed of 0.85 m/s, and turning goes up to 0.9 rad/s. There is no SLAM, Nav2 or lidar perception, and the position is taken from the simulator.

While driving, both arms are folded above the chassis. The left arm is folded at the front and the right arm at the back, at least 5 cm apart, and lengthwise they stay within the chassis (800 mm). Sideways, only the shoulder joints fixed to the frame stick out 24 mm beyond the chassis. The folded height is 1.25 m above the floor.

### Dual-arm transfer

The arm on the side of the box is the lead arm. The left arm for discs, or the right arm for rings, holds the top centre of the plate, and the other arm holds the rim 45° further down on the robot's side. The ready poses and the travel poses of the two arms are mirror images. When the mission moves on from discs to rings, the elbows therefore keep their direction and the arms only swap roles.

To keep both hands still relative to the plate, the IK of both arms is solved together along the whole path. Combinations with little motion and far from singular poses are tried first, and collisions are checked for every 2° of joint motion. Planning takes about 0.2 s per plate and is split into small pieces so that the page does not freeze.

The box has a notch for the hand only in the middle. Once the plate is about a third of the way into the slot and the dividers support it, the helper arm lets go and the lead arm inserts it the rest of the way.

### Finding plates and empty slots by depth

![Both arms looking down into the boxes from above](docs/mobile-scan.jpg)

The positions of the plates and boxes and the empty slots are not read from the simulator but computed from three depth pictures. The true positions in the simulator are used only to calculate the perception error, and to monitor slip, alignment and seating during the transfer.

1. **Looking from above**: After docking, both arms move over their own boxes at the same time and point the wrist cameras straight down from 40 cm above the top of the box. The head camera sees the whole rack without the arms in the way. Looking at an angle from the ready pose gives a box position that is off by 5 mm, compared with 0.2 mm from above.
2. **Box position**: The points on the top of the rim and on the four inner walls are fitted to the box dimensions to get the position and direction.
3. **Slot state**: For each slot, the rays passing through the place where a plate would stand are examined. If the rays are blocked there, the slot holds a plate. If they pass on to a greater depth, the slot is empty. If they hit the top of the blocking foam, the slot cannot be used. A slot that is not clearly visible does not count as empty.
4. **Plate position**: The points above the rack pins are separated by plate. The shapes of a disc and a ring are both fitted, and the better fit is chosen. Centre and tilt are found together, compared again with the shape seen by the cameras, and rejected if they do not match.

After each inserted plate, new pictures are taken from the ready pose to check the slots and plates again. The boxes do not move, so their positions from the first look from above are kept. If the slot just filled looks empty, the mission stops with `FAILED`. One search takes about 0.05 s.

The dimensions of the boxes and plates and the rough locations of the rack and boxes are known in advance. This is not recognition of objects never seen before.

### Depth cameras

![Depth pictures of the two wrist cameras looking down into the boxes and of the head camera. White lines are the plates and empty slots found](docs/mobile-depth.jpg)

The pictures of the head D435i and the two wrist D435 are shown live at 30 frames per second. On a wide screen they are to the right of the 3D view, and on a phone they are below `Progress` in the panel.

- All three are cameras of the MuJoCo model (`mjCamera`). Their position and direction come from `cam_xpos` and `cam_xmat`, which MuJoCo computes at every step, so they move with the arms and the chassis. Mounting positions and specifications are in [src/mobile/sensors.ts](src/mobile/sensors.ts).
- Depth is 424×240 pixels with a vertical field of view of 58°. The scene is drawn from the camera position and the distance at each pixel is read as a 16-bit value in mm. As with the Z16 format of RealSense, this is the distance along the optical axis, not the straight-line distance from the lens. Anything closer than 0.105 m or farther than 10 m has no value and is shown in black.
- The colours run from 0.2 m (blue) to 4 m (red), with finer steps at close range. The number next to the name is the distance of the point in the middle of the picture.
- Colour has a vertical field of view of 42°. Marks that are only drawn on the screen, such as the planned route or the target pose, do not appear in the camera pictures.
- The WASM version has no MuJoCo depth rendering. `mj_multiRay`, which measures with rays, took 200–260 ms for one 424×240 picture and was too slow for live use. The pictures are therefore drawn by the GPU and were checked against distances measured with `mj_ray`.
- When the page slows down, only one camera is drawn per frame to keep the mission speed. Pictures that are not visible are not drawn.

## Test results (2026-12-23)

Environment: M1 Pro, macOS, Node.js 26, Chromium, MuJoCo 4.0.1.

98 unit tests (13 of them for this page) and the 4 Chromium browser tests of this page passed. The browser tests also passed with software rendering without a GPU. Two screens are tested: desktop (1360×820) and phone in portrait (393×659).

| Item | Result |
|---|---|
| Full mission, 1× speed, production build | Completed in 116.4 s. 4 discs and 4 rings placed one by one in the 8 slots |
| Drawing | 60 FPS with the depth cameras on. All 6,982 frames within 16.8 ms. 60 FPS at 4× speed as well |
| Depth cameras | All three at 30 frames per second. With them on, the page keeps 60 FPS and 1.00× speed |
| Difference between depth values and MuJoCo rays (`mj_ray`) | Median 0.3–0.6 mm over about 1,660 points. Floor, boxes, rack and discs 0.5 mm or less. The collision shapes of the arms are simpler than their looks, so some points differ by about 2 cm |
| Finding plates, pictures without noise | All 70 plates in 12 situations found, with the right kind. Centre error: median 0.1 mm, maximum 0.4 mm |
| Finding plates, D435-level noise | All 420 plates found. Centre error: median 0.6 mm, 95% 2.0 mm, maximum 4.3 mm. Along the thickness at most 0.7 mm |
| Finding slots, D435-level noise | Open slots were examined 576 times and every answer was right. Sideways error of slots seen from above at most 0.12 mm |
| Full mission with noise | With two different noise samples, all 8 plates were placed and the mission completed. The offset from the slot centre was 0.3–1.7 mm, similar to the runs without noise |
| Driving across the dashed line | Within 0.1 mm of the route and 0.02° of the right angle |
| Docking error | About 1 mm, 0.02° |
| Sideways sway of the chassis while docking | Turning rate of 0.1°/s or less |
| Pushed 30 mm sideways while docking | Backed off, docked again and ended at 3.1 mm |
| Offset from the slot centre | Discs 1.2–1.7 mm, rings 0.3–0.4 mm |
| Slip in the hands | At most 0.9 mm |
| Unexpected contacts | 0 |
| Driving test with the wheels only | Forward 1.60 m, backward 1.60 m (commanded 1.6 m), turn on the spot 1.60 rad (commanded 1.6 rad) |
| Path planning | All 36 combinations succeeded: 5 discs with the left slots and 4 rings with the right slots. 0.2–0.3 s per combination. Only the 8 that occur in the mission were actually carried out |

Failure handling was tested by creating the situations on purpose: an object appearing in front of an arm during the transfer, a slot out of reach of the arms (IK failure), a plate vanishing just before the grasp, both boxes already full (seen by depth), and a push of 20 mm at every docking. Each one led to `FAILED` with the matching reason and the robot stopped. With 3 plates put into a box beforehand, the robot avoided those slots and used only the empty ones. Pressing Stop during a transfer stopped the robot with the plate still held, and after Reset it started over from the beginning.

## Known limits

- **Do not lift the 3.5 kg disc with a real RG2.** The friction grip payload of the RG2 is about 2 kg. The disc can be lifted here because the pads use the same friction coefficient of 1.1 as in the fixed cell.
- The control box, frame, battery and brackets, for which there is no official CAD, are approximate models. Their mass and inertia are assumed as well. [MODELS.md](MODELS.md) lists which is which.
- The last part of the insertion is done by the lead arm alone (for the reason above).
- When docked, the gap between the chassis and the box stands on both sides is 45 mm. If the robot is pushed more than 30 mm sideways, it can touch a stand and stop.
- The depth pictures on the screen have none of the noise, holes or reflection errors of a real sensor. Perception was tested separately with noise modelled on the D435 specification (standard deviation 2.7 mm at 0.6 m, 3% empty pixels, smeared edges), but not with real pictures. How much of the real depth would be missing on the shiny plates and the blue boxes is not known. The offset between the colour and depth lenses is not modelled, and the IMU of the D435i is missing.
- There is no SLAM and no driving around obstacles. The cameras only find plates and empty slots in the given rack and boxes. If the robot touches something unexpected while driving, it stops instead of avoiding it.
- Protective stops of the robot, bending of the frame and the control box, and cable motion are not simulated. The dividers in the boxes do not bend.
- The wheels are computed as spheres that touch the floor at one point. Tyre deformation and slip differ from reality.
- After a stop or a failure the mission cannot be continued and starts from the beginning after Reset.
- **A path that passes in the simulation is not proven safe on the real robot.** There is no function for connecting to real hardware.
- Tested in Chromium only. Safari, Firefox and real phones were not checked, and the phone screen is the result of device emulation.
