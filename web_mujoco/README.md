# UR10 web simulator

A dual-arm robot made of two UR10 CB3, each with an OnRobot RG2, and a table built from aluminium profiles, operated in the browser. The physics is computed with `mj_step` of the official MuJoCo WebAssembly bindings, and the view is drawn with Three.js (WebGL2). It runs from static files only, so no Python server, ROS 2, Docker or SSH is needed. **There is no function for connecting to a real robot.**

**Run it now: https://perman0519.github.io/ur10_example/** (a PC or phone browser with WebGL2 support, about 5 MB to download on the first visit)

There are two pages, and the buttons at the top left of the screen switch between them.

| Page | Content |
|---|---|
| Fixed cell (`index.html`) | Two UR10 and a table, described in this document. You operate it yourself. |
| Mobile robot (`mobile.html`) | A robot made of a MiR250 with two UR7e on top drives by itself and sorts discs and rings into two boxes. Described in [MOBILE.md](MOBILE.md). |

![The mobile dual-arm robot carrying a ring to a box](docs/mobile.jpg)

The pictures below show the fixed cell.

![Inserting a ring into a free slot of a crate](docs/ring.jpg)

| Small objects | Joint | IK (blocked target) | Phone | Phone with the panel folded |
|---|---|---|---|---|
| ![Small objects](docs/pick.jpg) | ![Joint](docs/joint.jpg) | ![IK](docs/ik-blocked.jpg) | ![Phone](docs/phone.jpg) | ![Phone with the panel folded](docs/phone-closed.jpg) |

## Tutorial on the first visit

A 4-step tutorial opens on the first visit. It is not only text to read: you operate the simulator yourself, and the next step opens once the result has been checked.

![The tutorial step for choosing the red cube](docs/tour.jpg)

| Step | What you do | Counts as done when |
|---|---|---|
| 1 Welcome | Choose Korean or English, then start or skip. | The start button is pressed |
| 2 Move the camera | Rotate, zoom and move the 3D view. The instructions match the input used last (mouse or fingers). | The camera has really changed: direction by 9°, distance by about 12%, centre by 2% of the distance. Changes made with the viewpoint buttons do not count |
| 3 Move an object | Choose the red cube and the green tray in the 3D view or the panel, and watch the robot move it. | `Session.deliveries` increases (only when the object is really in the tray). The next step then follows automatically |
| 4 Finish | A short introduction to rings, discs and Reset. | The finish button is pressed |

- Every step has `Back`, `Skip step` and `Exit`. The `?` button at the top right of the screen opens the tutorial again.
- After it is finished or skipped, this is recorded as `ur10-tour-v1` in the `localStorage` of the browser and the tutorial no longer opens by itself. It is stored separately from the language setting (`ur10-language`). To show it to everyone again after a large change, raise the version in the key in `src/tour/visits.ts`.
- If it is opened again after something has been operated, the scene is set aside and you practise on the initial layout. At the end the objects, robot, running motion, mode and camera all return to how they were. If it was opened from the initial state, the result of the move stays.
- In the dimmed area the panel cannot be pressed, but the 3D view, Pause, Stop and the panel handle always work. The shortcuts work as usual.
- When the next step cannot be reached (paused, another tab, hidden cube, failed grasp, folded panel), the tutorial says what to press.

The tutorial display is made without a library. Driver.js 1.14.0 (MIT) was considered, but it can only highlight DOM elements, so it cannot follow a cube moving in the 3D view, and it blocks pointer input on the whole screen while active. The tutorial adds about 10 KB with gzip.

## Running

Node.js 22.12 or newer is required.

```bash
cd web_mujoco
npm ci
npm run dev        # http://127.0.0.1:5173
npm run build      # creates the static site in dist/
npm run preview    # check the build result
npm test           # unit tests and comparison with native C++ (Node)
npx playwright install chromium   # once, the first time
npm run test:e2e   # serves the build under /ur10_example/ and tests it in the browser
SITE_URL=https://perman0519.github.io/ur10_example/ npm run test:e2e   # tests the deployed site
SOFTWARE_GL=1 CI=1 npm run test:e2e   # tests with the same software rendering as the CI without a GPU
```

The browser tests use two screens: desktop (1360×820) and iPhone 15 in portrait (393×659). The tutorial tests have been switched off since 2026-12-23. To switch them back on, uncomment `tests/e2e/tour.spec.ts` and change `describe.skip` to `describe` in `tests/unit/tour.test.ts`.

```bash
sed -i.bak -E 's|^// ?||' tests/e2e/tour.spec.ts && rm tests/e2e/tour.spec.ts.bak
```

`npm run dev`, `build` and `test` first run `scripts/pack-assets.mjs`. This script packs the MJCF, the collision meshes and the display meshes from `../models` into one file, `generated/models.bin` (gzip, 1.5 MB). The crates, rack, support, rings and discs are created at this point by `scripts/parts.mjs` from the dimensions in `mjcf/parts.json`. The browser unpacks this file and writes only the collision meshes to the virtual file system of the WASM.

### Faster loading and drawing

- **Display meshes do not go through MuJoCo.** Reading meshes that the physics does not use with MuJoCo in the browser takes up most of the time for preparing the physics model. `scripts/display.mjs` therefore converts positions and normals to 16-bit integers at build time and bakes them into `display.bin`, and `src/view/display.ts` unpacks them directly into Three.js meshes.
- **Large files are fetched first.** `vite.config.ts` adds a `preload` for the WASM and `models.bin` to `index.html`, so they download while the JavaScript is being read.
- **The progress bar uses the file sizes noted at build time.** GitHub Pages sends compressed files, so the `Content-Length` of the response does not tell the progress.
- **The fur of the teddy bears gets fewer layers the smaller they are on the screen** (18 → 12 → 9 layers). The hairs are drawn a little thicker to make up for it, but from far away the fur colour looks slightly darker.

| Item (M1 Pro, local server, middle value of three runs) | Before | After |
|---|---|---|
| Download on the first visit | 7.9 MB | 5.0 MB |
| Time until it can be operated, no throttling | 1.10 s | 0.54 s |
| Time until it can be operated, limited to 20 Mbps and 1/4 CPU | 7.4 s | 4.0 s |
| Time to draw one frame of the first view, 1440×900 at 2× pixel density | 7.5 ms | 6.3 ms |

## Modes

| Mode | What it does |
|---|---|
| Pick & Place | Choose an object and its destination in the 3D view or the panel, and the robot runs approach → descend → grasp → lift → transfer → release → return. Both arms insert rings and discs into crates, and a disc lying flat on the support is stood up first. The lead arm moves the small objects. |
| Joint | Sets the 6 joints of the lead arm and the RG2 opening with sliders or numbers. The joints are previewed as a ghost and move only after you press **Execute**. The RG2 opening is applied at once. |
| IK | Drag the 3D handle of the lead arm or enter XYZ/RPY. A target that is out of reach, exceeds a joint limit or collides is refused, and the reason is shown. |

- **Pause** freezes the physics at that moment, and **Stop** slows down to a halt on the checked path within 0.25 s. **Reset** returns to the initial state at once.
- Manual control is locked while a demo is running.
- As in the existing C++ programs, the TCP is at the **closed fingertips** (231.2 mm from the flange). When the gripper opens, the fingertips move up by as much as 55 mm.
- The coordinates on the screen are relative to the table. They are converted to the base frame of the lead arm only when passed to the analytic IK. Rotation is `Rz(Yaw)·Ry(Pitch)·Rx(Roll)`.

### Shortcuts

Each button shows its key (hidden on touch screens and in narrow windows). The keys also work with the Korean input method on, and while typing in a number field only `Esc` works.

| Key | Action | Key | Action |
|---|---|---|---|
| `Space` | Pause / Resume | `1` `2` `3` | Pick & Place / Joint / IK |
| `Esc` | Stop | `Q` `W` `E` | Red cube / Yellow cylinder / Purple block |
| `Enter` | Execute (Joint, IK) | `B` `N` | Brown teddy / White teddy |
| `H` | Home | `A` `S` | Green tray / Blue tray |
| `0` | Reset | `O` `P` | Ring / Disc (the next one left on the rack) |
| `G` `T` | Move handle / Rotate handle (IK) | `I` | Flat disc |
| `L` | Korean / English | `D` `F` | Crate 1 / 2 |
| `R` | Reset view | `Z` `X` `C` | Top / Front / Side |

While you move between buttons with `Tab`, `Space` and `Enter` press the selected button.

Front looks at the robot from the side where the objects and trays are (-X), and Side looks from -Y, turned 90° from there. Top looks down from above in the same direction as Front.

The first view shows both arms, the rack and the crates together. In the Joint and IK modes the helper arm waits above the rack. A dual-arm transfer can be paused and resumed where it was. After a stop or a failed grasp, bring both arms and the objects back with **Reset**.

### Adding and arranging objects

- **Add an object** at the bottom of the Pick & Place panel brings out up to 2 more of each kind: cubes, cylinders, blocks and teddy bears. If there is no free spot on the table, a message says so.
- Small objects and teddy bears can be dragged in the 3D view. They do not go where they would overlap another object, a tray wall or the robot, nor off the table. An object that has fallen over stands up again when dragged.
- **Remove selected** takes the chosen object away. Reset restores the initial layout.
- If an object is put where the arm cannot reach it or would hit something, the move is not carried out when requested, and the reason is shown.
- The spare objects are in the model from the start and stand outside the view (the bodies with `gravcomp="1"` in `mjcf/cell.xml`).

The page draws at most 60 frames per second, even on a monitor with a higher refresh rate.

### Language and phones

- The page starts in Korean if the browser language is Korean, and otherwise in English. A change made on the first tutorial screen or with the button at the top of the page is remembered in that browser.
- On a phone, pushing the handle at the top of the panel or the row of tabs down folds the panel and enlarges the 3D view. The message and Pause, Stop, Home and Reset stay. Objects and trays can still be chosen in the 3D view while the panel is folded. On a small screen, FPS and speed are not shown.

### Teddy bears

![The brown and the white teddy standing side by side, and the brown teddy lifted by a gripper holding its cheeks](docs/bear.jpg)

Two plush bears with Santa hats and scarves stand side by side. Each one is 150 mm tall from the feet to the tip of the hat, 69 mm wide and weighs 50 g. Like the other small objects, they go into the green and blue trays.

- Two fingers hold the head. When the bears stand together there is no gap for a finger between them, so the gripper holds the **front and back of the head**. When the sides are free, it holds **both cheeks**. Either way the bear next to it is not touched. When it is put down, it is turned so that the face looks close to its original direction.
- The palm of the gripper is about 86 mm above the fingertips, so the bear is held at a height where the hat does not touch the palm.
- The fur and the knitting are made in code, without model files or photos. The fur is drawn as up to 18 thin shells over the body, with the places between the hairs left out (`src/view/fabric.ts`). From far away the fine patterns are blurred so that the screen does not flicker.
- **The softness of the stuffing is not part of the physics.** In the physics, the gripper holds a hard core smaller than the visible shape (the head core is 46 mm wide and 36 mm deep). The way the stuffing and fur between them are squeezed is only drawn on the screen, following the position of the finger pads. The fur of two bears standing together also overlaps only on the screen, and they do not push each other.
- A bear that has fallen over or is upside down is held from above by the head or body, at a right angle to the long axis of the body. It is also put into the tray lying down. To stand it up again, drag it in the 3D view.
- Run the ring tests again after changing the starting place (`mjcf/cell.xml`). When the bears were put closer to the robot base, the arm took a different pose to avoid them and dropped the rings and discs.

### Inserting rings and discs into crates

Seen from the front of the robot, a second profile table of the same kind stands on the left with two crates on it. The rack on the right holds five upright rings and two discs without a hole, and one more disc lies flat on a low support on the table.

| | Outer diameter | Inner diameter | Thickness | Weight |
|---|---|---|---|---|
| Ring | 360 mm | 280 mm | 12 mm | 1 kg |
| Disc | 310 mm | None | 12 mm | 3.5 kg |

From the rack to a crate, the robot takes one plate at a time.

1. The lead gripper takes the plate at the top centre, and the helper gripper takes it 20° further along the rim. Both RG2 close at the same time, and the lift starts only after both pairs of pads have touched the same object for 50 ms.
2. The plate is lifted upright and moved above the crate. Once its lower edge has cleared the neighbouring plates, it starts to move sideways while still rising. On the way down it finishes lining up with the slot before it reaches the rim of the crate. The fingertip targets of both arms are computed from the same path of the plate centre. The Contact field on the screen shows **Both holding**.
3. When the lower edge is about 165 mm above the slot bottom, the alignment and the grasp are checked and the helper gripper opens. The lead arm keeps moving down slowly without stopping, and the helper arm pulls out upwards and returns straight to its starting pose.
4. The lead gripper goes down to the semicircular notch in the dividers. It releases a ring about 2 mm and a disc about 45 mm above the bottom, and then returns.

The load is carried by the friction between the pads and the object. If a required contact is lost for 10 ms or more during the transfer, or if the slot alignment fails before the release, both arms stop following the path. The object keeps obeying physics, so one that slips out of the hands can fall.

#### A disc lying flat

The top of the support is 170 × 200 mm, smaller than the disc (diameter 310 mm), so a finger fits under the edge.

1. The lead arm comes down at an angle, moves 40 mm sideways and grips the edge from above and below.
2. It stands the disc up by 90° about the opposite edge of the support. The support carries part of the weight during the turn, so one hand is enough. Meanwhile the helper arm comes down above the place where the disc is going to stand.
3. When the disc is upright, the helper gripper closes, and both arms lift the disc after contact of both pairs of pads has been confirmed. The rest is the same as for a plate taken from the rack.

Gripping the same edge with both grippers while the disc lies flat is not used. The forearms and wrists hit the stand or each other, and no pose worked in the layouts that were tried. The place of the support was chosen to stay clear of both the gripper putting objects into the green tray and the stand post behind the lead arm. If the disc is more than 20 mm away from the centre of the support or tilted, it is not picked up.

Crate 1 has three free slots and crate 2 has four, and rings and discs can go into any of them. Slots with a white sleeve or a grey sponge are not used. The gripper fingers also take up the neighbouring slots, so only every other slot is free.

A disc is smaller than a ring, and when it stands on the slot bottom its top is 5 mm below the semicircular notch. The dividers block the fingers from following it down, so it is released just above the notch and drops the remaining 45 mm or so between the dividers (it reaches the bottom at about 0.7 m/s). For the same reason, **an inserted disc cannot be taken out again with this gripper**. An attempt is not carried out, and the reason is shown.

As in reality, the free slots **get narrower towards the inside.** The dividers are curved inwards more and more towards the bottom and towards the middle. With representative dimensions, the two ends of the opening are 26 mm wide and the middle of the bottom is 15.5 mm wide, while a ring is 12 mm thick. The mesh on the screen and the collision shape come from the same formula, and the collision shape approximates one divider with 7 tilted boxes. The width between the walls differs by 1 mm at most, and the collision shape of the notch is a staircase slightly higher than the visible curve.

The lead arm can take a ring out of a crate again and move it to the other one. The success message appears only when the ring or disc stands upright on the slot bottom.

**The dimensions of the crates, rings, discs, rack and support are not those of real parts but representative values chosen for the reach of this arm.** They can be changed in `mjcf/parts.json`.

### Grasping uses real contact

The objects are free rigid bodies with mass and inertia, and they are lifted only by friction with the rubber pads of the fingers. No code overwrites their position or welds them. During a transfer it is checked all the time that both pads touch the object. If it is lost, the robot stops and shows `Grasp failed`. The success message, too, appears only when the object is really in the tray. For this reason there is no separate kinematic demo mode.

## Structure

| Location | Role |
|---|---|
| `mjcf/cell.xml` | Scene for the web only: trays, small objects, contact settings |
| `mjcf/d435.xml`, `mjcf/d435/` | Shape and mounting position of the RealSense D435 wrist camera |
| `mjcf/parts.json`, `scripts/parts.mjs` | Dimensions and weights of the crates, rack, support, rings and discs, creation of their meshes and collision shapes |
| `scripts/pack-assets.mjs`, `scripts/display.mjs`, `src/view/display.ts` | Packing the models, baking and unpacking the display meshes |
| `src/sim/scene.ts` | Combines `ur10_cb3.xml`, `rg2.xml`, `profile_table.xml` (twice) and the generated parts with `mjSpec`. Creates the physics model and the planning model |
| `src/sim/simulation.ts` | `mj_step` with a fixed timestep of 2 ms, trajectory tracking, contact checks |
| `src/planning/` | Collision checks, numerical IK, interpolation, path planning |
| `src/robot/arm-ik.ts`, `wasm/` | WASM compiled from `mac/cpp/src/arm_ik.cpp` without changes |
| `src/tour/` | Tutorial: steps and completion conditions (`steps.ts`), progress and setting the scene aside (`tour.ts`), highlight and speech bubble (`overlay.ts`, `boxes.ts`), texts (`text.ts`), record of visits (`visits.ts`) |
| `src/view/bear.ts`, `fabric.ts`, `pinch.ts` | Shape of the teddy bears, fur and knitting materials, shape when squeezed by the fingers |
| `src/mobile/`, `mobile.html` | Mobile dual-arm page. See [MOBILE.md](MOBILE.md) |
| `src/view/`, `src/app/` | Three.js view, state management, panel, shortcuts, Korean and English texts (`text.ts`) |

The physics advances in `setInterval` with a fixed timestep by the amount of real time that has passed. The view only reads the body poses (`xpos`, `xmat`) in `requestAnimationFrame`.

### Differences from the existing scene

`ur10_control_scene.xml` is a scene for display with two robots placed over each other, and its actuator gains are 0, so it cannot be used for a physics simulation. The web scene mounts a robot on each side of the centre stand and adds the following.

- A position servo for each joint. The torque limits are 330/330/150/56/56/56 Nm, and the weight of the robot itself is compensated.
- One axis of the RG2 is driven with up to 3.3 Nm (about 35 N at the fingertips). The other five joints follow through the existing equality constraints.
- The rubber pads (4.6 mm on each side), which are missing from the mesh, are added as boxes for contact
- The wrist camera is shown with the D435 mesh instead of a box. The direction and position of the colour lens match the calibration in `wrist_camera.yaml` within 6 mm, and the collision checks use the same boxes as before (`camera_hull`, `camera_plug`). The strap and cable that hold it are missing, so it appears to float about 13 mm away from the gripper.
- The contact of the rubber pads is set to give a little (`solimp 0.8 0.95 0.001`), and the friction is set to creep less (`impratio 30`). When the pads were stiffer, they were pressed in by less than 0.01 mm, the contact broke off for moments, and a disc slipped 4 mm while being stood up. The friction coefficient and the grip force are unchanged.
- The collision clearance of 3 cm to the table applies only to the planning model. The margin of the physics model is 0.
- The collision shape of a ring is 16 boxes joined in a circle, and that of a disc is 8 boxes through the centre, each turned against the others. In the collision computation both are therefore regular 16-sided polygons, and the flat disc is laid so that a flat side is at the bottom when it stands up. Weight and inertia come from the formulas of the real shape, not from the collision shape. Rings and discs that stand still are left out of the computation by the MuJoCo sleep feature.

### Reuse of the C++ code

| C++ | Web | Reason |
|---|---|---|
| `arm_ik.cpp` | **Compiled to WASM without changes** (22 KB) | Uses only Eigen |
| IK, collision checks and interpolation of `controller.cpp` | Ported to TypeScript | The official `@mujoco/mujoco` does not export the `mj_*` C symbols and has its own memory, so separately compiled C++ cannot be linked to it |
| `pick_plan.cpp`, `into_box.cpp` | Vertical motion and the choice of candidate poses were ported. The speed profile, the search for a place in the tray, and the grasping and insertion of rings are newly written | Same as above |

`wasm/arm_ik.wasm` is in the repository, so the build works without Emscripten. After changing `arm_ik.cpp`, rebuild it with `npm run build:wasm` (checked with Emscripten 4.0.10). Without a rebuild the hash test fails.

### Playback path and collision checks

Playback and collision checks use the same cubic Hermite function in `src/planning/spline.ts`. Paths are made at intervals of 0.05 s. For both arms, the segments are divided by the joint that moves most among the 12 joints into parts of 2° or less, and collisions are checked at the same moments in time. When the straight path of a manual move is blocked, other joint orders and paths over the start and end points are checked as well.

### Motion that flows without stopping

Each segment uses a minimum-jerk (quintic) speed curve, and the next segment starts before the previous one ends (`src/planning/smooth.ts`). During the overlap the two displacements are added, which rounds the corners and keeps the speed from dropping to 0. The robot comes to a full stop only at the grasp and the release.

- For both arms, the overlap is applied to the path of the object centre rather than to the joints, so that the distance between the two hands is kept. The amount of overlap is set by the sideways motion still left when passing the neighbouring plates and the crate rim (4 mm along the thickness, 30 mm along the width).
- The vertical segments above the rack and the slots are slower where the wrist has to turn faster. Joint commands do not exceed 2.1 rad/s.
- One-arm motions and the moves in Joint and IK overlap by up to half of the shorter segment. If the rounded path collides, the path without overlap is checked instead.

## Test results of the dual-arm version (2026-12-23)

- 82 unit tests and 49 Chromium browser tests passed. The mobile screen was checked with device emulation.
- In a separate MuJoCo test, eight plates (the seven on the rack and the flat disc) were combined with the seven free slots of both crates, with a reset before each move, for a total of 56 moves. In every combination both arms kept their hold during the transfer and the plate went into the chosen slot. A test that fills the seven slots one after another without a reset also passed.
- In these 56 moves the object slipped at most 1.6 mm at the fingertips during the transfer, and one move took 15.4 s on average and 18.5 s at most. The flat disc takes 17.1–18.5 s and slipped 1.4 mm while being stood up. Before the motion was made to flow without stopping, inserting ring 1 into crate 1 took 26.2 s (15 stops), and now it takes 14.2 s (stopping only at the start, the grasp and the release).
- The flat disc was also inserted into a crate in all 6 cases where it had been moved 11–12 mm on the support forwards, backwards, sideways or diagonally.
- The transfer was stopped in all of these cases: helper gripper open from the start, helper gripper opening on the way, slot alignment off before the release, and the disc slipping out of the hand while being stood up.

## Test results of the earlier single-arm version (2026-12-22)

Environment: M1 Pro, macOS, Chromium 161, MuJoCo 4.0.1. 73 unit tests and 54 browser tests passed. The browser tests were run on a local build with a GPU. Since then, 6 tutorial tests that only repeated others at different window sizes were removed, which leaves 48. GitHub Actions runs the software rendering tests without a GPU for every PR. Safari, Firefox and real phones were not tested (the phone screen is the Pixel 7 emulation of Chromium).

### Comparison with native C++

The reference values are made by `reference/native_reference.cpp`, which calls the existing C++ code directly (`npm run reference`, without the room walls). The model for the comparison has one arm mounted on the original base, and the trays, rack and second table that exist only on the web are left out of the collision checks.

| Item | Samples | Largest difference |
|---|---|---|
| FK position / rotation | 60 poses | 5.0e-16 m / 7.8e-16 |
| Analytic IK (`armPoses`) | 60 targets, 378 solutions | 2.4e-14 rad |
| Numerical IK (`solve`) | 50 reached | 5.7e-15 rad |
| Numerical IK, out of reach | 10 | Both report failure |
| Path interpolation | 388 points | 4.4e-16 rad |
| Pose accepted/refused, and the reason | 400 poses (246 accepted) | 0 mismatches |

### Simulation

| Item | Result |
|---|---|
| Pick & Place (5 objects × 2 trays) | 10/10 succeeded, still in the tray and within 1 mm after 2 s |
| Putting four objects into one tray and moving one of them again | Succeeded |
| Moving two bears standing together into the same tray one by one (two orders × 2 trays) | 8/8 succeeded, the other bear did not move |
| Moving rings and discs after both bears were moved to a tray | Succeeded, the bears did not fall over |
| (5 rings + 2 discs) × 2 crates | 14/14 succeeded, still within 0.1 mm after 2 s |
| Filling all seven free slots with five rings and two discs, moving an inserted ring to the other crate | Succeeded |
| Robot touching a crate, the rack or another plate while carrying and lowering | None |
| Lifting a disc with a lower pad friction coefficient (once each) | Succeeded at 0.53 and above, dropped at 0.5 (default 1.1) |
| Slot position of a ring assumed wrongly along the thickness (0–8 and 10 mm to one side, once each) | Up to 5 mm the ring slides in along the wall. At 6 and 7 mm it slips in the hand and is forced in (at 7 mm the joints are pushed 7° off). 8 and 10 mm are reported as failures |
| Slot position of a disc assumed wrongly in the same way | It goes in up to 6 mm, but from 4 mm the hand loses it for a moment. Reported as a failure from 7 mm |
| Slip during the transfer | Small objects 0.8 mm or less, teddy bears 1.8 mm or less, rings 0.4 mm or less, discs 0.6 mm or less |
| Error of the final position (horizontal) | 0.5 mm or less, teddy bears 1.2 mm or less |
| Trajectory tracking error | About 0.1°, about 0.2° while holding a disc |
| Control test without pad friction | The loss was detected and reported as a failure |
| Reaching the IK target (simulated TCP) | Within 0.5 mm |
| Screen | 60 FPS, 1.00× real-time speed (about 5 FPS with software rendering without a GPU) |

### Tutorial

| Item | Result |
|---|---|
| From start to end with real input at 1920×1080, 1440×900 (mouse), 768×1024, 390×844 (touch) | 4/4 completed |
| Speech bubble leaving the screen or covering the highlighted place (the four sizes above and 1360×820, 375×667, 360×640, 844×390, both languages) | None |
| Event listeners and DOM nodes left after opening and closing 6 times | No increase |
| FPS / speed with the tutorial open and closed | 60 FPS / 1.00× in both cases |

## GitHub Pages

The simulator is deployed at https://perman0519.github.io/ur10_example/. Only static files are uploaded, and everything is computed in the visitor's browser. The Vite `base` is a relative path (`./`), so it also works unchanged in the subpath of a forked repository.

`.github/workflows/web-mujoco-pages.yml` tests and deploys automatically.

| When | What it does |
|---|---|
| A pull request is opened or gets a new push | Unit tests, build, browser tests (split into 4 jobs that run at the same time). No deployment |
| Merged into `main` | Only unit tests and the build, then the deployment. The browser tests already ran on the PR and are not repeated |
| Actions → web-mujoco-pages → Run workflow | On `main`, unit tests and build followed by the deployment. On other branches, tests only |

It runs only when `web_mujoco/` (except documents), `models/`, `mac/cpp/**/arm_ik.*` or the workflow file has changed. If the unit tests or the build fail on `main`, the site deployed before stays up. Code pushed directly to `main` without a PR is deployed without browser tests. The existing programs in `mac/`, `linux/` and `ros2_ws/` are not tested.

In a forked repository, first change Settings → Pages → Source to **GitHub Actions**.

## Known limits

- **Do not lift the 3.5 kg disc with a real RG2.** The friction grip payload of the RG2 is about 2 kg. The disc can be lifted in the simulation because the friction coefficient of the pads is set to 1.1, and at 0.5 it is dropped.
- The servos in the simulation compensate only the weight of the robot itself, not that of the held object. The arm sags about 3 mm when it lifts a disc, so a clearance of 10 mm was left to keep the fingers from touching the notch.
- The ring demo is a simulation that shows the sequence. It has none of the dimensions, sleeves or bending of the real parts, nor the elasticity of the dividers. The dividers and crates are rigid bodies that do not move, and their narrowing shape is fixed, so a ring does not push them apart. There is no protective stop of the robot either, so when it gets caught on a wall it pushes harder than in reality.
- **Standing an object up to put it into a narrow box**, as in `into_box.cpp`, is not included. The web demo grips from above and puts the object down in a low tray. That motion can be previewed with the existing `mujoco_control --into-box`.
- There is no camera perception, hand motion control or mirroring of a real robot. Use the existing programs in `mac/` and `linux/`.
- If you stop during a one-arm grasp, the fingertips may be too close to the object or the table and Home may be refused. Open the RG2 in Joint mode and press Home again, or press Reset.
- Cylinders and bears lying down and cubes and blocks turned over are picked up. Cubes and blocks leaning against another object and objects that fell off the table are not. If they are still on the table, drag them in the 3D view to stand them up, otherwise press Reset.
- The number of candidate detours is limited. A move may be refused even though a way exists.
- The room walls of `workspace.xml` are not included. **A path that passes on the web is not proven safe in the real workspace.**
- The table top uses the model value (z = -6.5 mm, level). The measured tilt is not included.
- Servo gains, friction and object masses are values chosen for the simulation and were not measured on real hardware.
- When the browser tab is hidden, the timers slow down and so does the simulation.
- Tested in Chromium only. Safari, Firefox and real phones were not checked. The phone screen is the result of device emulation in Chromium.
- The factory calibration of this robot contained in `ur10_cb3.xml` is also part of the build. These values are already in this public repository.

## Licences

The full texts are in `generated/licenses.txt` of the build and can be opened with "Open-source licenses" on the screen. The models of the mobile dual-arm page (MiR250, UR7e, CB5 controller) are listed separately in [MODELS.md](MODELS.md).

| Item | Licence |
|---|---|
| UR10 meshes (Universal_Robots_ROS2_Description) | BSD-3-Clause |
| RG2 meshes (tonydle/OnRobot_ROS2_Description) | MIT |
| RealSense D435 meshes (Intel, `realsense_d435i` of the [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/realsense_d435i)). Faces that cannot be seen from outside removed, simplified within an error of 0.08 mm | Apache-2.0 |
| MuJoCo, `@mujoco/mujoco` | Apache-2.0 |
| three.js | MIT |
| Eigen (contained in `arm_ik.wasm`) | MPL-2.0 |

The table meshes were made by `tools/make_profile_table.py` of this repository. The repository itself does not have a licence file yet. No code, design or assets were taken from [rebot-b601-pingpong](https://github.com/Welt-liu/rebot-b601-pingpong) (Apache-2.0), which served as a reference.
