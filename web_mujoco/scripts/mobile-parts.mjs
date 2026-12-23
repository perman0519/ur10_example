import { readFileSync } from 'node:fs';
import { Mesh } from './mesh.mjs';
import { bothBox, crateBody, crateMeshes, halves, partDefaults, partMaterials, partSizes, plateBody, plateMeshes, rackBody, row, storedOn } from './parts.mjs';

export const mobileSizes = JSON.parse(readFileSync(new URL('../mjcf/mobile.json', import.meta.url), 'utf8'));

const sides = [1, -1];
const radians = (degrees) => (degrees * Math.PI) / 180;
const seen = (mesh, material, place = '') => `<geom class="seen" type="mesh" mesh="${mesh}" material="${material}"${place}/>`;
const solid = ([centre, size, turn]) => `<geom class="solid" type="box" pos="${row(centre)}" size="${halves(size)}"${turn ? ` euler="${row(turn, 6)}"` : ''}/>`;
const boxInertia = (mass, [x, y, z], centre) =>
  `<inertial pos="${row(centre)}" mass="${mass}" diaginertia="${row([(mass * (y * y + z * z)) / 12, (mass * (x * x + z * z)) / 12, (mass * (x * x + y * y)) / 12], 6)}"/>`;

function enclosure({ length, width, height }) {
  const [front, side] = [length / 2, width / 2];
  const shell = new Mesh().chamferBox([0, 0, height / 2], [length, width, height], { side: 0.02, top: 0.006, bottom: 0.004 });
  const trim = new Mesh();
  const dark = new Mesh();
  const bolts = new Mesh();
  const lid = height + 0.0015;
  trim.chamferBox([0, 0, lid], [length - 0.03, width - 0.03, 0.003], { side: 0.014, top: 0.001 });
  for (const x of [-0.345, -0.115, 0.115, 0.345]) for (const y of sides) bolts.cylinder([x, y * (side - 0.03), lid], [x, y * (side - 0.03), lid + 0.004], 0.005, 12, 0.001);
  for (const y of sides) for (const x of sides) bolts.cylinder([x * (front - 0.035), y * 0.1, lid], [x * (front - 0.035), y * 0.1, lid + 0.004], 0.005, 12, 0.001);

  const face = (along, across) => (place) => ({ from: [0, 1, 2].map((axis) => along[axis] * place.out + across[axis] * place.at + (axis === 2 ? place.up : 0)), along, across: [0, 0, 1] });
  const faces = {
    front: [face([1, 0, 0], [0, 1, 0]), front], rear: [face([-1, 0, 0], [0, -1, 0]), front],
    left: [face([0, 1, 0], [-1, 0, 0]), side], right: [face([0, -1, 0], [1, 0, 0]), side],
  };
  const on = (name, at, up, build) => {
    const [place, out] = faces[name];
    build(place({ at, up, out }));
  };
  const vent = (name, at, wide, tall) => on(name, at, height * 0.5, (place) => {
    dark.add(new Mesh().box([0, 0, 0.0004], [tall, wide, 0.0016]), place);
    const count = Math.round(tall / 0.0125);
    const slats = new Mesh();
    for (let index = 0; index < count; ++index) {
      const x = -tall / 2 + (tall * (index + 0.5)) / count;
      slats.loft([[[x - 0.0045, -wide / 2, 0], [x + 0.0045, -wide / 2, 0], [x + 0.0045, wide / 2, 0], [x - 0.0045, wide / 2, 0]],
        [[x - 0.0045, -wide / 2 + 0.003, 0.0045], [x - 0.002, -wide / 2 + 0.003, 0.0045], [x - 0.002, wide / 2 - 0.003, 0.0045], [x - 0.0045, wide / 2 - 0.003, 0.0045]]]);
    }
    for (const end of sides) slats.box([0, end * (wide / 2 + 0.003), 0.002], [tall + 0.012, 0.006, 0.004]).box([end * (tall / 2 + 0.003), 0, 0.002], [0.006, wide, 0.004]);
    shell.add(slats, place);
  });
  vent('front', -0.18, 0.1, 0.105);
  vent('front', 0.195, 0.085, 0.105);
  vent('rear', -0.15, 0.15, 0.105);
  vent('rear', 0.15, 0.15, 0.105);
  for (const name of ['left', 'right']) for (const at of [-0.23, 0.23]) vent(name, at, 0.17, 0.105);

  const door = (name, at, wide, tall) => on(name, at, height * 0.49, (place) => {
    dark.add(new Mesh().box([0, 0, 0], [tall + 0.006, wide + 0.006, 0.0014]), place);
    shell.add(new Mesh().chamferBox([0, 0, 0.0025], [tall, wide, 0.005], { side: 0.006, top: 0.0012 }), place);
    dark.add(new Mesh().chamferBox([0, wide / 2 - 0.02, 0.0058], [0.05, 0.016, 0.003], { side: 0.004 }), place);
    bolts.add(new Mesh().chamferBox([0, wide / 2 - 0.02, 0.0085], [0.034, 0.008, 0.005], { side: 0.003, top: 0.001 }), place);
    for (const end of sides) bolts.add(new Mesh().chamferBox([end * tall * 0.33, -wide / 2, 0.0055], [0.022, 0.018, 0.006], { side: 0.002, top: 0.0015 }), place);
  });
  door('front', 0.06, 0.155, 0.16);
  door('left', 0, 0.2, 0.16);
  door('right', 0, 0.2, 0.16);

  const [guard, stop, lamp] = [new Mesh(), new Mesh(), new Mesh()];
  for (const [name, at] of [['front', -0.075], ['rear', 0]]) {
    on(name, at, height * 0.66, (place) => {
      guard.add(new Mesh().revolve([[0, 0], [0.021, 0], [0.021, 0.006], [0.0195, 0.008], [0, 0.008]], 36), place);
      stop.add(new Mesh().revolve([[0, 0.008], [0.009, 0.008], [0.009, 0.018], [0.0165, 0.02], [0.0165, 0.027], [0.013, 0.031], [0, 0.032]], 36), place);
    });
    on(name, at, height * 0.3, (place) => {
      bolts.add(new Mesh().revolve([[0, 0], [0.0135, 0], [0.0135, 0.004], [0.012, 0.0055], [0, 0.0055]], 32), place);
      lamp.add(new Mesh().revolve([[0, 0.0055], [0.0095, 0.0055], [0.0088, 0.0085], [0, 0.0098]], 32), place);
    });
  }
  return { enclosure_shell: shell, enclosure_lid: trim, enclosure_dark: dark, enclosure_metal: bolts, stop_guard: guard, stop_button: stop, status_lamp: lamp };
}

function frame({ mount, tilt, half }, { bottom, height }, mast) {
  const floor = bottom + height + 0.003;
  const top = mount - floor;
  const angle = radians(tilt);
  const out = (side, reach, rise = 0) => [0, side * (half + reach * Math.cos(angle) - rise * Math.sin(angle)), top + reach * Math.sin(angle) + rise * Math.cos(angle)];
  const steel = new Mesh();
  const plate = new Mesh();
  const bolts = new Mesh();
  const hose = new Mesh();
  const rect = (x, y, z, c) => [[x, -y + c], [x, y - c], [x - c, y], [-x + c, y], [-x, y - c], [-x, -y + c], [-x + c, -y], [x - c, -y]].map(([a, b]) => [a, b, z]);
  steel.chamferBox([0, 0, 0.007], [0.29, 0.27, 0.014], { side: 0.02, top: 0.002 });
  const head = 0.085;
  steel.loft([rect(0.088, 0.078, 0.014, 0.012), rect(0.066, 0.058, top - head, 0.01)]);
  steel.loft([rect(0.066, 0.058, top - head, 0.01), rect(0.068, half - 0.014, top - head + 0.016, 0.01), rect(0.068, half - 0.014, top + head - 0.01, 0.01), rect(0.06, half - 0.022, top + head, 0.01)]);
  for (const x of sides) for (const y of sides) {
    const outer = x * 0.128;
    const inner = x * 0.06;
    const at = y * 0.05;
    const web = (offset) => [[inner, at + offset, 0.014], [outer, at + offset, 0.014], [outer, at + offset, 0.026], [inner, at + offset, top * 0.62]];
    const ring = (offset) => (x > 0 ? web(offset) : [...web(offset)].reverse());
    steel.loft([ring(0.005), ring(-0.005)]);
  }
  for (const y of sides) for (const x of sides) {
    const at = x * 0.05;
    const web = (offset) => [[at + offset, y * 0.054, 0.014], [at + offset, y * 0.12, 0.014], [at + offset, y * 0.12, 0.026], [at + offset, y * 0.054, top * 0.5]];
    const ring = (offset) => (y > 0 ? web(offset) : [...web(offset)].reverse());
    steel.loft([ring(-0.005), ring(0.005)]);
  }
  for (const x of [-0.125, 0, 0.125]) for (const y of [-0.115, 0.115]) bolts.cylinder([x, y, 0.014], [x, y, 0.024], 0.011, 6, 0.0015);
  for (const x of [-0.125, 0.125]) bolts.cylinder([x, 0, 0.014], [x, 0, 0.024], 0.011, 6, 0.0015);
  for (const side of sides) {
    const normal = [0, side * Math.cos(angle), Math.sin(angle)];
    plate.add(new Mesh().chamferBox([0, 0, -0.007], [0.176, 0.176, 0.014], { side: 0.018, top: 0.0015, bottom: 0.0015 }), { from: out(side, 0), along: normal });
    for (const x of sides) for (const rise of sides) {
      const at = out(side, -0.001, rise * 0.071);
      bolts.cylinder([x * 0.071, at[1], at[2]], [x * 0.071, at[1] + normal[1] * 0.009, at[2] + normal[2] * 0.009], 0.0085, 6, 0.001);
    }
    const flange = out(side, 0.028, -0.06);
    for (const [x, reach] of [[-0.052, 0.0], [-0.078, 0.012]]) hose.tube([
      [x + 0.012, flange[1], flange[2] + 0.012], [x - 0.02, flange[1] + side * 0.012, flange[2] - 0.03], [x - 0.05 - reach, side * (0.115 + reach), (top - head) * 0.55],
      [x - 0.055 - reach, side * (0.105 + reach), 0.04], [x - 0.055 - reach, side * (0.105 + reach), 0.0],
    ], 0.0105, { ripple: 0.0014, pitch: 0.0075 });
    for (const x of [-0.107, -0.145]) bolts.cylinder([x, side * (x < -0.12 ? 0.117 : 0.105), 0.0], [x, side * (x < -0.12 ? 0.117 : 0.105), 0.018], 0.0165, 6, 0.002);
  }
  const post = mast.top - floor;
  steel.chamferBox([0, 0, top + head + 0.008], [0.075, 0.075, 0.016], { side: 0.008, top: 0.002 });
  plate.cylinder([0, 0, top + head + 0.016], [0, 0, post - 0.035], 0.019, 32, 0.001);
  steel.cylinder([0, 0, top + head + 0.016], [0, 0, top + head + 0.04], 0.027, 32, 0.002);
  steel.cylinder([0, 0, post - 0.05], [0, 0, post - 0.032], 0.0235, 32, 0.002);
  return { frame_steel: steel, frame_plate: plate, frame_bolts: bolts, frame_hose: hose };
}

function electronics({ battery, converter }) {
  const [case_, cap, fins] = [new Mesh(), new Mesh(), new Mesh()];
  const [x, y, z] = battery.size;
  case_.chamferBox([0, 0, z / 2], [x, y, z], { side: 0.012, top: 0.005 });
  for (const side of sides) cap.cylinder([x * 0.36, side * y * 0.3, z], [x * 0.36, side * y * 0.3, z + 0.012], 0.012, 20, 0.002);
  cap.chamferBox([-x * 0.12, 0, z + 0.001], [x * 0.5, y * 0.6, 0.002], { side: 0.006 });
  const [a, b, c] = converter.size;
  fins.box([0, 0, c * 0.3], [a, b, c * 0.6]);
  for (let index = 0; index < 12; ++index) fins.box([0, -b / 2 + (b * (index + 0.5)) / 12, c * 0.8], [a, 0.004, c * 0.4]);
  return { battery_case: case_, battery_cap: cap, converter: fins };
}

function camera() {
  const bracket = new Mesh();
  bracket.chamferBox([0, 0, -0.0125], [0.052, 0.032, 0.004], { side: 0.004 });
  bracket.cylinder([0, 0, -0.032], [0, 0, -0.0135], 0.0085, 24, 0.001);
  return bracket;
}

function wristBracket() {
  const bracket = new Mesh();
  bracket.chamferBox([-0.0395, -0.005, 0.0905], [0.013, 0.05, 0.03], { side: 0.002 });
  bracket.chamferBox([-0.049, -0.005, 0.0855], [0.026, 0.05, 0.004], { side: 0.002 });
  bracket.add(new Mesh().revolve([[0.0405, -0.0055], [0.0425, -0.0055], [0.0425, 0.0055], [0.0405, 0.0055]], 40), { from: [0, 0, 0.0905], along: [0, 0, 1] });
  return bracket;
}

function standLegs([length, width], height, profile = 0.04) {
  const [x, y] = [(length - profile) / 2, (width - profile) / 2];
  return sides.flatMap((a) => [
    ...sides.map((b) => [[a * x, b * y, -(height + 0.018) / 2], [profile, profile, height - 0.018]]),
    [[a * x, 0, -0.038], [profile, width - 2 * profile, profile]], [[0, a * y, -0.038], [length - 2 * profile, profile, profile]],
  ]);
}

const standFeet = ([length, width], height) => sides.flatMap((a) => sides.map((b) =>
  `<geom class="seen" type="cylinder" pos="${row([a * (length - 0.04) / 2, b * (width - 0.04) / 2, -height + 0.008])}" size="0.026 0.008" material="rubber"/>`));

const crateSize = [partSizes.crate.width + 0.03, partSizes.crate.length + 0.03];

function standBody([side, { position: [x, y, z] }]) {
  const top = [[0, 0, -0.009], [...crateSize, 0.018]];
  return `<body name="stand_${side}" pos="${row([x, y, z])}">
      ${[...bothBox('steel')(top), ...standLegs(crateSize, z).flatMap(bothBox('profile')), ...standFeet(crateSize, z)].join('\n      ')}
    </body>`;
}

function plateBodies(rack) {
  const [x, y, z] = rack.position;
  const standing = row([Math.SQRT1_2, Math.SQRT1_2, 0, 0], 7);
  const stored = storedOn(rack);
  const outsideIn = [...stored.filter(({ kind }) => kind === 'ring'), ...stored.filter(({ kind }) => kind === 'disc').reverse()];
  const used = { ring: 0, disc: 0 };
  return outsideIn.map(({ kind, offset }) => plateBody(kind, `${kind}_${++used[kind]}`, [x, y + offset, z + partSizes[kind].outer / 2], standing));
}

const head = `<compiler angle="radian" eulerseq="XYZ" autolimits="true" meshdir="assets"/>
  <default>
    ${partDefaults}
  </default>`;
const meshAssets = (meshes) => Object.keys(meshes).map((name) => `<mesh name="${name}" file="mobile/${name}.obj" inertia="shell"/>`).join('\n    ');
const materials = (list) => Object.entries(list).map(([name, [rgb, specular]]) => `<material name="${name}" rgba="${rgb} 1" specular="${specular}"/>`).join('\n    ');

const controllerParts = [['housing', 'fins'], ['dark', 'dark'], ['connector', 'connector'], ['yellow', 'yellow'], ['green', 'green']];

function rig(sizes, meshes) {
  const { enclosure: box, controller, battery, converter, frame: post, mast } = sizes;
  const lid = box.bottom + box.height + 0.003;
  const top = post.mount - lid;
  const tilt = radians(post.tilt);
  const mount = (side) => {
    const outward = (Math.PI / 2 - tilt) * -side;
    return `<site name="${side > 0 ? 'left' : 'right'}_mount" pos="${row([0, side * post.half, top])}" euler="${row([outward, 0, 0], 7)}" group="4"/>`;
  };
  const pitch = radians(mast.pitch);
  const parts = (names, material) => names.map((name) => seen(name, material));
  return `<mujoco model="rig">
  ${head}
  <asset>
    ${materials({
      shell: ['0.215 0.225 0.242', 0.35], lid: ['0.185 0.193 0.207', 0.35], dark: ['0.035 0.035 0.04', 0.1], metal: ['0.70 0.72 0.74', 0.65],
      guard: ['0.96 0.76 0.05', 0.3], stop: ['0.80 0.06 0.05', 0.4], lamp: ['0.10 0.85 0.42', 0.2], pedestal: ['0.275 0.285 0.300', 0.4], machined: ['0.66 0.68 0.70', 0.65],
      hose: ['0.045 0.045 0.05', 0.15], battery: ['0.10 0.11 0.13', 0.3], label: ['0.95 0.45 0.08', 0.2], connector: ['0.08 0.08 0.09', 0.2], yellow: ['0.95 0.78 0.10', 0.2], green: ['0.10 0.55 0.28', 0.2], fins: ['0.55 0.57 0.60', 0.6],
    })}
    ${meshAssets(meshes)}
    ${controllerParts.map(([name]) => `<mesh name="cb5_${name}" file="cb5/visual/${name}.obj" inertia="shell"/>`).join('\n    ')}
  </asset>
  <worldbody>
    <frame name="rig">
    <body name="enclosure" pos="${row([box.x, 0, box.bottom])}">
      ${[boxInertia(box.mass, [box.length, box.width, box.height], [0, 0, box.height / 2]),
        ...parts(['enclosure_shell'], 'shell'), ...parts(['enclosure_lid'], 'lid'), ...parts(['enclosure_dark'], 'dark'), ...parts(['enclosure_metal'], 'metal'),
        ...parts(['stop_guard'], 'guard'), ...parts(['stop_button'], 'stop'), ...parts(['status_lamp'], 'lamp'),
        solid([[0, 0, box.height / 2 + 0.0015], [box.length, box.width, box.height + 0.003]])].join('\n      ')}
    </body>
    ${controller.x.map((x, index) => `<body name="${index ? 'right' : 'left'}_controller" pos="${row([x, 0, box.bottom + 0.006])}" euler="0 0 1.5707963">
      ${[boxInertia(controller.mass, controller.size, [0, 0, controller.size[2] / 2]), ...controllerParts.map(([name, material]) => seen(`cb5_${name}`, material))].join('\n      ')}
    </body>`).join('\n    ')}
    <body name="battery" pos="${row([battery.x, battery.y, box.bottom + 0.006])}">
      ${[boxInertia(battery.mass, battery.size, [0, 0, battery.size[2] / 2]), ...parts(['battery_case'], 'battery'), ...parts(['battery_cap'], 'label')].join('\n      ')}
    </body>
    <body name="converter" pos="${row([converter.x, converter.y, box.bottom + 0.006])}">
      ${[boxInertia(converter.mass, converter.size, [0, 0, converter.size[2] / 2]), ...parts(['converter'], 'fins')].join('\n      ')}
    </body>
    <body name="frame" pos="${row([post.x, 0, lid])}">
      ${[boxInertia(post.mass, [0.16, 0.14, top + 0.08], [0, 0, top * 0.55]),
        ...parts(['frame_steel'], 'pedestal'), ...parts(['frame_plate'], 'machined'), ...parts(['frame_bolts'], 'metal'), ...parts(['frame_hose'], 'hose'),
        solid([[0, 0, 0.007], [0.29, 0.27, 0.014]]), solid([[0, 0, (top - 0.085) / 2], [0.17, 0.15, top - 0.085]]), solid([[0, 0, top], [0.176, 2 * post.half - 0.004, 0.176]]),
        `<geom class="solid" type="cylinder" pos="${row([0, 0, (mast.top - lid + top + 0.085) / 2])}" size="0.027 ${((mast.top - lid - top - 0.085) / 2).toFixed(5)}"/>`,
        mount(1), mount(-1)].join('\n      ')}
    </body>
    <body name="head_camera" pos="${row([post.x + 0.012, 0, mast.top])}" euler="${row([0, Math.PI / 2 + pitch, 0], 7)}">
      ${[boxInertia(mast.mass, [0.09, 0.03, 0.03], [0, 0, 0]), seen('camera_bracket', 'pedestal', ` pos="0.0135 0 -0.012" euler="0 ${(-Math.PI / 2 - pitch).toFixed(6)} 0"`), solid([[0, 0, -0.012], [0.03, 0.094, 0.028]])].join('\n      ')}
    </body>
    </frame>
  </worldbody>
</mujoco>
`;
}

const wrist = `<mujoco model="wrist">
  <compiler angle="radian" meshdir="assets/mobile"/>
  <asset><material name="bracket" rgba="0.16 0.165 0.18 1" specular="0.4"/><mesh name="wrist_bracket" file="wrist_bracket.obj" inertia="shell"/></asset>
  <worldbody><geom type="mesh" mesh="wrist_bracket" material="bracket" contype="0" conaffinity="0" group="2" mass="0"/></worldbody>
</mujoco>
`;

function factory(sizes, meshes) {
  const rack = { ...partSizes.rack, ...sizes.rack, floor: -sizes.rack.position[2] };
  const boxes = Object.entries(sizes.boxes);
  return `<mujoco model="factory">
  ${head}
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="30" iterations="50">
    <flag sleep="enable"/>
  </option>
  <asset>
    ${partMaterials}
    ${materials({ profile: ['0.70 0.72 0.75', 0.65], rubber: ['0.05 0.05 0.055', 0.1] })}
    ${meshAssets(meshes)}
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="1" friction="0.9 0.01 0.001"/>
    ${[rackBody(rack, Math.PI / 2), ...boxes.map(standBody), ...boxes.map(([side, box]) => crateBody([`box_${side}`, box])), ...plateBodies(rack)].join('\n    ')}
  </worldbody>
</mujoco>
`;
}

export function mobileParts(sizes = mobileSizes) {
  const rigMeshes = { ...enclosure(sizes.enclosure), ...frame(sizes.frame, sizes.enclosure, sizes.mast), ...electronics(sizes), camera_bracket: camera() };
  const factoryMeshes = { ...crateMeshes, ...plateMeshes };
  return [
    [Buffer.from(rig(sizes, rigMeshes)), 'rig.xml'],
    [Buffer.from(factory(sizes, factoryMeshes)), 'factory.xml'],
    [Buffer.from(wrist), 'wrist.xml'],
    ...Object.entries({ ...rigMeshes, ...factoryMeshes, wrist_bracket: wristBracket() }).map(([name, mesh]) => [Buffer.from(mesh.text()), `assets/mobile/${name}.obj`]),
  ];
}
