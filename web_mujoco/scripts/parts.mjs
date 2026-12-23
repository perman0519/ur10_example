import { readFileSync } from 'node:fs';
import { Mesh } from './mesh.mjs';

export const partSizes = JSON.parse(readFileSync(new URL('../mjcf/parts.json', import.meta.url), 'utf8'));
const { ring, disc, edge, crate, notch, rim, slot: gap, foam, crates, rack, pedestal } = partSizes;

const inside = crate.length / 2 - crate.wall;
const pitch = (crate.width - 2 * crate.wall) / crate.slots;
const slotCentre = (slot) => -crate.width / 2 + crate.wall + pitch * (slot + 0.5);
const span = (from, to, steps) => Array.from({ length: steps + 1 }, (_, index) => from + ((to - from) * index) / steps);
const smooth = (x) => { const t = Math.min(1, Math.max(0, x)); return t * t * (3 - 2 * t); };
const dividerHeight = (x) => crate.dividerTop - Math.sqrt(Math.max(0, notch.radius ** 2 - x ** 2));
const mix = (from, to, part) => from + (to - from) * part;
const slotWidth = (x, z) => {
  const middle = smooth(1 - Math.abs(x) / inside);
  const height = (z - crate.wall) / (crate.dividerTop - crate.wall);
  return mix(mix(gap.floor.ends, gap.floor.middle, middle), mix(gap.mouth.ends, gap.mouth.middle, middle), height);
};
const dividerSide = (index) => (index % 2 ? -1 : 1);
const dividerAt = (index, x, z) => {
  const side = dividerSide(index);
  return slotCentre(side < 0 ? index : index - 1) + (side * (slotWidth(x, z) + crate.divider)) / 2;
};

function shell() {
  const { length, width, height, wall } = crate;
  const mesh = new Mesh().box([0, 0, wall / 2], [length, width, wall]);
  for (const side of [1, -1]) {
    mesh.box([0, (side * (width - wall)) / 2, height / 2], [length, wall, height]);
    mesh.box([(side * (length - wall)) / 2, 0, height / 2], [wall, width - 2 * wall, height]);
  }
  return mesh;
}

function dividers() {
  const mesh = new Mesh();
  const arc = span(-Math.PI / 2, Math.PI / 2, 48).map((angle) => notch.radius * Math.sin(angle));
  const xs = [...span(-inside, -notch.radius, 8), ...arc.slice(1, -1), ...span(notch.radius, inside, 8)];
  for (let index = 1; index < crate.slots; ++index)
    mesh.bent({ xs, bottom: crate.wall, top: dividerHeight, centre: (x, z) => dividerAt(index, x, z), thickness: crate.divider });
  return mesh;
}

function frame() {
  const { length, width, height } = crate;
  const { reach, corner, cornerHeight, above } = rim;
  const mesh = new Mesh();
  const top = height + above;
  const [outerX, outerY] = [length + 2 * reach, width + 2 * reach];
  const thickness = reach + crate.wall + 0.0005;
  for (const side of [1, -1]) {
    mesh.box([0, side * (outerY - thickness) / 2, top - rim.height / 2], [outerX, thickness, rim.height]);
    mesh.box([side * (outerX - thickness) / 2, 0, top - rim.height / 2], [thickness, outerY - 2 * thickness, rim.height]);
    for (const end of [1, -1]) {
      mesh.box([side * (outerX / 2 - corner / 2 + 0.001), end * (width / 2 + reach / 2 + 0.001), top - cornerHeight / 2 + 0.001], [corner, reach, cornerHeight]);
      mesh.box([side * (length / 2 + reach / 2 + 0.001), end * (outerY / 2 - corner / 2 + 0.001), top - cornerHeight / 2 + 0.001], [reach, corner, cornerHeight]);
    }
    mesh.box([0, side * (width / 2 + 0.003), height - 0.07], [0.1, 0.006, 0.036]);
    mesh.box([0, side * (width / 2 + 0.008), height - 0.062], [0.066, 0.006, 0.01]);
  }
  return mesh;
}

const spacerBoxes = () => span(0, crate.slots - 1, (crate.slots - 1) / 2).map((slot) => {
  const outside = (index) => dividerAt(index, inside, crate.dividerTop) - (dividerSide(index) * -crate.divider) / 2;
  const low = slot === 0 ? -crate.width / 2 + crate.wall : outside(slot);
  const high = slot === crate.slots - 1 ? crate.width / 2 - crate.wall : outside(slot + 1);
  return [[0, (low + high) / 2, crate.wall + foam.spacer / 2], [2 * inside, high - low - 0.001, foam.spacer]];
});
const sleeveBox = (slot) => [[0, slotCentre(slot), 0.185], [2 * inside - 0.006, foam.sleeve, 0.36]];

function sleeves(slots) {
  const mesh = new Mesh();
  const half = inside - 0.003;
  slots.forEach((slot, order) => {
    const y = slotCentre(slot);
    const top = (x) => 0.366 + 0.012 * Math.sin(9 * x + 2.1 * order + slot) + 0.005 * Math.sin(31 * x + slot) - 0.03 * smooth((Math.abs(x) - 0.13) / 0.06);
    mesh.sheet({ xs: span(-half, half, 48), bottom: crate.wall + 0.001, top, side: [y - foam.sleeve / 2, y + foam.sleeve / 2] });
  });
  return mesh;
}

function plate({ outer, inner, thickness }) {
  const { chamfer: c, segments } = edge;
  const [ro, ri, h] = [outer / 2, inner / 2, thickness / 2];
  const rim = [[ro - c, -h], [ro, -h + c], [ro, h - c], [ro - c, h]];
  const hole = [[ri + c, h], [ri, h - c], [ri, -h + c], [ri + c, -h]];
  return new Mesh().revolve(inner ? [...rim, ...hole] : [...rim, [0, h], [0, -h]], segments);
}

export const crateMeshes = { crate_shell: shell(), crate_dividers: dividers(), crate_frame: frame() };
export const plateMeshes = { ring: plate(ring), disc: plate(disc) };
const meshes = { ...crateMeshes, ...plateMeshes };
for (const [name, { sleeves: slots }] of Object.entries(crates)) if (slots.length) meshes[`${name}_sleeves`] = sleeves(slots);

export const row = (values, digits = 5) => values.map((value) => value.toFixed(digits)).join(' ');
export const halves = (size) => row(size.map((value) => value / 2));
export const visual = (mesh, material) => `<geom class="seen" type="mesh" mesh="${mesh}" material="${material}"/>`;
export const seenBox = (material) => ([centre, size]) => `<geom class="seen" type="box" pos="${row(centre)}" size="${halves(size)}" material="${material}"/>`;
export const solidBox = ([centre, size, turn]) => `<geom class="solid" type="box" pos="${row(centre)}" size="${halves(size)}"${turn ? ` euler="${row(turn, 6)}"` : ''}/>`;
export const bothBox = (material) => (box) => [seenBox(material)(box), solidBox(box)];

function shellBoxes() {
  const { length, width, height, wall } = crate;
  const { reach, above } = rim;
  const top = height + above;
  return [
    [[0, 0, wall / 2], [length, width, wall]],
    ...[1, -1].flatMap((side) => [
      [[0, (side * (width - wall)) / 2, top / 2], [length, wall, top]],
      [[(side * (length - wall)) / 2, 0, top / 2], [wall, width - 2 * wall, top]],
      [[0, (side * (width + reach)) / 2, top - rim.height / 2], [length + 2 * reach, reach, rim.height]],
      [[(side * (length + reach)) / 2, 0, top - rim.height / 2], [reach, width, rim.height]],
    ]),
  ];
}

const dividerBoxes = () => span(1, crate.slots - 1, crate.slots - 2).flatMap((index) => {
  const steps = [0.25, 0.5, 0.87].map((part) => part * notch.radius);
  const edges = [-inside, ...steps.map((x) => -x).reverse(), ...steps, inside];
  return edges.slice(1).map((right, piece) => {
    const left = edges[piece];
    const top = dividerHeight(Math.max(Math.abs(left), Math.abs(right)));
    const [x, z] = [(left + right) / 2, (crate.wall + top) / 2];
    const at = (px, pz) => dividerAt(index, px, pz);
    const y = (at(left, z) + at(right, z)) / 2;
    const yaw = Math.atan2(at(right, z) - at(left, z), right - left);
    const tilt = Math.atan2(at(x, top) - at(x, crate.wall), top - crate.wall);
    return [[x, y, z], [Math.hypot(right - left, at(right, z) - at(left, z)), crate.divider, top - crate.wall], [-tilt, 0, yaw]];
  });
});

export function crateBody([name, { position, open, sleeves: filled, bed }]) {
  const low = spacerBoxes();
  const beds = bed ? open.map((slot) => [[0, slotCentre(slot), crate.wall + bed / 2], [2 * inside, pitch - crate.divider, bed]]) : [];
  return `<body name="${name}" pos="${row(position)}" euler="0 0 ${(Math.PI / 2).toFixed(6)}">
      ${[
        visual('crate_shell', 'crate'), visual('crate_dividers', 'crate'), visual('crate_frame', 'frame'),
        ...(filled.length ? [visual(`${name}_sleeves`, 'foam')] : []),
        ...low.map(seenBox('spacer')), ...beds.map(seenBox('foam')),
        ...[...shellBoxes(), ...dividerBoxes(), ...low, ...filled.map(sleeveBox), ...beds].map(solidBox),
        ...open.map((slot, index) => `<site name="${name}_slot_${index + 1}" pos="${row([0, slotCentre(slot), crate.wall + (bed ?? 0)])}" group="4"/>`),
      ].join('\n      ')}
    </body>`;
}

const kinds = { ring, disc };
export const storedOn = (rack) => [['ring', rack.rings], ['disc', rack.discs]]
  .flatMap(([kind, count]) => Array.from({ length: count }, (_, index) => ({ kind, name: `${kind}_${index + 1}` })))
  .map((plate, index, all) => ({ ...plate, offset: (index - (all.length - 1) / 2) * rack.pitch }));

export function rackBody(rack, turn = 0) {
  const { length, width, plate: thickness, profile, floor, pin, rail } = rack;
  const [x, y] = [(length - profile) / 2, (width - profile) / 2];
  const under = -thickness - profile / 2;
  const ends = [1, -1];
  const profiles = [
    ...ends.flatMap((side) => [
      [[0, side * y, under], [length, profile, profile]],
      [[side * x, 0, under], [profile, width - 2 * profile, profile]],
      [[0, side * y, floor + 0.12], [length - 2 * profile, profile, profile]],
      [[side * x, 0, floor + 0.12], [profile, width - 2 * profile, profile]],
      ...ends.map((end) => [[side * x, end * y, (floor - thickness - profile) / 2], [profile, profile, -floor - thickness - profile]]),
    ]),
  ];
  const rails = ends.flatMap((side) => [
    [[0, side * rail.offset, rail.height], [length, rail.size, rail.size]],
    ...ends.map((end) => [[end * (length - rail.size) / 2, side * rail.offset, (rail.height - rail.size / 2) / 2], [rail.size, rail.size, rail.height - rail.size / 2]]),
  ]);
  const pins = storedOn(rack).flatMap(({ kind, offset }) => ends.flatMap((side) => ends.map((end) =>
    [offset + side * (rack.groove / 2 + pin.radius), end * pin.offset[kind], pin.height / 2])));
  const pinSize = `${pin.radius} ${pin.height / 2}`;
  return `<body name="rack" pos="${row(rack.position)}"${turn ? ` euler="0 0 ${turn.toFixed(6)}"` : ''}>
      ${[
        ...bothBox('foam')([[0, 0, -thickness / 2], [length, width, thickness]]),
        ...profiles.flatMap(bothBox('steel')), ...rails.flatMap(bothBox('steel')),
        ...pins.flatMap((centre) => [
          `<geom class="seen" type="cylinder" pos="${row(centre)}" size="${pinSize}" material="frame"/>`,
          `<geom class="solid" type="cylinder" pos="${row(centre)}" size="${pinSize}"/>`,
        ]),
      ].join('\n      ')}
    </body>`;
}

const pedestalTop = pedestal.position[2] + pedestal.height;

function pedestalBody() {
  const { position: [x, y], turn, height, length, width, plate: thickness, column, foot } = pedestal;
  return `<body name="pedestal" pos="${row([x, y, pedestalTop])}" euler="0 0 ${((turn * Math.PI) / 180).toFixed(6)}">
      ${[
        bothBox('foam')([[0, 0, -thickness / 2], [length, width, thickness]]),
        bothBox('steel')([[0, 0, -height / 2], [column, column, height - 2 * thickness]]),
        bothBox('steel')([[0, 0, thickness / 2 - height], [foot, foot, thickness]]),
      ].flat().join('\n      ')}
    </body>`;
}

function plateBoxes({ outer, inner, thickness }) {
  const angle = (2 * Math.PI) / edge.sectors;
  const middle = inner ? (outer + inner) / 4 : 0;
  const size = halves([inner ? (outer - inner) / 2 : outer, outer * Math.tan(angle / 2), thickness]);
  return Array.from({ length: inner ? edge.sectors : edge.sectors / 2 }, (_, index) => {
    const turn = angle * index;
    return `<geom class="plate" type="box" pos="${row([middle * Math.cos(turn), middle * Math.sin(turn), 0])}" quat="${row([Math.cos(turn / 2), 0, 0, Math.sin(turn / 2)], 7)}" size="${size}"/>`;
  });
}

function inertial({ outer, inner, thickness, mass }) {
  const spin = (mass * (outer ** 2 + inner ** 2)) / 8;
  const tumble = spin / 2 + (mass * thickness ** 2) / 12;
  return `<inertial pos="0 0 0" mass="${mass}" diaginertia="${row([tumble, tumble, spin], 7)}"/>`;
}

export const plateBody = (kind, name, position, turn) => `<body name="${name}" pos="${row(position)}" quat="${turn}">
      <freejoint/>
      ${[inertial(kinds[kind]), visual(kind, kind), ...plateBoxes(kinds[kind])].join('\n      ')}
    </body>`;
const [rackX, rackY, rackTop] = rack.position;
const [pedestalX, pedestalY] = pedestal.position;
const lyingTurn = (pedestal.turn * Math.PI) / 360;
const plateBodies = [
  ...storedOn(rack).map(({ kind, name, offset }) => plateBody(kind, name, [rackX + offset, rackY, rackTop + kinds[kind].outer / 2], '0.5 0.5 0.5 0.5')),
  ...Array.from({ length: pedestal.discs }, (_, index) =>
    plateBody('disc', `disc_${rack.discs + index + 1}`, [pedestalX, pedestalY, pedestalTop + disc.thickness / 2], row([Math.cos(lyingTurn), 0, 0, Math.sin(lyingTurn)], 6))),
];

export const partDefaults = `<default class="seen"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
    <default class="solid"><geom contype="2" conaffinity="2" friction="0.6 0.01 0.001" group="3"/></default>
    <default class="plate"><geom contype="8" conaffinity="15" condim="3" friction="0.5 0.01 0.001" group="3"/></default>`;
export const partMaterials = `<material name="crate" rgba="0.12 0.27 0.72 1" specular="0.3"/>
    <material name="frame" rgba="0.09 0.09 0.10 1" specular="0.3"/>
    <material name="foam" rgba="0.90 0.91 0.94 1" specular="0.1"/>
    <material name="spacer" rgba="0.52 0.56 0.64 1" specular="0.1"/>
    <material name="steel" rgba="0.58 0.61 0.64 1" specular="0.6"/>
    <material name="ring" rgba="0.27 0.28 0.31 1" specular="0.4"/>
    <material name="disc" rgba="0.47 0.51 0.56 1" specular="0.4"/>`;

const scene = `<mujoco model="parts">
  <compiler angle="radian" meshdir="assets/parts"/>
  <default>
    ${partDefaults}
  </default>
  <asset>
    ${partMaterials}
    ${Object.keys(meshes).map((name) => `<mesh name="${name}" file="${name}.obj" inertia="shell"/>`).join('\n    ')}
  </asset>
  <worldbody>
    <frame name="parts">
    ${[...Object.entries(crates).map(crateBody), rackBody(rack), pedestalBody(), ...plateBodies].join('\n    ')}
    </frame>
  </worldbody>
</mujoco>
`;

export const parts = [
  [Buffer.from(scene), 'parts.xml'],
  ...Object.entries(meshes).map(([name, mesh]) => [Buffer.from(mesh.text()), `assets/parts/${name}.obj`]),
];
