import { readFileSync } from 'node:fs';

const { ring, crate, notch, rim, foam, crates, rack } = JSON.parse(readFileSync(new URL('../mjcf/parts.json', import.meta.url), 'utf8'));

const inside = crate.length / 2 - crate.wall;
const pitch = (crate.width - 2 * crate.wall) / crate.slots;
const slotCentre = (slot) => -crate.width / 2 + crate.wall + pitch * (slot + 0.5);
const dividerCentre = (index) => -crate.width / 2 + crate.wall + pitch * index;
const span = (from, to, steps) => Array.from({ length: steps + 1 }, (_, index) => from + ((to - from) * index) / steps);
const smooth = (x) => { const t = Math.min(1, Math.max(0, x)); return t * t * (3 - 2 * t); };
const notchFloor = crate.dividerTop - notch.depth;
const dividerHeight = (x) => crate.dividerTop - notch.depth * smooth((notch.halfWidth - Math.abs(x)) / notch.slope);
const spacers = (sleevesAndOpen) => Array.from({ length: crate.slots }, (_, slot) => slot).filter((slot) => !sleevesAndOpen.includes(slot));

class Mesh {
  positions = [];
  normals = [];
  faces = [];

  corner(position, normal) {
    this.positions.push(position);
    this.normals.push(normal);
    return this.positions.length;
  }

  quad(corners, normals) {
    const [a, b, c, d] = corners.map((corner, index) => this.corner(corner, Array.isArray(normals[0]) ? normals[index] : normals));
    this.faces.push([a, b, c], [a, c, d]);
  }

  box([x, y, z], [sx, sy, sz]) {
    const at = (i, j, k) => [x + (i * sx) / 2, y + (j * sy) / 2, z + (k * sz) / 2];
    for (const s of [1, -1]) {
      this.quad([at(s, -s, -1), at(s, s, -1), at(s, s, 1), at(s, -s, 1)], [s, 0, 0]);
      this.quad([at(s, s, -1), at(-s, s, -1), at(-s, s, 1), at(s, s, 1)], [0, s, 0]);
      this.quad([at(-1, -s, s), at(1, -s, s), at(1, s, s), at(-1, s, s)], [0, 0, s]);
    }
    return this;
  }

  sheet({ xs, bottom, top, side }) {
    const [from, to] = [xs[0], xs.at(-1)];
    const [low, high] = side;
    xs.slice(1).forEach((right, index) => {
      const left = xs[index];
      const [topLeft, topRight] = [top(left), top(right)];
      this.quad([[left, low, bottom], [right, low, bottom], [right, low, topRight], [left, low, topLeft]], [0, -1, 0]);
      this.quad([[right, high, bottom], [left, high, bottom], [left, high, topLeft], [right, high, topRight]], [0, 1, 0]);
      const length = Math.hypot(right - left, topRight - topLeft);
      this.quad([[left, low, topLeft], [right, low, topRight], [right, high, topRight], [left, high, topLeft]],
        [-(topRight - topLeft) / length, 0, (right - left) / length]);
    });
    this.quad([[from, high, bottom], [from, low, bottom], [from, low, top(from)], [from, high, top(from)]], [-1, 0, 0]);
    this.quad([[to, low, bottom], [to, high, bottom], [to, high, top(to)], [to, low, top(to)]], [1, 0, 0]);
    this.quad([[from, high, bottom], [to, high, bottom], [to, low, bottom], [from, low, bottom]], [0, 0, -1]);
    return this;
  }

  revolve(profile, segments) {
    const around = Array.from({ length: segments }, (_, index) => [(2 * Math.PI * index) / segments, (2 * Math.PI * (index + 1)) / segments]);
    profile.forEach(([r1, z1], index) => {
      const [r2, z2] = profile[(index + 1) % profile.length];
      const length = Math.hypot(r2 - r1, z2 - z1);
      const [nr, nz] = [(z2 - z1) / length, (r1 - r2) / length];
      for (const [a, b] of around) {
        const point = (angle, r, z) => [r * Math.cos(angle), r * Math.sin(angle), z];
        const normal = (angle) => [nr * Math.cos(angle), nr * Math.sin(angle), nz];
        this.quad([point(a, r1, z1), point(b, r1, z1), point(b, r2, z2), point(a, r2, z2)], [normal(a), normal(b), normal(b), normal(a)]);
      }
    });
    return this;
  }

  text() {
    const row = (values) => values.map((value) => value.toFixed(5)).join(' ');
    return [
      ...this.positions.map((position) => `v ${row(position)}`),
      ...this.normals.map((normal) => `vn ${row(normal)}`),
      ...this.faces.map((face) => `f ${face.map((corner) => `${corner}//${corner}`).join(' ')}`), '',
    ].join('\n');
  }
}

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
  const [outer, inner] = [notch.halfWidth, notch.halfWidth - notch.slope];
  const xs = [-inside, ...span(-outer, -inner, 10), ...span(inner, outer, 10), inside];
  for (let index = 1; index < crate.slots; ++index) {
    const y = dividerCentre(index);
    mesh.sheet({ xs, bottom: crate.wall, top: dividerHeight, side: [y - crate.divider / 2, y + crate.divider / 2] });
  }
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

const guideBoxes = (slots) => slots.flatMap((slot) => [1, -1].flatMap((end) => [1, -1].map((side) => {
  const thickness = (pitch - crate.divider - foam.groove) / 2;
  return [
    [end * (inside - foam.length / 2), slotCentre(slot) + (side * (foam.groove + thickness)) / 2, crate.wall + foam.height / 2],
    [foam.length, thickness, foam.height],
  ];
})));
const spacerBoxes = (slots) => slots.map((slot) => [
  [0, slotCentre(slot), crate.wall + foam.spacer / 2], [2 * inside, pitch - crate.divider, foam.spacer],
]);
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

function plate() {
  const { outer, inner, thickness, chamfer: c, segments } = ring;
  const [ro, ri, h] = [outer / 2, inner / 2, thickness / 2];
  return new Mesh().revolve([[ri + c, -h], [ro - c, -h], [ro, -h + c], [ro, h - c], [ro - c, h], [ri + c, h], [ri, h - c], [ri, -h + c]], segments);
}

const meshes = { crate_shell: shell(), crate_dividers: dividers(), crate_frame: frame(), ring: plate() };
for (const [name, { sleeves: slots }] of Object.entries(crates)) meshes[`${name}_sleeves`] = sleeves(slots);

const row = (values, digits = 5) => values.map((value) => value.toFixed(digits)).join(' ');
const halves = (size) => row(size.map((value) => value / 2));
const visual = (mesh, material) => `<geom class="seen" type="mesh" mesh="${mesh}" material="${material}"/>`;
const seenBox = (material) => ([centre, size]) => `<geom class="seen" type="box" pos="${row(centre)}" size="${halves(size)}" material="${material}"/>`;
const solidBox = ([centre, size]) => `<geom class="solid" type="box" pos="${row(centre)}" size="${halves(size)}"/>`;
const bothBox = (material) => (box) => [seenBox(material)(box), solidBox(box)];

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
  const y = dividerCentre(index);
  return [
    [[0, y, (crate.wall + notchFloor) / 2], [2 * inside, crate.divider, notchFloor - crate.wall]],
    ...[1, -1].map((side) => [
      [(side * (inside + notch.halfWidth)) / 2, y, (notchFloor + crate.dividerTop) / 2], [inside - notch.halfWidth, crate.divider, notch.depth],
    ]),
  ];
});

function crateBody([name, { position, open, sleeves: filled }]) {
  const low = spacerBoxes(spacers([...open, ...filled]));
  const guides = guideBoxes(open);
  return `<body name="${name}" pos="${row(position)}" euler="0 0 ${(Math.PI / 2).toFixed(6)}">
      ${[
        visual('crate_shell', 'crate'), visual('crate_dividers', 'crate'), visual('crate_frame', 'frame'), visual(`${name}_sleeves`, 'foam'),
        ...low.map(seenBox('spacer')), ...guides.map(seenBox('foam')),
        ...[...shellBoxes(), ...dividerBoxes(), ...low, ...guides, ...filled.map(sleeveBox)].map(solidBox),
        ...open.map((slot, index) => `<site name="${name}_slot_${index + 1}" pos="${row([0, slotCentre(slot), crate.wall])}" group="4"/>`),
      ].join('\n      ')}
    </body>`;
}

const ringOffset = (index) => (index - (rack.rings - 1) / 2) * rack.pitch;

function rackBody() {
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
  const pins = Array.from({ length: rack.rings }, (_, index) => ringOffset(index)).flatMap((centre) => ends.flatMap((side) => ends.map((end) =>
    [centre + side * (rack.groove / 2 + pin.radius), end * pin.offset, pin.height / 2])));
  const pinSize = `${pin.radius} ${pin.height / 2}`;
  return `<body name="rack" pos="${row(rack.position)}">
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

function rimSectors() {
  const angle = (2 * Math.PI) / ring.sectors;
  const [outer, inner] = [ring.outer / 2, ring.inner / 2];
  const middle = (outer + inner) / 2;
  const size = halves([outer - inner, 2 * outer * Math.tan(angle / 2), ring.thickness]);
  return Array.from({ length: ring.sectors }, (_, index) => {
    const turn = angle * index;
    return `<geom class="plate" type="box" pos="${row([middle * Math.cos(turn), middle * Math.sin(turn), 0])}" quat="${row([Math.cos(turn / 2), 0, 0, Math.sin(turn / 2)], 7)}" size="${size}" mass="${(ring.mass / ring.sectors).toFixed(6)}"/>`;
  });
}

const ringBodies = Array.from({ length: rack.rings }, (_, index) => {
  const [x, y, z] = rack.position;
  return `<body name="ring_${index + 1}" pos="${row([x + ringOffset(index), y, z + ring.outer / 2])}" quat="0.5 0.5 0.5 0.5">
      <freejoint/>
      ${[visual('ring', 'ring'), ...rimSectors()].join('\n      ')}
    </body>`;
});

const scene = `<mujoco model="parts">
  <compiler angle="radian" meshdir="assets/parts"/>
  <default>
    <default class="seen"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
    <default class="solid"><geom contype="2" conaffinity="2" friction="0.6 0.01 0.001" group="3"/></default>
    <default class="plate"><geom contype="8" conaffinity="15" condim="3" friction="0.5 0.01 0.001" group="3"/></default>
  </default>
  <asset>
    <material name="crate" rgba="0.12 0.27 0.72 1" specular="0.3"/>
    <material name="frame" rgba="0.09 0.09 0.10 1" specular="0.3"/>
    <material name="foam" rgba="0.90 0.91 0.94 1" specular="0.1"/>
    <material name="spacer" rgba="0.52 0.56 0.64 1" specular="0.1"/>
    <material name="steel" rgba="0.58 0.61 0.64 1" specular="0.6"/>
    <material name="ring" rgba="0.27 0.28 0.31 1" specular="0.4"/>
    ${Object.keys(meshes).map((name) => `<mesh name="${name}" file="${name}.obj" inertia="shell"/>`).join('\n    ')}
  </asset>
  <worldbody>
    <frame name="parts">
    ${[...Object.entries(crates).map(crateBody), rackBody(), ...ringBodies].join('\n    ')}
    </frame>
  </worldbody>
</mujoco>
`;

export const parts = [
  [Buffer.from(scene), 'parts.xml'],
  ...Object.entries(meshes).map(([name, mesh]) => [Buffer.from(mesh.text()), `assets/parts/${name}.obj`]),
];
