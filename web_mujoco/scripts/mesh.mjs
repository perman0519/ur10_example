const add = (a, b) => a.map((value, axis) => value + b[axis]);
const subtract = (a, b) => a.map((value, axis) => value - b[axis]);
const scale = (a, by) => a.map((value) => value * by);
const dot = (a, b) => a.reduce((sum, value, axis) => sum + value * b[axis], 0);
const cross = ([a, b, c], [d, e, f]) => [b * f - c * e, c * d - a * f, a * e - b * d];
const unit = (a) => scale(a, 1 / (Math.hypot(...a) || 1));
const centroid = (points) => scale(points.reduce(add), 1 / points.length);

function curve(points, spacing) {
  const at = (index) => points[Math.min(points.length - 1, Math.max(0, index))];
  const samples = [];
  for (let index = 0; index < points.length - 1; ++index) {
    const [a, b, c, d] = [at(index - 1), at(index), at(index + 1), at(index + 2)];
    const steps = Math.max(2, Math.ceil(Math.hypot(...subtract(c, b)) / spacing));
    for (let step = index ? 1 : 0; step <= steps; ++step) {
      const t = step / steps;
      const value = (axis) => 0.5 * (2 * b[axis] + (c[axis] - a[axis]) * t + (2 * a[axis] - 5 * b[axis] + 4 * c[axis] - d[axis]) * t ** 2
        + (3 * b[axis] - a[axis] - 3 * c[axis] + d[axis]) * t ** 3);
      const slope = (axis) => 0.5 * (c[axis] - a[axis] + 2 * (2 * a[axis] - 5 * b[axis] + 4 * c[axis] - d[axis]) * t
        + 3 * (3 * b[axis] - a[axis] - 3 * c[axis] + d[axis]) * t ** 2);
      samples.push({ point: [0, 1, 2].map(value), tangent: unit([0, 1, 2].map(slope)) });
    }
  }
  return samples;
}

export class Mesh {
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
    const apart = (first, second) => corners[first].some((value, axis) => value !== corners[second][axis]);
    if (apart(0, 1)) this.faces.push([a, b, c]);
    if (apart(2, 3)) this.faces.push([a, c, d]);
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

  bent({ xs, bottom, top, centre, thickness }) {
    const slope = 1e-4;
    const point = (x, z, side) => [x, centre(x, z) + (side * thickness) / 2, z];
    const normal = (x, z, side) => {
      const alongX = (centre(x + slope, z) - centre(x - slope, z)) / (2 * slope);
      const alongZ = (centre(x, z + slope) - centre(x, z - slope)) / (2 * slope);
      const length = Math.hypot(alongX, 1, alongZ);
      return [(-side * alongX) / length, side / length, (-side * alongZ) / length];
    };
    xs.slice(1).forEach((right, index) => {
      const left = xs[index];
      const [topLeft, topRight] = [top(left), top(right)];
      for (const side of [-1, 1]) {
        const corners = [[left, bottom], [right, bottom], [right, topRight], [left, topLeft]];
        if (side > 0) corners.reverse();
        this.quad(corners.map(([x, z]) => point(x, z, side)), corners.map(([x, z]) => normal(x, z, side)));
      }
      const length = Math.hypot(right - left, topRight - topLeft);
      this.quad([point(left, topLeft, -1), point(right, topRight, -1), point(right, topRight, 1), point(left, topLeft, 1)],
        [-(topRight - topLeft) / length, 0, (right - left) / length]);
    });
    return this;
  }

  revolve(profile, segments) {
    const around = Array.from({ length: segments }, (_, index) => [(2 * Math.PI * index) / segments, (2 * Math.PI * (index + 1)) / segments]);
    profile.forEach(([r1, z1], index) => {
      const [r2, z2] = profile[(index + 1) % profile.length];
      if (r1 === 0 && r2 === 0) return;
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

  quadFlat(corners) {
    const [a, b, c, d] = corners;
    const [u, v] = [subtract(c, a), subtract(d, b)];
    const normal = cross(u, v);
    const length = Math.hypot(...normal);
    this.quad([a, b, c, d], normal.map((value) => value / length));
    return this;
  }

  loft(rings, { smooth = false, caps = true } = {}) {
    const count = rings[0].length;
    rings.slice(1).forEach((upper, level) => {
      const lower = rings[level];
      for (let index = 0; index < count; ++index) {
        const next = (index + 1) % count;
        const corners = [lower[index], lower[next], upper[next], upper[index]];
        if (!smooth) {
          this.quadFlat(corners);
          continue;
        }
        const [low, high] = [centroid(lower), centroid(upper)];
        const away = (point, middle) => unit(subtract(point, middle));
        this.quad(corners, [away(lower[index], low), away(lower[next], low), away(upper[next], high), away(upper[index], high)]);
      }
    });
    if (caps) {
      this.polygon([...rings[0]].reverse());
      this.polygon(rings.at(-1));
    }
    return this;
  }

  polygon(points) {
    const normal = unit(points.reduce((sum, point, index) => add(sum, cross(point, points[(index + 1) % points.length])), [0, 0, 0]));
    const corners = points.map((point) => this.corner(point, normal));
    for (let index = 1; index < corners.length - 1; ++index) this.faces.push([corners[0], corners[index], corners[index + 1]]);
    return this;
  }

  chamferBox([x, y, z], [sx, sy, sz], { side = 0, top = 0, bottom = 0 } = {}) {
    const outline = (inset, height) => {
      const [a, b, c] = [sx / 2 - inset, sy / 2 - inset, Math.max(side - inset * 0.6, 0)];
      const points = side
        ? [[a, -b + c], [a, b - c], [a - c, b], [-a + c, b], [-a, b - c], [-a, -b + c], [-a + c, -b], [a - c, -b]]
        : [[a, -b], [a, b], [-a, b], [-a, -b]];
      return points.map(([px, py]) => [x + px, y + py, z + height]);
    };
    return this.loft([
      ...(bottom ? [outline(bottom, -sz / 2)] : []), outline(0, -sz / 2 + bottom), outline(0, sz / 2 - top), ...(top ? [outline(top, sz / 2)] : []),
    ]);
  }

  tube(points, radius, { sides = 14, ripple = 0, pitch = 0.008 } = {}) {
    const path = curve(points, ripple ? pitch / 4 : 0.012);
    let across = unit(cross(path[0].tangent, Math.abs(path[0].tangent[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]));
    const rings = path.map(({ point, tangent }, index) => {
      across = unit(subtract(across, scale(tangent, dot(across, tangent))));
      const up = cross(tangent, across);
      const size = radius + (ripple ? ripple * [1, 0, -1, 0][index % 4] : 0);
      return Array.from({ length: sides }, (_, side) => {
        const angle = (2 * Math.PI * side) / sides;
        return add(point, add(scale(across, size * Math.cos(angle)), scale(up, size * Math.sin(angle))));
      });
    });
    return this.loft(rings, { smooth: true });
  }

  cylinder(from, to, radius, segments = 32, chamfer = 0) {
    const along = subtract(to, from);
    const length = Math.hypot(...along);
    const c = Math.min(chamfer, radius / 2, length / 3);
    const profile = c ? [[0, 0], [radius - c, 0], [radius, c], [radius, length - c], [radius - c, length], [0, length]]
      : [[0, 0], [radius, 0], [radius, length], [0, length]];
    return this.add(new Mesh().revolve(profile, segments), { from, along: unit(along) });
  }

  add(other, { from = [0, 0, 0], along = [0, 0, 1], across } = {}) {
    const z = unit(along);
    const hint = across ?? (Math.abs(z[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]);
    const x = unit(subtract(hint, scale(z, dot(hint, z))));
    const y = cross(z, x);
    const turn = ([a, b, c]) => add(scale(x, a), add(scale(y, b), scale(z, c)));
    const first = this.positions.length;
    for (const position of other.positions) this.positions.push(add(from, turn(position)));
    for (const normal of other.normals) this.normals.push(turn(normal));
    for (const face of other.faces) this.faces.push(face.map((corner) => corner + first));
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
