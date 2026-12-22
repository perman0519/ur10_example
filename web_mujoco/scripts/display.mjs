import loadMujoco from '@mujoco/mujoco';

const finest = 1e-5;
const largest = 0xffff;
const normalScale = 255;
const visualGroup = 2;
const sources = {
  'parts.xml': (body) => [body],
  'profile_table.xml': (body) => [`table_${body}`, `shelf_${body}`],
  'ur10_cb3.xml': (body) => [`ur_${body}`],
  'rg2.xml': (body) => [`ur_rg2_${body}`],
  'd435.xml': () => ['ur_rg2_base'],
};

const triple = (list, index) => [list[3 * index], list[3 * index + 1], list[3 * index + 2]];
const rounded = (list) => Array.from(list, (value) => Number(value.toFixed(7)));

function planes(values) {
  const bytes = Buffer.alloc(2 * values.length);
  values.forEach((value, index) => {
    bytes[index] = value & 255;
    bytes[values.length + index] = value >> 8;
  });
  return bytes;
}

const differences = (values) => planes(values.map((value, index) => {
  const change = ((value - (index ? values[index - 1] : 0)) << 16) >> 16;
  return ((change << 1) ^ (change >> 15)) & 0xffff;
}));

function octahedral([x, y, z]) {
  const length = Math.abs(x) + Math.abs(y) + Math.abs(z);
  const [u, v] = [x / length, y / length];
  const folded = z < 0 ? [(1 - Math.abs(v)) * (u < 0 ? -1 : 1), (1 - Math.abs(u)) * (v < 0 ? -1 : 1)] : [u, v];
  return folded.map((value) => Math.round(value * normalScale));
}

function encode(model, mesh) {
  const vertexStart = model.mesh_vertadr[mesh];
  const normalStart = model.mesh_normaladr[mesh];
  const first = 3 * model.mesh_faceadr[mesh];
  const corners = 3 * model.mesh_facenum[mesh];
  const seen = new Map();
  const positions = [];
  const normals = [];
  const order = [];
  for (let corner = first; corner < first + corners; ++corner) {
    const position = triple(model.mesh_vert, vertexStart + model.mesh_face[corner]);
    const normal = octahedral(triple(model.mesh_normal, normalStart + model.mesh_facenormal[corner]));
    const key = [...position.map((value) => Math.round(value / finest)), ...normal].join();
    const next = seen.size;
    const index = seen.get(key) ?? next;
    if (index === next) {
      seen.set(key, next);
      positions.push(position);
      normals.push(normal);
    }
    order.push(next - index);
  }
  const low = [0, 1, 2].map((axis) => positions.reduce((least, position) => Math.min(least, position[axis]), Infinity));
  const extent = positions.reduce((most, position) => Math.max(most, ...position.map((value, axis) => value - low[axis])), 0);
  const step = Math.max(finest, extent / largest);
  const grid = positions.map((position) => position.map((value, axis) => Math.round((value - low[axis]) / step)));
  if (positions.length > largest) throw new Error('a display mesh is too large');
  return {
    size: { vertices: positions.length, corners, step, low: rounded(low) },
    bytes: Buffer.concat([
      ...[0, 1, 2].map((axis) => differences(grid.map((point) => point[axis]))),
      ...[0, 1].map((axis) => differences(normals.map((normal) => normal[axis]))),
      planes(order),
    ]),
  };
}

export async function displayMeshes(files) {
  const mujoco = await loadMujoco();
  for (const [name, bytes] of files) {
    if (name.endsWith('.xml')) continue;
    const slash = name.lastIndexOf('/');
    mujoco.FS_createPath('/', name.slice(0, slash), true, true);
    mujoco.FS_createDataFile(`/${name.slice(0, slash)}`, name.slice(slash + 1), bytes, true, true, false);
  }
  const meshes = [];
  const geoms = [];
  const data = [];
  for (const [file, bodiesOf] of Object.entries(sources)) {
    const spec = mujoco.parseXMLString(files.get(file).toString('utf8'));
    const model = mujoco.mj_compile(spec);
    if (!model) throw new Error(`cannot compile ${file}: ${mujoco.mjs_getError(spec)}`);
    const nameOf = (type, id) => mujoco.mj_id2name(model, mujoco.mjtObj[type].value, id);
    const numbers = new Map();
    for (let geom = 0; geom < model.ngeom; ++geom) {
      const mesh = model.geom_dataid[geom];
      if (model.geom_group[geom] !== visualGroup || model.geom_type[geom] !== mujoco.mjtGeom.mjGEOM_MESH.value) continue;
      if (!numbers.has(mesh)) {
        const { size, bytes } = encode(model, mesh);
        numbers.set(mesh, meshes.length);
        meshes.push({ name: nameOf('mjOBJ_MESH', mesh), ...size });
        data.push(bytes);
      }
      const material = model.geom_matid[geom];
      const shared = {
        mesh: numbers.get(mesh),
        position: rounded(triple(model.geom_pos, geom)),
        quaternion: rounded(model.geom_quat.subarray(4 * geom, 4 * geom + 4)),
        colour: rounded(material < 0 ? model.geom_rgba.subarray(4 * geom, 4 * geom + 3) : model.mat_rgba.subarray(4 * material, 4 * material + 3)),
        shine: rounded([material < 0 ? 0.3 : model.mat_specular[material]])[0],
      };
      for (const body of bodiesOf(nameOf('mjOBJ_BODY', model.geom_bodyid[geom]))) geoms.push({ body, ...shared });
    }
  }
  const header = Buffer.from(JSON.stringify({ normalScale, meshes, geoms }));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(header.length);
  return Buffer.concat([length, header, ...data]);
}
