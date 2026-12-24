// 3D 표본을 평면으로 자른 단면을 만든다. 표본은 고른 간격의 점마다 잰 값과, 표면까지의 거리 (유체 안에서 음수)다.

// volume: { lower_m, spacing_m, counts }, distances와 values: 점마다의 값 (x가 가장 빨리 바뀐다).
// axis: 0, 1, 2 (x, y, z). place: 평면의 자리 (m). origin: 만든 점의 좌표에서 뺄 값.
// 답: 삼각형의 꼭짓점, 값, 표면을 지나는 선.
export function cutVolume({ lower_m: lower, spacing_m: spacing, counts }, distances, values, axis, place, origin) {
  const strides = [1, counts[0], counts[0] * counts[1]];
  const [across, up] = [0, 1, 2].filter((other) => other !== axis);
  const layer = Math.min(Math.max((place - lower[axis]) / spacing, 0), counts[axis] - 1);
  const below = Math.min(Math.floor(layer), counts[axis] - 2), share = layer - below;
  const positions = [], found = [], triangles = [], edges = [];

  // 평면 위의 점 하나: 앞뒤 두 층의 값을 잇는다.
  const corner = (i, j) => {
    const at = below * strides[axis] + i * strides[across] + j * strides[up], next = at + strides[axis];
    const mix = (list) => list[at] * (1 - share) + list[next] * share;
    return { i, j, distance: mix(distances), value: mix(values) };
  };
  // 두 점을 잇는 변이 표면을 지나는 자리.
  const crossing = (first, second) => {
    const part = first.distance / (first.distance - second.distance), between = (key) => first[key] + (second[key] - first[key]) * part;
    return { i: between('i'), j: between('j'), value: between('value') };
  };
  const add = (point) => {
    const where = [0, 0, 0];
    where[axis] = place;
    where[across] = lower[across] + point.i * spacing;
    where[up] = lower[up] + point.j * spacing;
    point.number = found.length;
    positions.push(where[0] - origin[0], where[1] - origin[1], where[2] - origin[2]);
    found.push(point.value);
    return point.number;
  };

  const addTriangle = (corners) => {
    const isInside = corners.map((point) => point.distance < 0), insideCount = isInside.filter(Boolean).length;
    if (insideCount === 0) return;
    if (insideCount === 3) return void triangles.push(...corners.map((point) => point.number ?? add(point)));
    // 혼자 다른 쪽에 있는 점이 처음에 오게 돌린다.
    const alone = isInside.findIndex((value) => value === (insideCount === 1));
    const [first, second, third] = [0, 1, 2].map((turn) => corners[(alone + turn) % 3]);
    const cuts = [crossing(first, second), crossing(first, third)].map(add);
    edges.push(...cuts);
    if (insideCount === 1) return void triangles.push(first.number ?? add(first), ...cuts);
    const [b, c] = [second, third].map((point) => point.number ?? add(point));
    triangles.push(cuts[0], b, c, cuts[0], c, cuts[1]);
  };

  let before = null;
  for (let j = 0; j < counts[up]; j++) {
    const row = Array.from({ length: counts[across] }, (_, i) => corner(i, j));
    for (let i = 1; before && i < row.length; i++) {
      addTriangle([before[i - 1], before[i], row[i]]);
      addTriangle([before[i - 1], row[i], row[i - 1]]);
    }
    before = row;
  }
  return { positions, values: found, triangles, edges };
}

// 표본의 격자. 조립품이면 부품마다 하나다.
export const gridsOf = (volume) => volume.grids ?? [volume];

// 부품을 모두 자른다. 부품의 값은 격자의 순서대로 이어져 있다. 맞닿은 부품의 값을 섞지 않으려고 하나씩 자른다.
export function cutParts(volume, distances, values, axis, place, origin) {
  let start = 0;
  return joined(gridsOf(volume).map((grid) => {
    const { counts } = grid, end = start + counts[0] * counts[1] * counts[2];
    const cut = cutVolume(grid, distances.subarray(start, end), values.subarray(start, end), axis, place, origin);
    start = end;
    return cut;
  }));
}

// 단면이나 선 여럿을 하나로 잇는다.
function joined(pieces) {
  let shift = 0;
  const moved = pieces.map(({ positions, values = [], triangles = [], edges }) => {
    const by = shift, move = (vertex) => vertex + by;
    shift += positions.length / 3;
    return { positions, values, triangles: triangles.map(move), edges: edges.map(move) };
  });
  const all = (name) => moved.flatMap((piece) => piece[name]);
  return { positions: all('positions'), values: all('values'), triangles: all('triangles'), edges: all('edges') };
}

// 자른 면과 함께 그릴 형상의 선: 표면의 모서리와, 처음 단면 (volume.axis, volume.place_m)의 테두리. 둥근 관은 모서리가 양 끝에만 있어서 테두리가 있어야 모양이 보인다.
export function outlineOf(arrays, volume, origin) {
  const first = cutParts(volume, arrays.wall_distance, arrays.wall_distance, volume.axis - 1, volume.place_m, origin);
  return joined([compactLines(arrays), compactLines(first)]);
}

// 선이 쓰는 꼭짓점만 남긴다: { positions, edges }.
function compactLines({ positions, edges }) {
  const numbers = new Map(), kept = [];
  const renumbered = Array.from(edges, (vertex) => {
    if (!numbers.has(vertex)) {
      numbers.set(vertex, numbers.size);
      kept.push(positions[3 * vertex], positions[3 * vertex + 1], positions[3 * vertex + 2]);
    }
    return numbers.get(vertex);
  });
  return { positions: kept, edges: renumbered };
}

// 단면과 형상의 모서리를 3D 보기의 setResult에 줄 배열로 묶는다.
export function sectionArrays(section, outline, axis) {
  const shift = section.values.length, count = shift + outline.positions.length / 3;
  const normals = new Int8Array(4 * count);
  for (let at = 0; at < count; at++) normals[4 * at + axis] = 127;
  const lines = outline.edges.map((vertex) => vertex + shift);
  const arrays = { positions: Float32Array.from([...section.positions, ...outline.positions]), normals, vertex_face: new Uint32Array(count),
    triangles: Uint32Array.from(section.triangles), edges: Uint32Array.from([...section.edges, ...lines]) };
  const values = new Float32Array(count); // 선에는 값의 색을 쓰지 않는다.
  values.set(section.values);
  return { arrays, values };
}
