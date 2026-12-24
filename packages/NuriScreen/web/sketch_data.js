// 스케치의 내용을 고치는 함수. 화면은 그리지 않는다. table은 작업의 sketch 표 그대로다 (docs/cad.md "스케치").
// 보이는 자리는 { points: { 이름: [가로, 세로] }, radii: { 원의 이름: 반지름 } } (mm)로 다룬다.

export const RULE_TEXTS = {
  horizontal: '수평',
  vertical: '수직',
  parallel: '나란히',
  perpendicular: '직각',
  equal: '같게',
  tangent: '접하게',
  on: '위에 놓기',
  midpoint: '가운데',
  symmetric: '대칭',
  fixed: '고정',
  x: '가로 자리',
  y: '세로 자리',
  length: '길이',
  distance: '거리',
  x_distance: '가로 거리',
  y_distance: '세로 거리',
  radius: '반지름',
  diameter: '지름',
  angle: '각도',
};
export const hasValue = (rule) => 'value' in rule;

const minus = (a, b) => [a[0] - b[0], a[1] - b[1]];
const cross = (a, b) => a[0] * b[1] - a[1] * b[0];
const along = (a, b) => a[0] * b[0] + a[1] * b[1];
const mm = (value) => `${Number(value.toFixed(6))} mm`;
const isFar = (a, b) => Math.abs(a - b) > 1e-6;

export const filled = (table) => ({ points: {}, edges: [], circles: [], rules: [], ...structuredClone(table ?? {}) });

export function kindOf(table, name) {
  if (name in table.points) return 'point';
  const edge = table.edges.find((entry) => entry.id === name);
  if (edge?.via) return 'curve'; // 매끈한 곡선에는 조건을 붙일 수 없다. 지나는 점에 붙인다.
  return edge && !edge.center ? 'line' : 'round';
}

// 변이나 원이 쓰는 점의 이름
const pointsUsed = (entry) => [entry.from, entry.to, entry.center, ...(entry.via ?? [])].filter(Boolean);

function newName(table, stem) {
  const used = new Set([
    ...Object.keys(table.points),
    ...table.edges.map((edge) => edge.id),
    ...table.circles.map((circle) => circle.id),
  ]);
  let number = 1;
  while (used.has(`${stem}${number}`)) number += 1;
  return `${stem}${number}`;
}

// 보이는 자리를 표에 적는다. 움직이지 않은 자리는 적힌 식을 그대로 둔다. drawn은 표에 적힌 식의 값이다.
export function writePlaces(table, drawn, seen) {
  for (const [name, place] of Object.entries(seen.points)) {
    if (!(name in table.points)) continue;
    table.points[name] = table.points[name].map((text, axis) =>
      isFar(place[axis], drawn.points[name][axis]) ? mm(place[axis]) : text,
    );
  }
  for (const circle of table.circles) {
    if (circle.id in seen.radii && isFar(seen.radii[circle.id], drawn.radii[circle.id]))
      circle.radius = mm(seen.radii[circle.id]);
  }
}

// ---- 더하기. 돌려주는 것은 스스로 붙인 조건이다 (수평, 수직, 원점에 고정). ----

// spot은 { name } (있는 점)이나 { place } (새 자리)다. 새 점을 만들면 그 이름을 spot에 적는다.
function pointAt(table, spot, own) {
  if (spot.name in table.points) return spot.name;
  spot.name = newName(table, 'p');
  table.points[spot.name] = spot.place.map(mm);
  if (spot.place.every((value) => value === 0)) own.push({ rule: 'fixed', of: [spot.name] });
  return spot.name;
}

function addEdge(table, from, to, center) {
  const id = newName(table, center ? 'arc' : 'line');
  table.edges.push({ id, from, to, ...(center ? { center } : {}) });
  return id;
}

export function addLine(table, start, end) {
  const own = [];
  const names = [start, end].map((spot) => pointAt(table, spot, own));
  if (names[0] === names[1] || table.edges.some((edge) => !edge.center && !edge.via && names.includes(edge.from) && names.includes(edge.to)))
    return own;
  const id = addEdge(table, ...names);
  const [across, up] = minus(end.place, start.place).map((value) => Math.abs(value) < 1e-9);
  if (up !== across) own.push({ rule: up ? 'horizontal' : 'vertical', of: [id] });
  return own;
}

export function addRectangle(table, first, second) {
  const [a, c] = [first.place, second.place];
  const own = [];
  const corners = [first, { place: [c[0], a[1]] }, second, { place: [a[0], c[1]] }].map((spot) => pointAt(table, spot, own));
  corners.forEach((from, index) =>
    own.push({ rule: index % 2 ? 'vertical' : 'horizontal', of: [addEdge(table, from, corners[(index + 1) % 4])] }),
  );
  return own;
}

// 세 점을 지나는 원의 중심. 한 직선 위에 있으면 null이다.
export function circleThrough(a, b, c) {
  const [first, second] = [minus(b, a), minus(c, a)];
  const area = 2 * cross(first, second);
  if (Math.abs(area) < 1e-6 * along(first, first)) return null;
  const [p, q] = [along(first, first), along(second, second)];
  return [a[0] + (second[1] * p - first[1] * q) / area, a[1] + (first[0] * q - second[0] * p) / area];
}

// start에서 end까지, through를 지나는 원호. 표의 원호는 늘 시계 반대 방향이다.
export function addArc(table, start, end, through) {
  const own = [];
  const center = circleThrough(start.place, end.place, through);
  const names = [start, end].map((spot) => pointAt(table, spot, own));
  const middle = pointAt(table, { place: center }, []);
  if (cross(minus(end.place, start.place), minus(through, start.place)) > 0) names.reverse();
  addEdge(table, ...names, middle);
  return own;
}

export function addCircle(table, center, radius) {
  const own = [];
  const name = pointAt(table, center, own);
  table.circles.push({ id: newName(table, 'circle'), center: name, radius: mm(radius) });
  return own;
}

// ---- 지우기와 합치기 ----

const pointsOf = (table) => new Set([...table.edges, ...table.circles].flatMap(pointsUsed));

function cleanRules(table) {
  const names = new Set([
    ...Object.keys(table.points),
    ...table.edges.map((edge) => edge.id),
    ...table.circles.map((circle) => circle.id),
  ]);
  table.rules = table.rules.filter(
    (rule) => rule.of.every((name) => names.has(name)) && new Set(rule.of).size === rule.of.length,
  );
}

// 점을 지우면 그 점을 쓰는 변도 지운다. 변을 지우면 아무도 쓰지 않게 된 점도 지운다.
export function erase(table, names) {
  const gone = new Set(names);
  const before = pointsOf(table);
  const stays = (entry) => ![entry.id, ...pointsUsed(entry)].some((name) => gone.has(name));
  table.edges = table.edges.filter(stays);
  table.circles = table.circles.filter(stays);
  const used = pointsOf(table);
  table.points = Object.fromEntries(
    Object.entries(table.points).filter(([name]) => !gone.has(name) && (used.has(name) || !before.has(name))),
  );
  cleanRules(table);
}

export const canMerge = (table, name, other) =>
  !table.edges.some((edge) => {
    const ends = pointsUsed(edge);
    return ends.includes(name) && ends.includes(other);
  });

export function merge(table, name, other) {
  const swap = (value) => (value === name ? other : value);
  for (const entry of [...table.edges, ...table.circles]) {
    for (const key of ['from', 'to', 'center']) if (key in entry) entry[key] = swap(entry[key]);
    if (entry.via) entry.via = entry.via.map(swap);
  }
  table.rules = table.rules.map((rule) => ({ ...rule, of: rule.of.map(swap) }));
  delete table.points[name];
  cleanRules(table);
}

// ---- 조건 ----

// 고른 것에 붙일 수 있는 조건. kinds는 feature_describe의 sketch_rules다. [{ rule, of, value? }]를 돌려준다.
export function possibleRules(table, selected, kinds, seen) {
  const found = [];
  for (const { rule, of: forms, value } of kinds) {
    const order = forms.map((form) => orderBy(table, selected, form)).find(Boolean);
    if (
      !order ||
      table.rules.some(
        (other) => other.rule === rule && other.of.length === order.length && order.every((name) => other.of.includes(name)),
      )
    )
      continue;
    if (!value) {
      found.push({ rule, of: order });
      continue;
    }
    const made = { rule, of: order };
    const now = measure(table, made, seen);
    if ((value !== 'place' && !(now > 1e-4)) || (value === 'angle' && now > 180 - 1e-4)) continue;
    found.push({ ...made, value: value === 'angle' ? Number(now.toFixed(4)) : `${Number(now.toFixed(4))} mm` });
  }
  return found;
}

function orderBy(table, selected, form) {
  if (form.length !== selected.length) return null;
  const left = [...selected];
  const order = [];
  for (const kind of form) {
    const index = left.findIndex((name) => kindOf(table, name) === kind);
    if (index < 0) return null;
    order.push(...left.splice(index, 1));
  }
  return order;
}

// 두 선이 한 점에서 만나면 그 점에서 나가는 방향으로 맞춘다. 그러면 각도가 모양의 안쪽 각이 된다. 다른 각도에 쓰는 선은 그대로 둔다.
export function turnOutward(table, names) {
  const [first, second] = names.map((name) => table.edges.find((edge) => edge.id === name));
  const corner = [first.from, first.to].find((name) => name === second.from || name === second.to);
  const isFree = (edge) => !table.rules.some((rule) => rule.rule === 'angle' && rule.of.includes(edge.id));
  if (!corner || ![first, second].every((edge) => edge.from === corner || isFree(edge))) return;
  for (const edge of [first, second]) if (edge.to === corner) [edge.from, edge.to] = [edge.to, edge.from];
}

// 값이 있는 조건의 지금 값 (mm나 도, 자리 말고는 양수)
export function measure(table, rule, seen) {
  const place = (name) => seen.points[name];
  const [first, second] = rule.of;
  const line = (name) => {
    const edge = table.edges.find((entry) => entry.id === name);
    return [place(edge.from), minus(place(edge.to), place(edge.from))];
  };
  switch (rule.rule) {
    case 'x':
      return place(first)[0];
    case 'y':
      return place(first)[1];
    case 'length':
      return Math.hypot(...line(first)[1]);
    case 'x_distance':
      return Math.abs(place(first)[0] - place(second)[0]);
    case 'y_distance':
      return Math.abs(place(first)[1] - place(second)[1]);
    case 'radius':
      return radiusOf(table, first, seen);
    case 'diameter':
      return 2 * radiusOf(table, first, seen);
    case 'angle':
      return (
        (Math.abs(Math.atan2(cross(line(first)[1], line(second)[1]), along(line(first)[1], line(second)[1]))) * 180) / Math.PI
      );
    default: {
      if (second in table.points) return Math.hypot(...minus(place(first), place(second)));
      const [from, way] = line(second);
      return Math.abs(cross(way, minus(place(first), from))) / Math.hypot(...way);
    }
  }
}

export function radiusOf(table, name, seen) {
  const edge = table.edges.find((entry) => entry.id === name);
  return edge ? Math.hypot(...minus(seen.points[edge.from], seen.points[edge.center])) : seen.radii[name];
}

// 변과 원을 지나는 점들 (mm). 화면에 그리거나 마우스와의 거리를 잴 때 쓴다.
export function trace(table, name, seen) {
  const edge = table.edges.find((entry) => entry.id === name);
  if (edge?.via) return smoothCurve([edge.from, ...edge.via, edge.to].map((point) => seen.points[point]));
  if (edge && !edge.center) return [seen.points[edge.from], seen.points[edge.to]];
  const center = seen.points[(edge ?? table.circles.find((entry) => entry.id === name)).center];
  const radius = radiusOf(table, name, seen);
  const angle = (point) => Math.atan2(point[1] - center[1], point[0] - center[0]);
  const start = edge ? angle(seen.points[edge.from]) : 0;
  let turn = edge ? angle(seen.points[edge.to]) - start : 2 * Math.PI;
  if (turn <= 1e-9) turn += 2 * Math.PI;
  const count = Math.max(8, Math.ceil((turn / (2 * Math.PI)) * 96));
  return Array.from({ length: count + 1 }, (_, step) => {
    const now = start + (turn * step) / count;
    return [center[0] + radius * Math.cos(now), center[1] + radius * Math.sin(now)];
  });
}

// 점을 차례로 지나는 매끈한 곡선의 꺾은선. NuriCAD의 smooth_curve.jl과 같은 셈이다. 하나를 고치면 다른 하나도 고친다.
export function smoothCurve(points, pieces = 16) {
  const places = [0];
  for (let index = 1; index < points.length; index += 1)
    places.push(places[index - 1] + Math.hypot(...minus(points[index], points[index - 1])));
  const axes = [0, 1].map((axis) => {
    const values = points.map((point) => point[axis]);
    return { values, slopes: smoothSlopes(places, values) };
  });
  const found = [points[0]];
  for (let index = 1; index < points.length; index += 1) {
    const width = places[index] - places[index - 1];
    for (let piece = 1; piece <= pieces; piece += 1) {
      const t = piece / pieces;
      found.push(
        axes.map(
          ({ values, slopes }) =>
            (1 + 2 * t) * (1 - t) ** 2 * values[index - 1] +
            t * (1 - t) ** 2 * width * slopes[index - 1] +
            t * t * (3 - 2 * t) * values[index] +
            t * t * (t - 1) * width * slopes[index],
        ),
      );
    }
  }
  return found;
}

// 점마다의 기울기. 양 끝은 끝의 점 넷을 지나는 다항식의 기울기이고, 가운데는 2차 미분이 이어지게 푼다.
function smoothSlopes(places, values) {
  const last = places.length - 1;
  const used = Math.min(4, places.length);
  const slopes = values.map(() => 0);
  slopes[0] = polynomialSlope(places.slice(0, used), values.slice(0, used), places[0]);
  slopes[last] = polynomialSlope(places.slice(-used), values.slice(-used), places[last]);
  const upper = [0];
  const right = [slopes[0]];
  for (let index = 1; index < last; index += 1) {
    const before = 1 / (places[index] - places[index - 1]);
    const after = 1 / (places[index + 1] - places[index]);
    const pivot = 2 * (before + after) - before * upper[index - 1];
    const sum = 3 * ((values[index] - values[index - 1]) * before ** 2 + (values[index + 1] - values[index]) * after ** 2);
    upper.push(after / pivot);
    right.push((sum - before * right[index - 1]) / pivot);
  }
  for (let index = last - 1; index > 0; index -= 1) slopes[index] = right[index] - upper[index] * slopes[index + 1];
  return slopes;
}

function polynomialSlope(places, values, at) {
  return places.reduce((total, place, index) => {
    const others = places.filter((_, other) => other !== index);
    const change = others.reduce(
      (sum, _, skipped) => sum + others.reduce((product, other, position) => (position === skipped ? product : product * (at - other)), 1),
      0,
    );
    return total + (values[index] * change) / others.reduce((product, other) => product * (place - other), 1);
  }, 0);
}
