// 스케치의 치수선과 이름표의 자리. 모두 화면의 자리 (px)로 셈한다.

const minus = (a, b) => [a[0] - b[0], a[1] - b[1]];
const plus = (a, way, amount) => [a[0] + way[0] * amount, a[1] + way[1] * amount];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1];
const unit = (way) => {
  const length = Math.hypot(...way) || 1;
  return [way[0] / length, way[1] / length];
};
const middle = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
const line = (...points) => `M${points.map((point) => point.map((value) => value.toFixed(1))).join(' L')}`;

// 두 점 사이의 치수선. way는 치수를 재는 방향, away는 도형의 가운데에서 멀어지는 쪽을 정하는 점이다.
function spanMark(from, to, way, away, step) {
  let normal = [-way[1], way[0]];
  if (dot(normal, minus(middle(from, to), away)) < 0) normal = [-normal[0], -normal[1]];
  const height = Math.max(dot(normal, from), dot(normal, to)) + 26 + 24 * step;
  const [a, b] = [from, to].map((point) => plus(point, normal, height - dot(normal, point)));
  const ends = [
    [from, a],
    [to, b],
  ].map(([point, end]) => line(plus(point, normal, 4), plus(end, normal, 4)));
  const ticks = [a, b].map((point) => line(plus(plus(point, way, 4), normal, 4), plus(plus(point, way, -4), normal, -4)));
  return { path: [...ends, ...ticks, line(a, b)].join(' '), at: middle(a, b), span: [a, b] };
}

// 두 치수선이 같은 줄에서 겹치는지
export function spansMeet(first, second) {
  if (!first || !second) return false;
  const way = unit(minus(first[1], first[0]));
  const place = (point) => {
    const gap = minus(point, first[0]);
    return [dot(gap, way), Math.abs(gap[0] * way[1] - gap[1] * way[0])];
  };
  const [from, to] = second.map(place);
  const end = dot(minus(first[1], first[0]), way);
  return from[1] < 10 && to[1] < 10 && Math.min(end, Math.max(from[0], to[0])) - Math.max(0, Math.min(from[0], to[0])) > 2;
}

function angleMark(first, second, step) {
  const ways = [first, second].map(([from, to]) => unit(minus(to, from)));
  const area = ways[0][0] * ways[1][1] - ways[0][1] * ways[1][0];
  if (Math.abs(area) < 1e-6) return { path: '', at: middle(first[0], second[0]) };
  const gap = minus(second[0], first[0]);
  const corner = plus(first[0], ways[0], (gap[0] * ways[1][1] - gap[1] * ways[1][0]) / area);
  const radius = 34 + 24 * step;
  const half = unit([ways[0][0] + ways[1][0], ways[0][1] + ways[1][1]]);
  const [a, b] = ways.map((way) => plus(corner, way, radius));
  return {
    path: `${line(corner, plus(corner, ways[0], radius + 6))} ${line(corner, plus(corner, ways[1], radius + 6))} M${a} A${radius},${radius} 0 0 ${area > 0 ? 1 : 0} ${b}`,
    at: plus(corner, half, radius + 16),
  };
}

// 값이 있는 조건 하나의 { path: 치수선, at: 이름표의 자리 }.
// shape: { point(이름), ends(선의 이름), circle(이름) → { center, points }, origin, across, upward }. step이 크면 도형에서 더 멀리 둔다.
export function ruleMark(rule, shape, away, step) {
  const [first, second] = rule.of;
  switch (rule.rule) {
    case 'length': {
      const [from, to] = shape.ends(first);
      return spanMark(from, to, unit(minus(to, from)), away, step);
    }
    case 'x_distance':
      return spanMark(shape.point(first), shape.point(second), shape.across, away, step);
    case 'y_distance':
      return spanMark(shape.point(first), shape.point(second), shape.upward, away, step);
    case 'x':
      return spanMark(shape.origin, shape.point(first), shape.across, away, step);
    case 'y':
      return spanMark(shape.origin, shape.point(first), shape.upward, away, step);
    case 'radius':
    case 'diameter': {
      const { center, points } = shape.circle(first);
      const rim = points[Math.round(points.length / 8) % points.length];
      const way = unit(minus(rim, center));
      const start = rule.rule === 'radius' ? center : plus(center, way, -Math.hypot(...minus(rim, center)));
      const end = plus(rim, way, 18 + 24 * step);
      return { path: line(start, end), at: plus(end, way, 12) };
    }
    case 'angle':
      return angleMark(shape.ends(first), shape.ends(second), step);
    default: {
      const from = shape.point(first);
      const ends = shape.ends(second);
      if (!ends) return spanMark(from, shape.point(second), unit(minus(shape.point(second), from)), away, step);
      const way = unit(minus(ends[1], ends[0]));
      const foot = plus(ends[0], way, dot(way, minus(from, ends[0])));
      return spanMark(from, foot, unit(minus(foot, from)), away, step);
    }
  }
}

// 점에서 이어진 선분들까지의 거리
export function distanceTo(points, at) {
  let least = Infinity;
  for (let index = 1; index < points.length; index += 1) {
    const [from, to] = [points[index - 1], points[index]];
    const way = minus(to, from);
    const size = dot(way, way) || 1;
    const part = Math.min(1, Math.max(0, dot(minus(at, from), way) / size));
    least = Math.min(least, Math.hypot(...minus(at, plus(from, way, part))));
  }
  return least;
}

export { line };
