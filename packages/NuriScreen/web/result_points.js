// 결과를 그린 3D에서 누른 점: 화면의 자리에서 형상의 점을 찾고, 그 자리의 값을 읽어 둔다.
// 값은 조작 result_probe가 준다. 에이전트가 같은 자리를 물으면 같은 값이 나온다.

import { call } from './operations.js';

const LARGEST_PROBE_COUNT = 200; // result_probe가 한 번에 받는 점의 수
const dot = (one, other) => one[0] * other[0] + one[1] * other[1] + one[2] * other[2];

// 화면의 (x, y)에 보이는 표면의 점을, 변형하기 전의 좌표 (m)로 준다. 표면이 없으면 null이다.
// arrays: 표면의 배열 (positions, triangles, displacement). swell: 지금 변형을 키운 배수.
export function surfacePoint(view, { positions, triangles, displacement: travel }, origin, swell, x, y) {
  const { right, up, back } = view.axesNow, eye = view.placeAt(x, y).map((value, axis) => value - origin[axis]);
  const count = positions.length / 3, across = new Float64Array(count), high = new Float64Array(count), near = new Float64Array(count);
  for (let vertex = 0; vertex < count; vertex++) {
    const place = [0, 1, 2].map((axis) => positions[3 * vertex + axis] + (travel ? swell * travel[3 * vertex + axis] : 0) - eye[axis]);
    [across[vertex], high[vertex], near[vertex]] = [dot(right, place), dot(up, place), dot(back, place)];
  }
  let best = -Infinity, found = null;
  for (let at = 0; at < triangles.length; at += 3) {
    const [a, b, c] = [triangles[at], triangles[at + 1], triangles[at + 2]];
    // 화면에서 본 삼각형 안의 몫. 세 몫이 모두 0 이상이면 누른 점을 덮는다.
    const [forA, forB, forC] = [across[b] * high[c] - across[c] * high[b], across[c] * high[a] - across[a] * high[c], across[a] * high[b] - across[b] * high[a]];
    const whole = forA + forB + forC;
    if (whole === 0 || forA / whole < 0 || forB / whole < 0 || forC / whole < 0) continue;
    const shares = [forA / whole, forB / whole, forC / whole], depth = shares[0] * near[a] + shares[1] * near[b] + shares[2] * near[c];
    if (depth > best) [best, found] = [depth, { corners: [a, b, c], shares }];
  }
  return found && origin.map((value, axis) => value + found.corners.reduce((sum, vertex, at) => sum + found.shares[at] * positions[3 * vertex + axis], 0));
}

// 화면의 (x, y)에서 자른 평면 (axis에 수직, 자리 place)의 점. 평면을 옆에서 보면 null이다.
export function sectionPoint(view, { axis, place }, x, y) {
  const { back } = view.axesNow, eye = view.placeAt(x, y);
  if (Math.abs(back[axis]) < 1e-3) return null;
  const far = (place - eye[axis]) / back[axis];
  return eye.map((value, other) => (other === axis ? place : value + far * back[other]));
}

export class ResultPoints {
  constructor() { this.clear(); }

  clear() {
    this.list = []; // { point (m), isInside: 유체 안의 점인지, values: 이름마다의 값 }
    this.turn = (this.turn ?? 0) + 1;
  }

  // 점을 더한다. 그 자리에 값 needed가 없으면 (유체 밖, 형상 밖) 더하지 않고 false를 준다.
  async add(runId, point, isInside, needed) {
    const turn = this.turn, [entry] = await this.read(runId, [{ point, isInside }]);
    if (turn !== this.turn || !(needed in entry.values)) return false;
    this.list.push(entry);
    return true;
  }

  remove(entry) { this.list = this.list.filter((other) => other !== entry); }

  // 다시 푼 결과에서 같은 자리의 값을 읽는다. 형상이 바뀌어 값이 없는 점은 뺀다.
  async renew(runId) {
    if (!this.list.length) return;
    const turn = this.turn, before = this.list;
    this.list = []; // 읽지 못하면 앞 실행의 값을 남기지 않는다.
    const renewed = await this.read(runId, before);
    if (turn !== this.turn) return;
    this.list = [...renewed.filter((entry) => Object.keys(entry.values).length), ...this.list];
  }

  async read(runId, entries) {
    const points = [];
    for (let start = 0; start < entries.length; start += LARGEST_PROBE_COUNT) {
      const asked = entries.slice(start, start + LARGEST_PROBE_COUNT).map(({ point }) => ({ point_m: point }));
      points.push(...(await call('result_probe', { run_id: runId, points: asked })).points);
    }
    return points.map((reply, at) => ({ point: entries[at].isInside ? entries[at].point : reply.surface_point_m, isInside: entries[at].isInside,
      values: Object.fromEntries(reply.values.map((value) => [value.name, value])) }));
  }
}
