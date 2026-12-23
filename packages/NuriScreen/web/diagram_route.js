// 선의 길을 찾는다: 격자 위에서 블록을 피하고, 덜 꺾이고, 다른 선과 겹치지 않는 길 (A* 찾기).
// 한 절점에 단자가 여럿이면 앞에 그은 선의 가장 가까운 점에 이어 가지를 만든다.

import { GRID } from './diagram_shape.js';

const WAYS = [[1, 0], [0, 1], [-1, 0], [0, -1]];
const TURN_COST = 2.5, OVERLAP_COST = 12, CROSSING_COST = 1.5, TEXT_COST = 4, MARGIN = 6; // 격자 칸
const LARGEST_AREA = 250000; // 이보다 넓으면 곧은 꺾은선으로 잇는다.

class Heap {
  items = [];
  push(cost, value) {
    const { items } = this;
    let at = items.push([cost, value]) - 1;
    while (at > 0) {
      const above = (at - 1) >> 1;
      if (items[above][0] <= items[at][0]) break;
      [items[above], items[at]] = [items[at], items[above]];
      at = above;
    }
  }
  pop() {
    const { items } = this, top = items[0], last = items.pop();
    if (items.length) {
      items[0] = last;
      for (let at = 0; ;) {
        let least = at;
        for (const child of [2 * at + 1, 2 * at + 2]) if (child < items.length && items[child][0] < items[least][0]) least = child;
        if (least === at) break;
        [items[least], items[at]] = [items[at], items[least]];
        at = least;
      }
    }
    return top;
  }
}

// boxes: 지나갈 수 없는 곳 [{ left, top, right, bottom }] (px). texts: 이름처럼 되도록 비켜 갈 곳 (같은 꼴). nets: [{ id, ends: [{ x, y, out }] }].
// 돌려주는 값: Map id -> [[점, 점, …], …] (꺾은선의 목록, px)
export function routeAll(boxes, nets, texts = []) {
  const points = nets.flatMap((net) => net.ends);
  const routes = new Map();
  if (!points.length) return routes;
  const cell = (value) => Math.round(value / GRID);
  const xs = [...points.map((point) => point.x), ...[...boxes, ...texts].flatMap((box) => [box.left, box.right])].map(cell);
  const ys = [...points.map((point) => point.y), ...[...boxes, ...texts].flatMap((box) => [box.top, box.bottom])].map(cell);
  const low = (list) => list.reduce((a, b) => Math.min(a, b)) - MARGIN, high = (list) => list.reduce((a, b) => Math.max(a, b)) + MARGIN;
  const left = low(xs), top = low(ys), width = high(xs) - left + 1, height = high(ys) - top + 1;
  const isLarge = width * height > LARGEST_AREA;
  const at = (x, y) => (y - top) * width + x - left;
  const blocked = isLarge ? null : new Uint8Array(width * height);
  const used = isLarge ? null : [new Uint8Array(width * height), new Uint8Array(width * height)]; // 가로와 세로로 지나는 선
  const written = isLarge ? null : new Uint8Array(width * height);
  const corners = isLarge ? null : new Uint8Array(width * height); // 단자, 꺾인 점
  if (!isLarge) {
    const fill = (map, box) => { for (let y = cell(box.top); y <= cell(box.bottom); y++) for (let x = cell(box.left); x <= cell(box.right); x++) map[at(x, y)] = 1; };
    for (const box of boxes) fill(blocked, box);
    for (const box of texts) fill(written, box);
    for (const point of points) corners[at(cell(point.x), cell(point.y))] = 1;
  }

  // 단자 end에서 목표 (Map 칸 번호 -> 들어갈 수 있는 방향의 목록 또는 null)까지의 길. 칸 좌표의 목록이다.
  function find(end, goals) {
    const start = [cell(end.x), cell(end.y)], first = WAYS.findIndex(([x, y]) => x === end.out[0] && y === end.out[1]);
    const spots = [...goals.keys()].map((index) => [index % width + left, Math.floor(index / width) + top]);
    const guess = (x, y) => (spots.length > 40 ? 0 : spots.reduce((best, [gx, gy]) => Math.min(best, Math.abs(gx - x) + Math.abs(gy - y)), Infinity));
    const costs = new Map(), from = new Map(), queue = new Heap();
    const begin = at(...start) * 4 + first;
    costs.set(begin, 0);
    queue.push(guess(...start), begin);
    const done = new Set();
    while (queue.items.length) {
      const [, state] = queue.pop();
      if (done.has(state)) continue;
      done.add(state);
      const index = state >> 2, way = state & 3, x = index % width + left, y = Math.floor(index / width) + top;
      if (state !== begin && goals.has(index)) {
        const allowed = goals.get(index);
        if (!allowed || allowed.includes(way)) {
          const path = [];
          for (let step = state; step !== undefined; step = from.get(step)) path.unshift([(step >> 2) % width + left, Math.floor((step >> 2) / width) + top]);
          return path;
        }
      }
      for (let next = 0; next < 4; next++) {
        if (next === (way + 2) % 4 || (state === begin && next !== first)) continue;
        const nx = x + WAYS[next][0], ny = y + WAYS[next][1];
        if (nx < left || ny < top || nx >= left + width || ny >= top + height) continue;
        const to = at(nx, ny), isGoal = goals.has(to);
        if (blocked[to] && !isGoal) continue;
        const lies = next % 2; // 0: 가로, 1: 세로
        let cost = costs.get(state) + 1 + (next === way ? 0 : TURN_COST);
        if (!isGoal) cost += (used[lies][to] ? OVERLAP_COST : 0) + (used[1 - lies][to] ? CROSSING_COST : 0) + (corners[to] ? OVERLAP_COST : 0) + (written[to] ? TEXT_COST : 0);
        const key = to * 4 + next;
        if (cost < (costs.get(key) ?? Infinity)) {
          costs.set(key, cost);
          from.set(key, state);
          queue.push(cost + guess(nx, ny), key);
        }
      }
    }
    return null;
  }

  // 길을 찾지 못하면 가운데에서 꺾는다.
  function plain(a, b) {
    const middle = Math.round((a[0] + b[0]) / 2);
    return [a, [middle, a[1]], [middle, b[1]], b];
  }

  function corner(path) {
    return path.filter((point, index) => index === 0 || index === path.length - 1
      || (path[index - 1][0] === point[0]) !== (point[0] === path[index + 1][0]) || (path[index - 1][1] === point[1]) !== (point[1] === path[index + 1][1]));
  }

  const span = (net) => { const a = net.ends[0], b = net.ends.at(-1); return Math.abs(a.x - b.x) + Math.abs(a.y - b.y); };
  for (const net of [...nets].sort((a, b) => span(a) - span(b))) {
    const ends = net.ends.map((end) => ({ end, x: cell(end.x), y: cell(end.y) }));
    const tree = [], lines = []; // tree: 이미 이은 칸
    const pending = ends.slice(1);
    const opposite = (out) => [WAYS.findIndex(([x, y]) => x === -out[0] && y === -out[1])];
    const goals = new Map(isLarge ? [] : [[at(ends[0].x, ends[0].y), opposite(ends[0].end.out)]]);
    tree.push([ends[0].x, ends[0].y]);
    while (pending.length) {
      const distance = (one) => tree.reduce((best, [x, y]) => Math.min(best, Math.abs(x - one.x) + Math.abs(y - one.y)), Infinity);
      pending.sort((a, b) => distance(b) - distance(a));
      const next = pending.pop();
      const near = tree.reduce((best, spot) => (Math.abs(spot[0] - next.x) + Math.abs(spot[1] - next.y) < Math.abs(best[0] - next.x) + Math.abs(best[1] - next.y) ? spot : best));
      const path = (!isLarge && find(next.end, goals)) || plain([next.x, next.y], near);
      if (!isLarge) {
        path.forEach(([x, y], index) => {
          const isEnd = index === 0;
          goals.set(at(x, y), isEnd ? opposite(next.end.out) : null);
        });
      }
      tree.push(...path);
      lines.push(corner(path).map(([x, y]) => [x * GRID, y * GRID]));
    }
    if (!isLarge) {
      for (const line of lines) {
        line.forEach(([x, y]) => { corners[at(cell(x), cell(y))] = 1; });
        for (let index = 1; index < line.length; index++) {
          const [ax, ay] = line[index - 1].map(cell), [bx, by] = line[index].map(cell), lies = ax === bx ? 1 : 0;
          for (let x = Math.min(ax, bx); x <= Math.max(ax, bx); x++) for (let y = Math.min(ay, by); y <= Math.max(ay, by); y++) used[lies][at(x, y)] = 1;
        }
      }
    }
    routes.set(net.id, lines);
  }
  return routes;
}
