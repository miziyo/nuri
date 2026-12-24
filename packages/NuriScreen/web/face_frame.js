// 평면 위에 그릴 때의 가로와 세로. 형상 엔진 (open_cascade_worker.py의 Frame)과 조작 shape_inspect가 같은 약속을 쓴다.

import { DIRECTIONS, axesOf } from './view3d.js';

const AXIS_ALIGNED = 1 - 1e-9;
const UNITS = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const PLANES = { xy: [0, 1, 'top'], xz: [0, 2, 'front'], yz: [1, 2, 'right'] };
// 법선의 축마다 (− 쪽, + 쪽)에서 곧게 보는 방향
const FACE_LOOKS = [['left', 'right'], ['front', 'back'], ['bottom', 'top']];

export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// { across, up: 가로와 세로의 방향, look: 곧게 보는 화면의 세 축 }
export function planeFrame(plane) {
  const [across, up, direction] = PLANES[plane] ?? PLANES.xy;
  return { across: UNITS[across], up: UNITS[up], look: axesOf(DIRECTIONS[direction]) };
}

// 법선이 축에 나란하면 나머지 두 축이 가로와 세로다. 비스듬하면 가로는 수평이고 세로는 비탈을 올라간다.
export function faceFrame(normal) {
  const sizes = normal.map(Math.abs);
  const axis = sizes.indexOf(Math.max(...sizes));
  if (sizes[axis] >= AXIS_ALIGNED) {
    const [across, up] = UNITS.filter((_, other) => other !== axis);
    return { across, up, look: axesOf(DIRECTIONS[FACE_LOOKS[axis][normal[axis] > 0 ? 1 : 0]]) };
  }
  const level = Math.hypot(normal[0], normal[1]);
  const across = [-normal[1] / level, normal[0] / level, 0];
  const up = [-normal[2] * across[1], normal[2] * across[0], level];
  return { across, up, look: { right: across, up, back: normal } };
}

// axis 둘레로 angle_deg만큼 돌린다 (오른손 방향).
function turned(way, axis, angle_deg) {
  const unit = UNITS['xyz'.indexOf(axis)], [sine, cosine] = [Math.sin, Math.cos].map((wave) => wave((angle_deg * Math.PI) / 180));
  const side = cross(unit, way);
  return way.map((value, index) => value * cosine + side[index] * sine + unit[index] * dot(unit, way) * (1 - cosine));
}

// 세 점을 지나는 평면: 원점은 첫 점, 가로는 둘째 점 쪽, 세로는 셋째 점이 있는 쪽이다. 형상 엔진의 Frame.through와 같다.
function pointsFrame([first, second, third]) {
  const unit = (way) => way.map((value) => value / Math.hypot(...way));
  const across = unit(second.map((value, axis) => value - first[axis]));
  const outward = unit(cross(across, third.map((value, axis) => value - first[axis])));
  const up = cross(outward, across);
  return { across, up, outward, look: { right: across, up, back: outward }, origin: first.map((value) => value / 1000) };
}

// 스케치를 놓을 자리: planeFrame이나 faceFrame에 outward (바깥 방향)와 origin (좌표가 0, 0인 점, m)을 더한 것.
// place는 { plane, offset_mm }이나 { face }이고, face는 면의 이름이나 기준 평면의 id다. 지금 형상에 없는 면이면 null이다.
export function placeFrame(app, { plane, offset_mm = 0, face }) {
  const base = face && app.model.read?.planes?.find((entry) => entry.id === face);
  if (!base) {
    const found = face && app.shape?.shapes[0]?.faces.find((entry) => entry.name === face);
    if (face && !found?.normal) return null;
    const frame = found ? faceFrame(found.normal) : planeFrame(plane);
    const outward = found?.normal ?? [0, 1, 2].map((axis) => 1 - Math.abs(frame.across[axis]) - Math.abs(frame.up[axis]));
    const height = found ? dot(found.normal, found.center_m) : offset_mm / 1000;
    return { ...frame, outward, origin: outward.map((value) => height * value) };
  }
  // 기준 평면: 처음 자리에서 바깥으로 띄운 뒤에 축 둘레로 돌린다. 형상 엔진의 plane과 같은 순서다.
  const start = base.points_mm.length ? pointsFrame(base.points_mm) : placeFrame(app, base);
  if (!start) return null;
  const origin = start.origin.map((value, axis) => value + (base.lift_mm / 1000) * start.outward[axis]);
  if (!base.axis) return { ...start, origin };
  const turn = (way) => turned(way, base.axis, base.angle_deg);
  const center = base.through_mm.map((value) => value / 1000);
  return {
    across: turn(start.across), up: turn(start.up), outward: turn(start.outward),
    look: Object.fromEntries(Object.entries(start.look).map(([name, way]) => [name, turn(way)])),
    origin: turn(origin.map((value, axis) => value - center[axis])).map((value, axis) => value + center[axis]),
  };
}
