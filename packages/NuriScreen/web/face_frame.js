// 평면 위에 그릴 때의 가로와 세로. 형상 엔진 (open_cascade_worker.py의 Frame)과 조작 shape_inspect가 같은 약속을 쓴다.

import { DIRECTIONS, axesOf } from './view3d.js';

const AXIS_ALIGNED = 1 - 1e-9;
const UNITS = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const PLANES = { xy: [0, 1, 'top'], xz: [0, 2, 'front'], yz: [1, 2, 'right'] };
// 법선의 축마다 (− 쪽, + 쪽)에서 곧게 보는 방향
const FACE_LOOKS = [['left', 'right'], ['front', 'back'], ['bottom', 'top']];

export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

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
