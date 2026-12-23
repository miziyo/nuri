// 케이스의 고정과 하중을 읽어, 어느 면인지와 화면에 쓸 글을 만든다.

import { short } from './dom.js';

export const AXES = ['x', 'y', 'z'];
const dot = (a, b) => a.reduce((sum, value, axis) => sum + value * b[axis], 0);
const size = (vector) => Math.hypot(...vector);

// 조건 하나가 고른 면: [{ shape, number }]. 면을 찾지 못하면 빈 목록이다.
export function facesOf(app, entry) {
  const shapes = app.shape?.shapes ?? [];
  const named = shapes.findIndex((shape) => shape.name === `part ${entry.part}`);
  const index = named < 0 ? 0 : named, shape = shapes[index];
  if (!shape) return [];
  const pick = (test) => shape.faces.filter(test).map((face) => ({ shape: index, number: face.number }));
  if (Array.isArray(entry.faces)) return pick((face) => entry.faces.some((wanted) => wanted === face.number || (face.name && wanted === face.name)));
  let axis, value;
  if (typeof entry.face === 'string') {
    axis = AXES.indexOf(entry.face[0]);
    value = (entry.face.endsWith('min') ? shape.lower_m : shape.upper_m)[axis];
  } else {
    [axis, value] = [AXES.indexOf(entry.axis), entry.value];
  }
  const near = 1e-6 * size(shape.size_m);
  return axis < 0 ? [] : pick((face) => face.kind === 'plane' && Math.abs(Math.abs(face.normal[axis]) - 1) < 1e-6 && Math.abs(face.center_m[axis] - value) < near);
}

export function facesText(entry) {
  const part = entry.part ? `${entry.part}: ` : '', region = entry.region_min ? ' (일부 구역)' : '';
  if (Array.isArray(entry.faces)) return part + entry.faces.map((face) => (typeof face === 'number' ? `면 ${face}` : face)).join(', ');
  if (entry.face) return `${part}${entry.face[0]} 방향의 ${entry.face.endsWith('min') ? '작은' : '큰'} 쪽 끝${region}`;
  return `${part}${entry.axis} = ${short(entry.value * 1000)} mm${region}`;
}

export const forceText = (newton) => (Math.abs(newton) >= 1000 ? `${short(newton / 1000)} kN` : `${short(newton)} N`);
export const pressureText = (pascal) => (Math.abs(pascal) >= 1e4 ? `${short(pascal / 1e6)} MPa` : `${short(pascal)} Pa`);

export function loadText(entry) {
  if (Array.isArray(entry.force)) return `힘 ${forceText(size(entry.force))}`;
  if (Array.isArray(entry.traction)) return `면적당 힘 ${pressureText(size(entry.traction))}`;
  return typeof entry.pressure !== 'number' ? '하중' : entry.pressure < 0 ? `당김 ${pressureText(-entry.pressure)}` : `누름 ${pressureText(entry.pressure)}`;
}

const list = (value) => (Array.isArray(value) ? value.filter((entry) => entry && typeof entry === 'object') : []);
export const fixedOf = (app) => list(app.case.data?.fixed);
export const loadsOf = (app) => list(app.case.data?.load);

// 3D에 보일 색과 이름표.
export function conditionMarks(app) {
  const colors = new Map(), labels = [];
  const mark = (entry, color, text, arrowOf) => facesOf(app, entry).forEach((place, order) => {
    const face = app.face(place), key = `${place.shape}:${place.number}`;
    colors.set(key, color);
    const arrow = arrowOf(face);
    // 면마다 화살표를 그리고, 글은 첫 면에만 쓴다.
    if (arrow || order === 0) labels.push({ point: face.center_m, direction: face.normal, text: order === 0 ? text : '', key, arrow, color });
  });
  for (const entry of fixedOf(app)) {
    const held = entry.components ?? AXES;
    mark(entry, '--face-fixed', held.length === 3 ? '고정' : `고정 ${held.join(', ')}`, () => null);
  }
  for (const entry of loadsOf(app)) {
    const vector = entry.force ?? entry.traction;
    mark(entry, '--face-load', loadText(entry), (face) => {
      if (Array.isArray(vector)) return size(vector) ? vector.map((value) => value / size(vector)) : null;
      return face.normal && entry.pressure ? face.normal.map((value) => -Math.sign(entry.pressure) * value) : null;
    });
  }
  return { colors, labels };
}

// 고른 면이 모두 한 방향을 보는 평면이면 그 바깥 방향.
export function commonNormal(faces) {
  const normal = faces[0]?.normal;
  return normal && faces.every((face) => face.normal && dot(face.normal, normal) > 1 - 1e-6) ? normal : null;
}
