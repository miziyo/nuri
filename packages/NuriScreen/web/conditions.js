// 케이스의 고정, 하중, 열 조건, 유체가 드나드는 곳을 읽어, 어느 면인지와 화면에 쓸 글을 만든다.

import { short } from './dom.js';
import { profileRange } from './time_profile.js';

export const AXES = ['x', 'y', 'z'];
const dot = (a, b) => a.reduce((sum, value, axis) => sum + value * b[axis], 0);
const size = (vector) => Math.hypot(...vector);

// 입체가 여럿인 형상 (조립품)인지.
export const isAssemblyShape = (shape) => (shape?.shapes.length ?? 0) > 1 || Boolean(shape?.shapes.some(({ faces }) => new Set(faces.map((face) => face.solid)).size > 1));

// 조건 하나가 고른 면: [{ shape, number }]. 면을 찾지 못하면 빈 목록이다.
export function facesOf(app, entry) {
  const shapes = app.shape?.shapes ?? [];
  const named = shapes.findIndex((shape) => shape.name === `part ${entry.part}`);
  const index = named < 0 ? 0 : named, shape = shapes[index];
  if (!shape) return [];
  const pick = (test) => shape.faces.filter(test).map((face) => ({ shape: index, number: face.number }));
  if (Array.isArray(entry.faces)) return pick((face) => entry.faces.some((wanted) => wanted === face.number || (face.name && wanted === face.name)));
  if (entry.region) return []; // 도형으로 고른 표면은 면 번호로 나타낼 수 없다.
  if (entry.face === undefined && entry.axis === undefined) return pick(() => true); // 자리를 적지 않은 열 조건은 모든 표면이다.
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
  if (entry.region) return `${part}도형 안의 표면`;
  if (entry.face === undefined && entry.axis === undefined) return `${part}모든 면`;
  if (entry.face) return `${part}${entry.face[0]} 방향의 ${entry.face.endsWith('min') ? '작은' : '큰'} 쪽 끝${region}`;
  return `${part}${entry.axis} = ${short(entry.value * 1000)} mm${region}`;
}

export const forceText = (newton) => (Math.abs(newton) >= 1000 ? `${short(newton / 1000)} kN` : `${short(newton)} N`);
export const pressureText = (pascal) => (Math.abs(pascal) >= 1e4 ? `${short(pascal / 1e6)} MPa` : `${short(pascal)} Pa`);

// 흔들기 해석에서 흔들리지 않는 하중은 앞에 "일정한"을 붙인다.
export const loadText = (entry) => `${entry.steady ? '일정한 ' : ''}${loadAmount(entry)}`;

function loadAmount(entry) {
  if (Array.isArray(entry.force)) return `힘 ${forceText(size(entry.force))}`;
  if (Array.isArray(entry.traction)) return `면적당 힘 ${pressureText(size(entry.traction))}`;
  return typeof entry.pressure !== 'number' ? '하중' : entry.pressure < 0 ? `당김 ${pressureText(-entry.pressure)}` : `누름 ${pressureText(entry.pressure)}`;
}

export const KELVIN = 273.15; // 0 °C
// 시간의 단위: [이름, 초]
export const TIME_UNITS = [['초', 1], ['분', 60], ['시간', 3600]];
export const timeUnitOf = (seconds) => TIME_UNITS[seconds >= 7200 ? 2 : seconds >= 120 ? 1 : 0];
export const timeText = (seconds) => { const [name, size] = timeUnitOf(seconds); return `${short(seconds / size)}${name}`; };
export const temperatureText = (kelvin) => `${short(kelvin - KELVIN)} °C`;

export function heatText(entry) {
  if (entry.time_profile) {
    const isHeat = entry.kind === 'heat_flux', [low, high] = profileRange(entry.time_profile, isHeat ? entry.flux ?? 0 : 1), offset = isHeat ? 0 : KELVIN;
    const range = `${[...new Set([short(low - offset), short(high - offset)])].join('~')} ${isHeat ? 'W/m²' : '°C'} (시간에 따라)`;
    return entry.kind === 'convection' && typeof entry.h === 'number' ? `${range}, ${short(entry.h)} W/m²K` : range;
  }
  if (entry.kind === 'temperature') return typeof entry.temperature === 'number' ? temperatureText(entry.temperature) : '온도';
  if (entry.kind === 'heat_flux') return typeof entry.flux === 'number' ? `${short(entry.flux)} W/m²` : '열';
  return typeof entry.ambient === 'number' && typeof entry.h === 'number' ? `${temperatureText(entry.ambient)}, ${short(entry.h)} W/m²K` : '식음';
}

export const LITER_PER_MINUTE = 1e-3 / 60; // m³/s

export function flowText(entry) {
  if (entry.time_profile) {
    const isInflow = entry.type === 'inflow', isRate = typeof entry.flow_rate === 'number';
    const range = profileRange(entry.time_profile, isInflow ? entry.flow_rate ?? entry.velocity : entry.pressure ?? 0);
    const texts = range.map((value) => (isInflow ? short(isRate ? value / LITER_PER_MINUTE : value) : pressureText(value)));
    return `${isInflow ? '' : '압력 '}${[...new Set(texts)].join('~')}${isInflow ? (isRate ? ' L/min' : ' m/s') : ''} (시간에 따라)`;
  }
  if (entry.type !== 'inflow') return `압력 ${pressureText(entry.pressure ?? 0)}`;
  if (typeof entry.flow_rate === 'number') return `${short(entry.flow_rate / LITER_PER_MINUTE)} L/min`;
  return typeof entry.velocity === 'number' ? `${short(entry.velocity)} m/s` : '들어옴';
}

const list = (value) => (Array.isArray(value) ? value.filter((entry) => entry && typeof entry === 'object') : []);
export const fixedOf = (app) => list(app.case.data?.fixed);
export const loadsOf = (app) => list(app.case.data?.load);
export const boundariesOf = (app) => (app.case.solver.startsWith('heat3d_') ? list(app.case.data?.boundary) : []);

// 형상 안쪽의 흐름을 푸는 케이스인지. 솔버 flow3d는 바깥 흐름과 자유 수면도 풀고, 그 케이스의 조건은 다르다.
export const isInternalFlow = (app) => app.case.solver === 'flow3d' && app.case.check?.variant === 'internal';
export const portsOf = (app) => (isInternalFlow(app) ? list(app.case.data?.port) : []);

// 조건이 고른 면 가운데 지금 형상에 없는 것. CAD에서 작업을 지우거나 STEP을 바꾸면 생긴다.
export function lostFaces(app) {
  const entries = [...fixedOf(app), ...loadsOf(app), ...boundariesOf(app), ...portsOf(app)].filter((entry) => Array.isArray(entry.faces));
  return [...new Set(entries.flatMap((entry) => entry.faces.filter((face) => !facesOf(app, { part: entry.part, faces: [face] }).length)))];
}

// 3D에 보일 색과 이름표.
export function conditionMarks(app) {
  const colors = new Map(), labels = [];
  const mark = (entry, color, text, arrowOf) => facesOf(app, entry).forEach((place, order) => {
    const face = app.face(place), key = `${place.shape}:${place.number}`;
    if (!colors.has(key)) colors.set(key, color); // 면 하나에 조건이 겹치면 앞의 것을 쓴다.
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
  const HEAT_COLORS = { temperature: '--face-fixed', heat_flux: '--face-load', convection: '--face-cooled' };
  for (const entry of boundariesOf(app)) {
    const isFlux = entry.kind === 'heat_flux' && entry.flux;
    mark(entry, HEAT_COLORS[entry.kind] ?? '--face-fixed', heatText(entry), (face) => (isFlux && face.normal ? face.normal.map((value) => -Math.sign(entry.flux) * value) : null));
  }
  for (const entry of portsOf(app)) {
    const inward = entry.type === 'inflow' ? -1 : 1;
    mark(entry, inward < 0 ? '--face-load' : '--face-fixed', `${entry.name ?? ''} ${flowText(entry)}`.trim(), (face) => face.normal?.map((value) => inward * value) ?? null);
  }
  return { colors, labels };
}

// 고른 면이 모두 한 방향을 보는 평면이면 그 바깥 방향.
export function commonNormal(faces) {
  const normal = faces[0]?.normal;
  return normal && faces.every((face) => face.normal && dot(face.normal, normal) > 1 - 1e-6) ? normal : null;
}
