// 면의 종류와 값을 사람이 읽는 글로 바꾼다. 오목한 원기둥은 구멍일 수도, 둥글게 깎은 안쪽 모서리일 수도 있다.

import { short } from './dom.js';

const KINDS = { plane: '평면', cylinder: '원기둥', cone: '원뿔', sphere: '구', torus: '원환', spline: '자유 곡면', revolution: '회전면', extrusion: '밀어낸 면', offset: '띄운 면', curved: '굽은 면' };

export const kindText = (face) => (face.is_hole ? '오목한 원기둥' : KINDS[face.kind] ?? face.kind) + (face.radius_m ? ` R${short(face.radius_m * 1000)}` : '');
export const areaText = (face) => `${short(face.area_m2 * 1e6)} mm²`;
export const pointText = (point) => `${point.map((value) => short(value * 1000)).join(', ')} mm`;
export const directionText = (direction) => direction.map((value) => short(Math.abs(value) < 1e-9 ? 0 : value, 3)).join(', ');
