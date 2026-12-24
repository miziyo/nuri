// CAD 모델을 만드는 차례를 3D 보기 위에서 이끈다: 그릴 자리 고르기 → 스케치 → 돌출이나 회전.
// 조립품에서는 고른 두 면을 어떻게 맞출지 묻는다. 고를 평면과, 그려 둔 스케치의 선도 여기서 그린다. 스케치를 고치는 일은 sketch_editor.js가 한다.

import { make } from './dom.js';
import { dot, placeFrame, planeFrame } from './face_frame.js';
import { DIRECTIONS, axesOf } from './view3d.js';
import { MATE_TEXTS } from './assembly.js';

const PLANE_TEXTS = { xy: '바닥 평면 (xy)', xz: '앞 평면 (xz)', yz: '옆 평면 (yz)' };
const EMPTY_SIZE_M = 0.1; // 아무것도 없는 화면에 보일 자리의 크기
const NEAR_PX = 8;
const svg = (tag, settings) => {
  const element = document.createElementNS('http://www.w3.org/2000/svg', tag);
  Object.entries(settings).forEach(([name, value]) => element.setAttribute(name, value));
  return element;
};
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });

// 점과 선분 사이의 거리 (px)
function segmentDistance([x, y], [ax, ay], [bx, by]) {
  const length = (bx - ax) ** 2 + (by - ay) ** 2 || 1;
  const part = Math.min(1, Math.max(0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length));
  return Math.hypot(x - ax - part * (bx - ax), y - ay - part * (by - ay));
}

// 점이 볼록한 사각형 안에 있는지: 네 변의 같은 쪽에 있다.
function isInside([x, y], corners) {
  const sides = corners.map(([ax, ay], index) => {
    const [bx, by] = corners[(index + 1) % corners.length];
    return Math.sign((bx - ax) * (y - ay) - (by - ay) * (x - ax));
  });
  return sides.every((side) => side > 0) || sides.every((side) => side < 0);
}

export class ModelGuide {
  constructor(app) {
    this.app = app;
    this.view = app.view;
    this.isPicking = false; // 그릴 자리를 고르는 중
    this.lines = svg('svg', { class: 'guide-lines' });
    this.bar = make('div', { className: 'guide-bar', role: 'status', hidden: true });
    this.view.container.append(this.lines, this.bar);
    this.view.overlays.push(() => this.draw());
    for (const name of ['shape', 'model', 'feature', 'selection', 'assembly']) app.on(name, () => this.refresh());
    window.addEventListener('keydown', (event) => this.key(event));
  }

  get model() {
    return this.app.model;
  }
  get isEmpty() {
    return Boolean(this.model.read) && !this.model.features.length;
  }
  // 빈 모델에서는 묻지 않아도 그릴 자리를 고른다.
  get asksPlace() {
    return Boolean(this.model.path) && !this.app.sketch.isOpen && (this.isPicking || (this.isEmpty && !this.model.feature));
  }

  // ---- 그릴 자리 고르기 ----

  startSketch() {
    const chosen = this.app.selected.length === 1 ? this.app.face(this.app.selected[0]) : null;
    if (chosen?.normal && chosen.name) return this.place({ face: chosen.name });
    this.isPicking = true;
    this.model.choose(null);
  }

  stop() {
    this.isPicking = false;
    this.refresh();
  }

  place(values) {
    this.isPicking = false;
    this.model.startFeature('sketch', values, { drawsNow: true });
  }

  // 3D를 눌렀을 때. 여기서 쓴 누르기면 true를 돌려준다.
  pick(place, event) {
    if (!this.model.path || this.app.sketch.isOpen) return false;
    const box = this.view.container.getBoundingClientRect();
    const at = [event.clientX - box.left, event.clientY - box.top];
    if (this.asksPlace) {
      const face = place && this.app.face(place);
      if (face?.normal && face.name) this.place({ face: face.name });
      else if (face) this.app.notice('평평한 면을 누르십시오. 굽은 면에는 그릴 수 없습니다.', true);
      else {
        const isOn = (corners) => isInside(at, corners.map((point) => this.view.project(point)));
        const tilted = this.tiltedPlanes().find((entry) => isOn(entry.corners));
        const plane = Object.keys(PLANE_TEXTS).find((name) => isOn(this.planeCorners(name)));
        if (tilted) this.place({ face: tilted.id });
        else if (plane) this.place({ plane });
      }
      return true;
    }
    const near = this.shownSketches().find((sketch) =>
      sketch.curves.some((curve) => curve.some((point, index) => index && segmentDistance(at, this.view.project(curve[index - 1]), this.view.project(point)) < NEAR_PX)),
    );
    if (near) this.model.chooseFeature(near.id);
    return Boolean(near);
  }

  key(event) {
    const file = this.app.assembly.path ? this.app.assembly : this.model;
    if (!file.path || this.app.sketch.isOpen || event.target.matches?.('input, textarea, select')) return;
    const letter = event.key.toLowerCase();
    const isCommand = event.ctrlKey || event.metaKey;
    if (event.key === 'Escape' && this.isPicking) this.stop();
    else if (isCommand && (letter === 'y' || (letter === 'z' && event.shiftKey))) file.redo();
    else if (isCommand && letter === 'z') file.undo();
    else return;
    event.preventDefault();
  }

  // ---- 보이기 ----

  refresh() {
    if (!this.model.path) this.isPicking = false;
    if (this.model.read?.has_shape === false) {
      this.app.message('');
      this.frameEmpty();
    }
    this.bar.hidden = !this.fillBar();
    this.view.redraw();
  }

  // 입체가 없으면 스케치와 평면이 보이는 크기로 맞춘다.
  frameEmpty() {
    if (this.app.shape?.shapes.length || this.app.sketch.isOpen) return;
    const points = this.sketches().flatMap((sketch) => sketch.curves.flat());
    if (!points.length) points.push([0, -EMPTY_SIZE_M, 0], [EMPTY_SIZE_M, 0, EMPTY_SIZE_M]);
    const box = [Math.min, Math.max].map((choose) => [0, 1, 2].map((axis) => choose(...points.map((point) => point[axis]))));
    if (JSON.stringify(box) === JSON.stringify(this.view.box)) return;
    this.view.setBox(...box);
    this.view.look('corner');
  }

  fillMateBar() {
    const { assembly } = this.app, { names = [], text, types } = assembly.choice();
    this.bar.replaceChildren(make('strong', {}, types ? `${names.join(' ↔ ')}:` : text),
      ...(types ?? []).map((type, index) => button(MATE_TEXTS[type], () => assembly.addMate(type, names), index ? {} : { className: 'main' })),
      ...(names.length ? [button('고르기 지우기', () => this.app.select([]))] : []));
  }

  fillBar() {
    if (this.app.assembly.read && this.app.shape?.shapes.length) {
      this.fillMateBar();
      return true;
    }
    if (this.asksPlace) {
      const start = this.isEmpty ? '먼저 스케치를 그릴 평면을 누르십시오.' : '스케치를 그릴 평평한 면이나 평면을 누르십시오.';
      this.bar.replaceChildren(make('strong', {}, start),
        ...Object.entries(PLANE_TEXTS).map(([plane, text]) => button(text, () => this.place({ plane }))),
        ...this.tiltedPlanes().map(({ id }) => button(`기준 평면 ${id}`, () => this.place({ face: id }))),
        ...(this.isPicking ? [button('그만두기', () => this.stop())] : []));
      return true;
    }
    const feature = this.model.feature;
    if (feature && !feature.isNew && feature.values.type === 'sketch' && !this.app.sketch.isOpen) {
      this.bar.replaceChildren(make('strong', {}, `스케치 ${feature.id}로 할 일:`),
        button('돌출 (밀어서 3D로)', () => this.model.useSketch('extrude', feature.id), { className: 'main' }),
        button('회전 (돌려서 3D로)', () => this.model.useSketch('revolve', feature.id)),
        button('스케치 고치기', () => this.model.editSketch(feature.id)));
      return true;
    }
    return false;
  }

  // 부품이 있으면 부품의 크기에 맞춘다.
  planeCorners(plane) {
    const { across, up } = planeFrame(plane);
    const size = this.app.shape?.shapes.length ? this.view.reach * 0.8 : EMPTY_SIZE_M;
    // 처음 보는 방향에서 세 평면이 서로 가리지 않는 쪽으로 편다.
    const towards = axesOf(DIRECTIONS.corner).back.map(Math.sign);
    const along = (way, part) => way.map((value, axis) => value * towards[axis] * part * size);
    return [[0, 0], [1, 0], [1, 1], [0, 1]].map(([a, b]) => along(across, a).map((value, axis) => value + along(up, b)[axis]));
  }

  // 기준 평면 (`plane` 작업)과 그 네 모퉁이. 부품의 가운데에서 가장 가까운 자리에 부품만 한 크기로 보인다.
  tiltedPlanes() {
    const hasShape = this.app.shape?.shapes.length;
    const middle = hasShape ? this.view.box[0].map((value, axis) => (value + this.view.box[1][axis]) / 2) : [0, 0, 0];
    const half = hasShape ? this.view.reach * 0.6 : EMPTY_SIZE_M / 2;
    return (this.model.read?.planes ?? []).flatMap(({ id }) => {
      const frame = placeFrame(this.app, { face: id });
      if (!frame) return [];
      const { across, up, outward, origin } = frame;
      const height = dot(outward, middle.map((value, axis) => value - origin[axis]));
      const corners = [[-half, -half], [half, -half], [half, half], [-half, half]].map(([a, b]) => middle.map((value, axis) => value - height * outward[axis] + a * across[axis] + b * up[axis]));
      return [{ id, corners }];
    });
  }

  // 그려 둔 스케치를 3D의 점 (m)으로 바꾼다. 그린 면이 지금 형상에 없으면 뺀다.
  sketches() {
    return (this.model.read?.sketches ?? []).flatMap(({ id, plane, face: name, offset_mm: offset, curves_mm: curves }) => {
      const frame = placeFrame(this.app, name ? { face: name } : { plane, offset_mm: offset });
      if (!frame) return [];
      const { across, up, origin } = frame;
      return [{ id, curves: curves.map((curve) => curve.map(([a, b]) => origin.map((value, axis) => value + (a * across[axis] + b * up[axis]) / 1000))) }];
    });
  }

  // 입체가 된 스케치는 고를 때만 보인다.
  shownSketches() {
    const states = new Map((this.model.read?.features ?? []).map((feature) => [feature.id, feature.state]));
    const used = new Set(this.model.features.filter((feature) => states.get(feature.id) === 'on').map((feature) => feature.profile));
    return this.sketches().filter(({ id }) => !used.has(id) || id === this.model.feature?.id);
  }

  draw() {
    const pathOf = (points) => `M${points.map((point) => this.view.project(point).map((value) => value.toFixed(1))).join('L')}`;
    const elements = [];
    if (this.model.path && !this.app.sketch.isOpen) {
      const addPlane = (corners, text) => {
        const [x, y] = this.view.project(corners[0].map((value, axis) => (value + corners[2][axis]) / 2));
        const label = svg('text', { x, y, 'text-anchor': 'middle' });
        label.textContent = text;
        elements.push(svg('path', { d: `${pathOf(corners)}Z`, class: 'plane' }), label);
      };
      if (this.asksPlace) for (const [plane, text] of Object.entries(PLANE_TEXTS)) addPlane(this.planeCorners(plane), text);
      // 기준 평면은 자리를 고를 때와, 그 작업을 골랐을 때 보인다.
      for (const { id, corners } of this.tiltedPlanes()) if (this.asksPlace || id === this.model.feature?.id) addPlane(corners, id);
      for (const { id, curves } of this.shownSketches()) {
        const isChosen = id === this.model.feature?.id;
        elements.push(svg('path', { d: curves.map(pathOf).join(''), class: isChosen ? 'drawn chosen' : 'drawn', 'data-sketch': id }));
      }
    }
    this.lines.replaceChildren(...elements);
  }
}
