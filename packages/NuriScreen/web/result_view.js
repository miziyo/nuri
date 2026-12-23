// 3D에 그린 풀이 결과: 응력이나 변위의 색, 키워 그린 변형, 색 막대, 가장 큰 자리의 이름표.

import { call } from './operations.js';
import { make, short } from './dom.js';
import { readArrays } from './view3d.js';

const FIELDS = { von_mises: ['응력 (von Mises)', 'MPa', 1e6], displacement: ['변위', 'mm', 1e-3] };
const SEEN_SHARE = 0.05; // 처음에 가장 큰 변위를 형상 크기의 이 비율로 보인다.
// 1, 2, 5, 10, 20, 50 … 가운데 값보다 크지 않은 것.
const rounded = (value) => { const power = 10 ** Math.floor(Math.log10(value)); return power * [5, 2, 1].find((step) => step * power <= value * (1 + 1e-9)); };

export class ResultView {
  constructor(app, container) {
    this.app = app;
    this.legend = make('div', { className: 'legend', hidden: true });
    container.append(this.legend);
    this.hide();
  }

  get isShown() { return Boolean(this.shown); }

  // result: result_read의 답. 그릴 값이 없는 실행이면 이유를 알리고 false를 준다.
  async show(result, name = 'von_mises') {
    const turn = this.turn = (this.turn ?? 0) + 1, path = this.app.target;
    if (this.loaded?.run_id !== result.run_id) {
      const field = await call('result_field', { run_id: result.run_id });
      const reply = await fetch(`/runs/${field.run_id}.bin`);
      if (!reply.ok) throw new Error('결과의 표면 값을 읽지 못했습니다.');
      const buffer = await reply.arrayBuffer();
      if (turn !== this.turn || path !== this.app.target) return false;
      const arrays = readArrays(field.arrays, buffer);
      this.loaded = { ...field, arrays };
      const largest = field.fields.find((entry) => entry.name === 'displacement').limit;
      this.automaticSwell = largest > 0 ? Math.max(rounded(SEEN_SHARE * 2 * this.app.view.reach / largest), 1) : 1;
      this.swell = this.automaticSwell;
    }
    this.shown = result;
    this.name = name;
    this.draw();
    return true;
  }

  hide() {
    this.turn = (this.turn ?? 0) + 1;
    this.shown = null;
    this.labels = [];
    this.legend.hidden = true;
    this.app.view?.setResult(null);
  }

  setSwell(swell) {
    this.swell = swell;
    this.app.view.setSwell(swell);
  }

  valuesOf(name) {
    const { arrays } = this.loaded;
    if (name !== 'displacement') return arrays[name];
    return Float32Array.from(arrays.vertex_face, (_, at) => Math.hypot(...arrays.displacement.subarray(3 * at, 3 * at + 3)));
  }

  // 점에서 가장 가까운 꼭짓점의 변위. 이름표가 변형된 형상을 따라가게 한다.
  moveAt(point) {
    const { arrays: { positions, displacement }, origin_m: origin } = this.loaded;
    let best = Infinity, found = 0;
    for (let at = 0; at < positions.length; at += 3) {
      const far = Math.hypot(positions[at] + origin[0] - point[0], positions[at + 1] + origin[1] - point[1], positions[at + 2] + origin[2] - point[2]);
      if (far < best) [best, found] = [far, at];
    }
    return [...displacement.subarray(found, found + 3)];
  }

  draw() {
    const { loaded, name, shown } = this, [title, unit, scale] = FIELDS[name];
    const limit = loaded.fields.find((entry) => entry.name === name).limit || 1, values = this.valuesOf(name);
    this.app.view.setResult({ arrays: loaded.arrays, origin_m: loaded.origin_m, values, limit, swell: this.swell });
    const hasOver = values.some((value) => value > limit * 1.01);
    const spots = shown.quantities.filter((entry) => entry.location_m && (entry.name === `max_${name}` || (name === 'von_mises' && entry.name.startsWith('excluded_von_mises'))));
    this.labels = spots.map((entry) => ({ point: entry.location_m, move: this.moveAt(entry.location_m), text: entry.name.startsWith('max_') ? `최대 ${short(entry.value / scale)} ${unit}` : '판정에서 뺀 자리' }));
    this.legend.replaceChildren(make('strong', {}, title), make('span', { className: 'ramp' }),
      make('span', { className: 'ticks' }, ...[1, 0.75, 0.5, 0.25, 0].map((share) => make('span', {}, `${short(share * limit / scale, 3)}${share === 1 ? ` ${unit}` : ''}`))),
      ...(hasOver ? [make('span', { className: 'over' }), make('span', {}, '판정에서 뺀 자리')] : []),
      ...(values.some((value) => value < 0) ? [make('span', { className: 'missing' }), make('span', {}, '값이 없음 (지운 특징)')] : []));
    this.legend.hidden = false;
    this.app.showLabels();
  }
}
