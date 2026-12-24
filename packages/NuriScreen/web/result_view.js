// 3D에 그린 풀이 결과: 응력, 변위, 온도, 유체의 속도와 압력의 색, 자른 면, 키워 그린 변형, 진동 모양의 움직임, 색 막대, 가장 큰 자리의 이름표.

import { call } from './operations.js';
import { make, short } from './dom.js';
import { KELVIN, timeText } from './conditions.js';
import { cutParts, gridsOf, outlineOf, sectionArrays } from './section.js';
import { readArrays } from './view3d.js';
import { ResultPoints, sectionPoint, surfacePoint } from './result_points.js';

// 이름: [제목, 화면의 단위, 단위의 크기, 화면의 0에 해당하는 값]
const FIELDS = { von_mises: ['응력 (von Mises)', 'MPa', 1e6, 0], combined_von_mises: ['일정한 하중과 합친 응력 (von Mises)', 'MPa', 1e6, 0], displacement: ['변위', 'mm', 1e-3, 0], contact_pressure: ['접촉 압력', 'MPa', 1e6, 0], temperature: ['온도', '°C', 1, KELVIN], plastic_strain: ['영구 변형률', '%', 0.01, 0], plastic_strain_inside: ['단면의 영구 변형률', '%', 0.01, 0],
  von_mises_inside: ['단면의 응력 (von Mises)', 'MPa', 1e6, 0], combined_von_mises_inside: ['단면의 합친 응력 (von Mises)', 'MPa', 1e6, 0], displacement_inside: ['단면의 변위', 'mm', 1e-3, 0], temperature_inside: ['단면의 온도', '°C', 1, KELVIN],
  // 불규칙한 진동
  peak_von_mises: ['일정한 응력 + 흔들리는 응력의 3σ', 'MPa', 1e6, 0], rms_von_mises: ['흔들리는 응력의 1σ', 'MPa', 1e6, 0], rms_displacement: ['변위의 1σ', 'mm', 1e-3, 0],
  peak_von_mises_inside: ['단면의 일정한 응력 + 흔들리는 응력의 3σ', 'MPa', 1e6, 0], rms_von_mises_inside: ['단면의 흔들리는 응력의 1σ', 'MPa', 1e6, 0], rms_displacement_inside: ['단면의 변위의 1σ', 'mm', 1e-3, 0],
  speed: ['단면의 속도', 'm/s', 1, 0], pressure: ['단면의 압력', 'Pa', 1, 0], wall_pressure: ['벽의 압력', 'Pa', 1, 0] };
const SECTION_FIELDS = ['peak_von_mises_inside', 'rms_von_mises_inside', 'rms_displacement_inside', 'speed', 'pressure', 'von_mises_inside', 'combined_von_mises_inside', 'displacement_inside', 'temperature_inside', 'plastic_strain_inside']; // 3D 표본을 잘라서 그리는 값
const MODE = ['움직임 (가장 큰 곳이 1)', '', 1, 0]; // mode_1, mode_2, …: 진동 모양. 크기에는 뜻이 없다.
const plainName = (name) => name.replace(/_inside$/, ''); // 단면과 표면이 함께 쓰는 값의 이름
const largestOf = (name) => (plainName(name) === 'combined_von_mises' ? 'combined_max_von_mises' : `max_${plainName(name)}`); // 가장 큰 값의 이름
const isTemperature = (name) => plainName(name) === 'temperature';
const isMode = (name) => name?.startsWith('mode_');
const SWING_MS = 1600; // 화면에서 한 번 흔들리는 시간. 실제 진동은 눈으로 볼 수 없게 빠르다.
const SEEN_SHARE = 0.05; // 처음에 가장 큰 변위를 형상 크기의 이 비율로 보인다.
// 1, 2, 5, 10, 20, 50 … 가운데 값보다 크지 않은 것.
const rounded = (value) => { const power = 10 ** Math.floor(Math.log10(value)); return power * [5, 2, 1].find((step) => step * power <= value * (1 + 1e-9)); };

export class ResultView {
  constructor(app, container) {
    this.app = app;
    this.legend = make('div', { className: 'legend', hidden: true });
    container.append(this.legend);
    this.points = new ResultPoints(); // 누른 점과 그 자리의 값
    this.hide();
  }

  // 지금 그린 값과 함께 보일 움직임. 온도와 자른 면에는 없다.
  get travel() {
    const { arrays } = this.loaded ?? {};
    if (this.isSection || !arrays) return null;
    return isMode(this.name) ? arrays[this.name] : arrays[`${this.name}_motion`] ?? arrays.displacement; // 응력이 가장 큰 진동수가 변위와 다르면 움직임도 다르다.
  }

  // 흔들리는 하중의 응답이면 지금 그린 값의 진동수 (Hz).
  get frequency() { return this.loaded?.fields.find((entry) => entry.name === this.name)?.frequency_Hz ?? null; }

  // 움직여 볼 수 있는 값인지: 진동 모양과 흔들리는 하중의 응답.
  get isMoving() { return this.isMode || ((this.frequency !== null || this.isRandom) && this.canSwell); }

  // 불규칙한 진동의 값인지. 가장 크게 흔들리는 모양으로 움직인다.
  get isRandom() { return Boolean(this.loaded?.fields.find((entry) => entry.name === this.name)?.is_swinging); }

  get canSwell() { return Boolean(this.travel); }

  // 시간에 따라 변하는 값이면 시각의 목록 (s).
  get times() { return this.loaded?.times_s ?? null; }

  get isLastTime() { return !this.times || this.moment === this.times.length - 1; }

  get isMode() { return isMode(this.name); }

  get isSection() { return SECTION_FIELDS.includes(this.name); }

  isSectionField(name) { return SECTION_FIELDS.includes(name); }

  get isShown() { return Boolean(this.shown); }

  // result: result_read의 답. 그릴 값이 없는 실행이면 이유를 알리고 false를 준다.
  async show(result, name) {
    const turn = this.turn = (this.turn ?? 0) + 1, path = this.app.target;
    if (this.loaded?.run_id !== result.run_id) {
      const field = await call('result_field', { run_id: result.run_id });
      const reply = await fetch(`/runs/${field.run_id}.bin`);
      if (!reply.ok) throw new Error('결과의 표면 값을 읽지 못했습니다.');
      const buffer = await reply.arrayBuffer();
      if (turn !== this.turn || path !== this.app.target) return false;
      const arrays = readArrays(field.arrays, buffer);
      // 같은 케이스를 다시 풀면 자른 자리를 지킨다.
      if (field.volume && this.sectionPath !== path) [this.section, this.sectionPath] = [{ axis: field.volume.axis - 1, place: field.volume.place_m }, path];
      this.loaded = { ...field, arrays, outline: field.volume ? outlineOf(arrays, field.volume, field.origin_m) : null };
      this.moment = field.times_s ? field.times_s.length - 1 : 0;
      const largest = field.fields.find((entry) => entry.name === 'displacement' || entry.name === 'rms_displacement')?.limit ?? 0;
      const seen_m = SEEN_SHARE * 2 * this.app.view.reach;
      this.automaticSwell = isMode(name) ? seen_m : largest > 0 ? Math.max(rounded(seen_m / largest), 1) : 1;
      this.swell = this.automaticSwell;
      if (this.pointsPath !== path) this.points.clear();
      this.pointsPath = path;
      await this.points.renew(result.run_id);
      if (turn !== this.turn || path !== this.app.target) return false;
    }
    if (!this.loaded.fields.some((entry) => entry.name === name)) throw new Error('이 실행의 결과에는 이 값이 없습니다. 다시 풀면 나옵니다.');
    // 다른 모양으로 바꿔도 멈춘 것은 멈춘 대로 둔다. 처음에는 움직인다 (움직임을 줄이라고 정한 기기는 빼고).
    const moves = this.isShown && this.isMoving ? this.isSwinging : !matchMedia('(prefers-reduced-motion: reduce)').matches;
    this.shown = result;
    this.name = name;
    this.draw();
    this.swing(this.isMoving && moves);
    return true;
  }

  hide() {
    this.turn = (this.turn ?? 0) + 1;
    this.swing(false);
    this.shown = null;
    this.labels = [];
    this.legend.hidden = true;
    this.app.view?.setResult(null);
  }

  // 형상이 있는 범위. 끝에서는 자른 면이 비므로 조금 안쪽까지만 쓴다.
  sectionRange(axis) {
    const grids = gridsOf(this.loaded.volume), first = Math.min(...grids.map(({ lower_m: lower, spacing_m: spacing }) => lower[axis] + spacing));
    const last = this.app.view.box[1][axis], inset = 1e-3 * (last - first);
    return [first + inset, Math.min(last, Math.max(...grids.map(({ lower_m: lower, spacing_m: spacing, counts }) => lower[axis] + (counts[axis] - 1) * spacing))) - inset];
  }

  // 자른 면에 있는 점인지. 표본의 간격만큼은 떨어져도 된다.
  isOnSection(point) {
    const { axis, place } = this.section;
    return Math.abs(point[axis] - place) <= Math.max(...gridsOf(this.loaded.volume).map((grid) => grid.spacing_m));
  }

  setSection(axis, place) {
    this.section = { axis, place };
    this.draw();
  }

  // 몇 번째 시각의 값을 그릴지 정한다.
  setMoment(moment) {
    this.moment = moment;
    this.draw();
  }

  setSwell(swell) {
    this.swell = swell;
    this.app.view.setSwell(swell);
  }

  // 진동 모양이나 흔들리는 부품을 앞뒤로 흔든다. false면 가장 크게 움직인 모양에서 멈춘다.
  swing(isOn) {
    cancelAnimationFrame(this.frame);
    this.isSwinging = isOn;
    if (!isOn) return this.app.view?.setSwell(this.swell);
    const began = performance.now();
    const move = (now) => {
      this.app.view.setSwell(this.swell * Math.cos(2 * Math.PI * (now - began) / SWING_MS));
      this.frame = requestAnimationFrame(move);
    };
    move(began);
  }

  valuesOf(name) {
    const { arrays } = this.loaded, stored = arrays[name], everyTime = arrays[`${name}_times`];
    if (everyTime) return everyTime.subarray(this.moment * stored.length, (this.moment + 1) * stored.length); // 시각마다의 값을 차례로 이은 배열이다.
    if (plainName(name) !== 'displacement' && !isMode(name)) return stored;
    return Float32Array.from({ length: stored.length / 3 }, (_, at) => Math.hypot(stored[3 * at], stored[3 * at + 1], stored[3 * at + 2]));
  }

  // 점에서 가장 가까운 꼭짓점의 변위. 이름표가 변형된 형상을 따라가게 한다.
  moveAt(point) {
    const { arrays: { positions }, origin_m: origin } = this.loaded, { travel } = this;
    if (!travel) return [0, 0, 0];
    let best = Infinity, found = 0;
    for (let at = 0; at < positions.length; at += 3) {
      const far = Math.hypot(positions[at] + origin[0] - point[0], positions[at + 1] + origin[1] - point[1], positions[at + 2] + origin[2] - point[2]);
      if (far < best) [best, found] = [far, at];
    }
    return [...travel.subarray(found, found + 3)];
  }

  // 3D를 눌렀을 때: 그 자리의 값을 읽어 이름표를 단다. 결과를 보고 있지 않으면 false를 준다.
  pick([x, y]) {
    if (!this.isShown) return false;
    const { view } = this.app, { loaded, isSection } = this;
    const point = isSection ? sectionPoint(view, this.section, x, y)
      : surfacePoint(view, { ...loaded.arrays, displacement: this.travel }, loaded.origin_m, view.result.swell, x, y);
    if (point) this.points.add(loaded.run_id, point, isSection, this.name).then((isAdded) => isAdded && this.pointsChanged(), (error) => this.app.fail(error));
    return true;
  }

  pointsChanged() {
    if (this.isShown) this.draw();
    this.app.tell('points');
  }

  // 누른 점의 값 하나를 글로 준다. 이 점에 없는 값이면 null이다.
  pointText(entry, name) {
    const found = entry.values[name], [, unit, scale, zero] = isMode(name) ? MODE : FIELDS[name];
    if (!found) return null;
    if (found.value === null) return '값이 없음';
    return `${short(((found.history?.[this.moment] ?? found.value) - zero) / scale, this.digitsOf(name, 4))}${unit ? ` ${unit}` : ''}${found.message ? ' (판정에서 뺀 자리)' : ''}`;
  }

  // 차이가 작은 값도 서로 다르게 보이는 자릿수.
  digitsOf(name, least) {
    const described = this.loaded.fields.find((entry) => entry.name === name), { lowest = 0, limit: highest } = described, [, , scale, zero] = isMode(name) ? MODE : FIELDS[name];
    if (!lowest) return least;
    const limit = highest - lowest > (isTemperature(name) ? 1e-3 : 0) ? highest - lowest : 1, shownValue = (value) => (value - zero) / scale;
    return Math.min(least + Math.max(0, Math.ceil(Math.log10(Math.max(Math.abs(shownValue(lowest)), Math.abs(shownValue(highest)), limit) / limit))), described.base === undefined ? 7 : 14);
  }

  // 지금 그린 값을 보일 점의 이름표. 자른 면을 볼 때는 그 면 위의 점만 보인다.
  pointLabels() {
    const { name } = this;
    const isSeen = ({ point, isInside }) => isInside === this.isSection && (!isInside || this.isOnSection(point));
    return this.points.list.map((entry, at) => ({ entry, at })).filter(({ entry }) => isSeen(entry)).map(({ entry, at }) => ({ point: entry.point, isPin: true,
      move: entry.isInside ? undefined : this.isRandom || `${name}_motion` in this.loaded.arrays ? this.moveAt(entry.point) : entry.values[isMode(name) ? name : 'displacement']?.vector, text: `점 ${at + 1}: ${this.pointText(entry, name) ?? '값이 없음'}` }));
  }

  spotText({ name, value }, unit, shownValue) {
    if (name.startsWith('excluded_')) return '판정에서 뺀 자리';
    return `${name.startsWith('min_') ? '최소' : '최대'} ${short(shownValue(value))} ${unit}`;
  }

  // 지금 시각에 그린 값의 가장 높은 자리와 낮은 자리. values는 lowest를 뺀 값이고, 음수면 값이 없다.
  spotsNow({ positions, triangles }, values, lowest) {
    let high = -1, low = -1;
    for (const at of triangles) { // 자른 면의 배열에는 테두리 선만 쓰는 꼭짓점도 있다.
      if (values[at] < 0) continue;
      if (high < 0 || values[at] > values[high]) high = at;
      if (low < 0 || values[at] < values[low]) low = at;
    }
    const { origin_m: origin } = this.loaded, spot = (name, at) => ({ name, value: values[at] + lowest, location_m: origin.map((value, axis) => value + positions[3 * at + axis]) });
    return high < 0 || values[high] - values[low] < (isTemperature(this.name) ? 1e-3 : 0) ? [] : [spot('max_value', high), spot('min_value', low)];
  }

  // 그릴 표면이나 단면: { arrays, values }.
  meshOf(name) {
    const { loaded } = this;
    if (!this.isSection) return { arrays: { ...loaded.arrays, displacement: this.travel }, values: this.valuesOf(name) };
    const { axis, place } = this.section;
    return sectionArrays(cutParts(loaded.volume, loaded.arrays.wall_distance, this.valuesOf(name), axis, place, loaded.origin_m), loaded.outline, axis);
  }

  draw() {
    const { loaded, name, shown } = this, [title, unit, scale, zero] = isMode(name) ? MODE : FIELDS[name];
    const { lowest = 0, limit: highest, base } = loaded.fields.find((entry) => entry.name === name);
    // 온도가 고르면 풀이의 끝자리 오차를 색으로 보이지 않는다.
    const limit = highest - lowest > (isTemperature(name) ? 1e-3 : 0) ? highest - lowest : 1;
    const { arrays, values: raw } = this.meshOf(name), isFluid = base !== undefined || name === 'speed';
    // 색은 막대의 처음 값에서 잰다. 유체의 압력은 base를 빼고 저장한 값이다. 0보다 작은 값은 잰 값이 없다는 뜻이다. 유체의 압력은 0보다 작을 수 있고, 값이 없는 자리가 없다.
    const values = isFluid ? raw.map((value) => Math.min(Math.max(value - (lowest - (base ?? 0)), 0), limit))
      : this.isSection ? raw.map((value) => Math.max(value - lowest, 0)) // 표본을 이은 값은 0보다 조금 작을 수 있다.
      : lowest ? raw.map((value) => (value < 0 ? -1 : Math.max(value - lowest, 0))) : raw;
    this.app.view.setResult({ arrays, origin_m: loaded.origin_m, values, limit, swell: this.swell });
    const hasOver = values.some((value) => value > limit * 1.01);
    const shownValue = (value) => (value - zero) / scale;
    const digits = this.digitsOf(name, 3); // 온도 차이가 작아도 눈금이 서로 다르게 보인다.
    const spots = this.times ? this.spotsNow(arrays, values, lowest).filter((entry) => !isFluid || (name === 'speed' && entry.name.startsWith('max_'))) : shown.quantities.filter((entry) => entry.location_m && (entry.name === largestOf(name) || entry.name === `min_${plainName(name)}` || (plainName(name).endsWith('von_mises') && entry.name.startsWith('excluded_von_mises')))
      && (!this.isSection || this.isOnSection(entry.location_m)));
    this.labels = spots.map((entry) => ({ point: entry.location_m, move: this.moveAt(entry.location_m), text: this.spotText(entry, unit, shownValue) })).concat(this.pointLabels());
    this.legend.replaceChildren(make('strong', {}, title), ...(this.times ? [make('span', { className: 'weak' }, timeText(this.times[this.moment]))] : []), ...(this.frequency === null ? [] : [make('span', { className: 'weak' }, `${short(this.frequency, 4)} Hz로 흔들 때`)]), make('span', { className: 'ramp' }),
      make('span', { className: 'ticks' }, ...[1, 0.75, 0.5, 0.25, 0].map((share) => make('span', {}, `${short(shownValue(lowest + share * limit), digits)}${share === 1 ? ` ${unit}` : ''}`))),
      ...(hasOver ? [make('span', { className: 'over' }), make('span', {}, '판정에서 뺀 자리')] : []),
      ...(values.some((value) => value < 0) ? [make('span', { className: 'missing' }), make('span', {}, name === 'contact_pressure' ? '맞닿지 않은 면' : '값이 없음 (지운 특징)')] : []));
    this.legend.hidden = false;
    this.app.showLabels();
  }
}
