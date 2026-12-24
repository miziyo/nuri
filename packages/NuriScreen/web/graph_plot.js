// 시간 그래프를 그린다. 가로 축은 시간이 기본이고, 진동수처럼 다른 값일 수도 있다 (axis). 단위가 다른 선은 위아래로 나누고 시간 축은 함께 쓴다. 축이 둘인 그래프는 만들지 않는다.
// 점이 많으면 화면의 세로줄 하나마다 처음, 최소, 최대, 마지막 점만 그린다. 그래서 뾰족한 값이 사라지지 않는다.
// 선 하나는 { name, unit, slot, times, values }이다. times와 values는 Float64Array이고, 값이 없는 곳은 NaN이다.

import { make } from './dom.js';

export const COLOR_COUNT = 8;
const DASHES = [[], [7, 4], [2, 3], [10, 3, 2, 3]]; // 아홉째 선부터는 색을 다시 쓰고 선의 모양을 바꾼다.
export const SERIES_LIMIT = COLOR_COUNT * DASHES.length;
export const colorName = (slot) => `--plot-${(slot % COLOR_COUNT) + 1}`;
export const dashOf = (slot) => DASHES[Math.floor(slot / COLOR_COUNT) % DASHES.length];

const LOWEST_PLOT = 48; // 그래프 하나의 가장 작은 높이 (px)
const PREFIXES = { '-15': 'f', '-12': 'p', '-9': 'n', '-6': 'µ', '-3': 'm', 0: '', 3: 'k', 6: 'M', 9: 'G', 12: 'T' };
// 앞에 k나 m을 붙여도 되는 단위. m²의 앞에 붙이면 뜻이 달라지므로 거듭제곱은 뺀다.
const PREFIXABLE = /^(?:Pa|Hz|Wb|VA|Ohm|ohm|rad|[VAWNJmsΩFHgKSTC])(?![A-Za-z0-9²³⁻^])/;
const ONLY_SMALL = /^[sK](?![A-Za-z])/; // ks와 kK는 쓰지 않는다.

const exponentOf = (value) => (value > 0 && Number.isFinite(value) ? Math.floor(Math.log10(value) + 1e-12) : 0);

// 가장 큰 값이 magnitude인 수를 읽기 좋게 나누는 수와, 그때의 단위.
function scaleFor(magnitude, unit) {
  if (!(magnitude > 0) || (magnitude >= 0.1 && magnitude < 1e4)) return { scale: 1, unit };
  let power = Math.floor(exponentOf(magnitude) / 3) * 3;
  if (PREFIXABLE.test(unit)) {
    power = Math.min(Math.max(power, -15), ONLY_SMALL.test(unit) ? 0 : 12);
    return { scale: 10 ** power, unit: PREFIXES[power] + unit };
  }
  return magnitude < 1e6 && magnitude >= 1e-3 ? { scale: 1, unit } : { scale: 10 ** power, unit: `×10${raised(power)}${unit ? ` ${unit}` : ''}` };
}

const raised = (power) => String(power).replace(/[-\d]/g, (letter) => '⁻⁰¹²³⁴⁵⁶⁷⁸⁹'['-0123456789'.indexOf(letter)]);
const isolate = (value, digits) => String(Number(value.toPrecision(digits)));

// 값 하나를 SI 접두어를 붙여 쓴다: 0.0047, 'F' -> '4.7 mF'
export function siText(value, unit = '', digits = 5) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '–';
  const { scale, unit: shown } = PREFIXABLE.test(unit) ? scaleFor(Math.abs(value), unit) : { scale: 1, unit };
  return `${isolate(value / scale, digits)}${shown ? ` ${shown}` : ''}`;
}

function firstFrom(times, wanted) { // times[i] >= wanted인 첫 i
  let low = 0, high = times.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (times[middle] < wanted) low = middle + 1; else high = middle;
  }
  return low;
}

function nearest(times, wanted) {
  const after = firstFrom(times, wanted);
  if (after === 0) return times.length ? 0 : -1;
  return after === times.length || wanted - times[after - 1] <= times[after] - wanted ? after - 1 : after;
}

export function valueAt(series, time) {
  const index = nearest(series.times, time);
  return index < 0 ? NaN : series.values[index];
}

// 눈금을 1, 2, 5의 배수에 둔다. 많아도 count개이고, count가 2보다 크면 적어도 둘은 되게 한다.
function ticksOf(low, high, count) {
  const base = 10 ** Math.floor(Math.log10((high - low) / count));
  const countOf = (size) => Math.floor(high / size + 1e-9) - Math.ceil(low / size - 1e-9) + 1;
  const step = [1, 2, 5, 10, 20].map((part) => part * base).find((size) => countOf(size) <= count) ?? 50 * base;
  const decimals = Math.min(Math.max(0, -Math.floor(Math.log10(step) + 1e-9)), 15);
  const ticks = [];
  for (let number = Math.ceil(low / step - 1e-9); number * step <= high + step * 1e-9 && ticks.length < 50; number++) ticks.push({ value: number * step, text: (number * step || 0).toFixed(decimals) });
  return ticks;
}

// 로그 축의 눈금. low와 high는 값의 상용로그다. 좁으면 1, 2, 5의 배수마다, 넓으면 10의 거듭제곱마다 둔다.
function logTicksOf(low, high, count) {
  const steps = [[1, 2, 5], [1, 3], [1]].find((parts) => (high - low) * parts.length <= count) ?? [1];
  const skip = steps.length > 1 ? 1 : Math.max(1, Math.ceil((high - low) / count)), ticks = [];
  for (let power = Math.floor(low); power <= high; power++) {
    if (power % skip) continue;
    for (const part of steps) {
      const value = power + Math.log10(part);
      if (value >= low && value <= high) ticks.push({ value, text: power < -4 || power > 5 ? `${part === 1 ? '' : `${part}×`}10${raised(power)}` : String(Number((part * 10 ** power).toPrecision(1))) });
    }
  }
  return ticks;
}
const LOG_RANGE = 8; // 로그 축에서는 가장 큰 값의 10⁻⁸보다 작은 값까지 보이지 않는다.

export class TimePlot {
  // axis: { name, unit, isLog }. isLog이면 두 축이 모두 로그이고, 선의 times와 values에는 상용로그를 준다.
  // cursorMoved(시간 또는 null): 십자선이 움직였을 때. zoomed(확대했는지): 보는 범위가 바뀌었을 때
  constructor({ cursorMoved = () => {}, zoomed = () => {}, axis = { name: '시간', unit: 's' } } = {}) {
    Object.assign(this, { cursorMoved, zoomed, axis, series: [], groups: [], full: null, range: null, cursor: null, drag: null });
    this.base = make('canvas', { className: 'plot-base' });
    this.over = make('canvas', { className: 'plot-over' });
    this.sheet = make('div', { className: 'plot-sheet' }, this.base, this.over);
    this.foot = make('canvas', { className: 'plot-foot' });
    this.element = make('div', { className: 'time-plot', tabIndex: 0, role: 'application', 'aria-roledescription': `${axis.name} 그래프`,
      'aria-label': `${axis.name} 그래프. 왼쪽, 오른쪽 화살표로 십자선을 옮기고, 더하기와 빼기로 확대하고, 0으로 처음 범위를 봅니다.` }, this.sheet, this.foot);
    this.over.addEventListener('pointerdown', (event) => this.startDrag(event));
    this.over.addEventListener('pointermove', (event) => { if (!this.drag) this.setCursor(this.timeAt(event)); });
    this.over.addEventListener('pointerleave', () => { if (!this.drag) this.setCursor(null); });
    this.over.addEventListener('dblclick', () => this.resetZoom());
    this.element.addEventListener('keydown', (event) => this.key(event));
    new ResizeObserver(() => this.redraw()).observe(this.element);
    // 색을 바꾸면 다시 그린다. 사용자의 theme.css는 늦게 읽히므로 링크의 load도 본다.
    document.head.addEventListener('load', () => this.redraw(), true);
    new MutationObserver(() => this.redraw()).observe(document.documentElement, { attributes: true, attributeFilter: ['style', 'class', 'data-theme'] });
  }

  setSeries(series) {
    this.series = series;
    const units = [...new Set(series.map((one) => one.unit))];
    this.groups = units.map((unit) => ({ unit, series: series.filter((one) => one.unit === unit) }));
    let low = Infinity, high = -Infinity;
    for (const { times } of series) if (times.length) { low = Math.min(low, times[0]); high = Math.max(high, times.at(-1)); }
    const full = low <= high ? (low < high ? [low, high] : [low - 0.5, high + 0.5]) : null;
    if (String(full) !== String(this.full)) {
      this.full = full;
      this.range = full;
      this.cursor = null;
      this.zoomed(false);
    }
    this.redraw();
  }

  get isZoomed() { return Boolean(this.full) && (this.range[0] !== this.full[0] || this.range[1] !== this.full[1]); }

  setRange(low, high) {
    if (!this.full) return;
    const [first, last] = this.full, smallest = Math.max((last - first) * 1e-7, Math.max(Math.abs(first), Math.abs(last)) * 1e-12);
    let span = Math.min(Math.max(high - low, smallest), last - first);
    if (span > (last - first) * 0.9999) span = last - first;
    const start = Math.min(Math.max((low + high - span) / 2, first), last - span);
    this.range = span === last - first ? this.full : [start, start + span];
    this.redraw();
    this.zoomed(this.isZoomed);
  }

  resetZoom() { if (this.full) this.setRange(...this.full); }

  // ---- 그리기 ----

  redraw() {
    this.waiting ??= requestAnimationFrame(() => { this.waiting = null; this.draw(); });
  }

  draw() {
    const width = this.element.clientWidth, seen = this.element.clientHeight;
    if (!width || !seen) return;
    const style = getComputedStyle(this.element), color = (name) => style.getPropertyValue(name).trim();
    const size = Math.max(9, Math.round(parseFloat(style.fontSize) * 0.82));
    this.look = { size, font: `${size}px ${style.fontFamily}`, text: color('--text'), weak: color('--text-weak'), line: color('--line'), panel: color('--panel'), accent: color('--accent'),
      series: Array.from({ length: COLOR_COUNT }, (_, slot) => color(colorName(slot))) };
    const head = size + 10, foot = size + 10, count = Math.max(this.groups.length, 1);
    const each = Math.max((seen - foot) / count, LOWEST_PLOT + head);
    const height = Math.floor(each * count);
    this.sheet.style.height = `${height}px`;
    const context = this.prepare(this.base, width, height);
    this.prepare(this.over, width, height);
    this.prepare(this.foot, width, foot);
    this.boxes = [];
    if (!this.full) return;
    context.font = this.look.font;
    const plots = this.groups.map((group) => this.scaleGroup(group, each - head));
    const left = Math.ceil(Math.max(...plots.flatMap((plot) => plot.ticks.map((tick) => context.measureText(tick.text).width)), 20)) + 10;
    this.area = { left, right: Math.max(width - 12, left + 20), width, height, foot };
    const times = this.times = this.timeTicks();
    plots.forEach((plot, index) => {
      const top = index * each + head, bottom = (index + 1) * each - 4;
      const box = { ...plot, top, bottom, y: (value) => bottom - ((value - plot.low) / (plot.high - plot.low)) * (bottom - top) };
      this.boxes.push(box);
      this.drawFrame(context, box, times);
      context.save();
      context.beginPath();
      context.rect(left, top - 2, this.area.right - left, bottom - top + 4);
      context.clip();
      for (const one of box.series) this.drawLine(context, one, box);
      context.restore();
    });
    this.drawOver();
  }

  prepare(canvas, width, height) {
    const ratio = Math.min(devicePixelRatio || 1, 16000 / height), context = canvas.getContext('2d');
    const [across, down] = [Math.round(width * ratio), Math.round(height * ratio)];
    if (canvas.width !== across || canvas.height !== down) Object.assign(canvas, { width: across, height: down });
    Object.assign(canvas.style, { width: `${width}px`, height: `${height}px` });
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);
    return context;
  }

  // 지금 보이는 시간의 값에 세로 축을 맞춘다.
  scaleGroup(group, height) {
    let low = Infinity, high = -Infinity;
    for (const { times, values } of group.series) {
      const [from, to] = this.window(times);
      for (let index = from; index < to; index++) {
        const value = values[index];
        if (value < low) low = value;
        if (value > high) high = value;
      }
    }
    if (low > high) [low, high] = [0, 1];
    if (this.axis.isLog) {
      const room = Math.max((high - low) * 0.06, 0.1);
      [low, high] = [Math.max(low, high - LOG_RANGE) - room, high + room];
      return { ...group, low, high, ticks: logTicksOf(low, high, Math.max(3, Math.floor(height / (this.look.size * 1.9)))), title: group.unit };
    }
    const size = Math.max(Math.abs(low), Math.abs(high));
    const isFlat = high - low <= size * 1e-11;
    const room = isFlat ? (size ? size * 0.1 : 1) : (high - low) * 0.06; // 변하지 않는 값은 가운데에 둔다.
    [low, high] = [low - room, high + room];
    const { scale, unit } = scaleFor(size, group.unit);
    const ticks = ticksOf(low / scale, high / scale, Math.max(3, Math.floor(height / (this.look.size * 1.9)))).map((tick) => ({ ...tick, value: tick.value * scale }));
    return { ...group, low, high, ticks, title: unit || '단위 없음' };
  }

  // 보이는 점의 번호 [from, to). 양쪽으로 하나씩 더 넣어 선이 끊기지 않게 한다.
  window(times) { return [Math.max(0, firstFrom(times, this.range[0]) - 1), Math.min(times.length, firstFrom(times, this.range[1] + Number.EPSILON * Math.abs(this.range[1])) + 1)]; }

  x(time) { return this.area.left + ((time - this.range[0]) / (this.range[1] - this.range[0])) * (this.area.right - this.area.left); }

  timeAt(event) {
    if (!this.full || !this.area) return null;
    const part = (event.clientX - this.over.getBoundingClientRect().left - this.area.left) / (this.area.right - this.area.left);
    return this.range[0] + Math.min(Math.max(part, 0), 1) * (this.range[1] - this.range[0]);
  }

  timeTicks() {
    if (this.axis.isLog) return { unit: this.axis.unit, ticks: logTicksOf(...this.range, Math.max(2, Math.floor((this.area.right - this.area.left) / 45))) };
    const [low, high] = this.range, { scale, unit } = scaleFor(Math.max(Math.abs(low), Math.abs(high)), this.axis.unit);
    const ticks = ticksOf(low / scale, high / scale, Math.max(2, Math.floor((this.area.right - this.area.left) / 90)));
    return { unit, ticks: ticks.map((tick) => ({ ...tick, value: tick.value * scale })) };
  }

  drawFrame(context, box, times) {
    const { left, right } = this.area, { line, weak, text } = this.look;
    Object.assign(context, { strokeStyle: line, lineWidth: 1, textBaseline: 'middle', textAlign: 'right', fillStyle: weak });
    context.setLineDash([]);
    context.globalAlpha = 0.55;
    context.beginPath();
    for (const tick of box.ticks) { const y = Math.round(box.y(tick.value)) + 0.5; context.moveTo(left, y); context.lineTo(right, y); }
    for (const tick of times.ticks) { const x = Math.round(this.x(tick.value)) + 0.5; context.moveTo(x, box.top); context.lineTo(x, box.bottom); }
    context.stroke();
    context.globalAlpha = 1;
    context.beginPath();
    context.moveTo(left, Math.round(box.bottom) + 0.5);
    context.lineTo(right, Math.round(box.bottom) + 0.5);
    context.stroke();
    for (const tick of box.ticks) context.fillText(tick.text, left - 6, box.y(tick.value));
    Object.assign(context, { textAlign: 'left', textBaseline: 'alphabetic', fillStyle: text });
    context.fillText(box.title, 4, box.top - 9);
  }

  // 시간 축은 그래프가 많아 스크롤할 때도 늘 아래에 보인다.
  drawTimes({ ticks, unit }) {
    const context = this.foot.getContext('2d'), y = 4;
    context.clearRect(0, 0, this.area.width, this.area.foot);
    context.font = this.look.font;
    Object.assign(context, { textBaseline: 'top', fillStyle: this.look.weak });
    const unitText = `${this.axis.name} (${unit})`, unitLeft = this.area.right - context.measureText(unitText).width;
    for (const tick of ticks) {
      const half = context.measureText(tick.text).width / 2, x = Math.max(this.x(tick.value), half + 2);
      context.textAlign = 'center';
      if (x + half < unitLeft - 8) context.fillText(tick.text, x, y);
    }
    context.textAlign = 'left';
    context.fillText(unitText, unitLeft, y);
  }

  drawLine(context, { times, values, slot }, box) {
    const [from, to] = this.window(times), color = this.look.series[slot % COLOR_COUNT];
    Object.assign(context, { strokeStyle: color, fillStyle: color, lineWidth: 2, lineJoin: 'round', lineCap: 'butt' });
    context.setLineDash(dashOf(slot));
    const lonely = []; // 앞뒤에 값이 없는 점은 선이 되지 않으므로 동그라미로 그린다.
    let run = 0, lastX = 0, lastY = 0;
    const point = (index) => {
      lastX = this.x(times[index]);
      lastY = box.y(values[index]);
      if (run++) context.lineTo(lastX, lastY); else context.moveTo(lastX, lastY);
    };
    const stop = () => { if (run === 1) lonely.push([lastX, lastY]); run = 0; };
    context.beginPath();
    if (to - from <= 3 * (this.area.right - this.area.left)) {
      for (let index = from; index < to; index++) if (Number.isNaN(values[index])) stop(); else point(index);
    } else {
      for (let index = from; index < to;) {
        if (Number.isNaN(values[index])) { stop(); index++; continue; }
        const column = Math.floor(this.x(times[index])), first = index;
        let low = index, high = index, last = index;
        while (++index < to && !Number.isNaN(values[index]) && Math.floor(this.x(times[index])) === column) {
          if (values[index] < values[low]) low = index;
          if (values[index] > values[high]) high = index;
          last = index;
        }
        const kept = [first, Math.min(low, high), Math.max(low, high), last];
        kept.forEach((place, order) => { if (!order || place !== kept[order - 1]) point(place); });
      }
    }
    stop();
    context.stroke();
    context.setLineDash([]);
    for (const [x, y] of lonely) { context.beginPath(); context.arc(x, y, 4, 0, 2 * Math.PI); context.fill(); }
  }

  drawOver() {
    const context = this.over.getContext('2d'), { width, height } = this.area ?? {};
    if (!this.boxes?.length) return;
    context.clearRect(0, 0, width, height);
    this.drawTimes(this.times);
    const top = this.boxes[0].top, bottom = this.boxes.at(-1).bottom;
    if (this.drag?.now !== undefined) {
      const [from, to] = [this.x(this.drag.from), this.x(this.drag.now)].sort((a, b) => a - b);
      Object.assign(context, { fillStyle: this.look.accent, globalAlpha: 0.18 });
      context.fillRect(from, top, to - from, bottom - top);
      context.globalAlpha = 1;
    }
    if (this.cursor === null || this.cursor < this.range[0] || this.cursor > this.range[1]) return;
    const x = this.x(this.cursor);
    Object.assign(context, { strokeStyle: this.look.weak, lineWidth: 1 });
    context.beginPath();
    context.moveTo(Math.round(x) + 0.5, top);
    context.lineTo(Math.round(x) + 0.5, bottom);
    context.stroke();
    for (const box of this.boxes) {
      for (const one of box.series) {
        const index = nearest(one.times, this.cursor), value = one.values[index];
        if (index < 0 || Number.isNaN(value)) continue;
        context.beginPath();
        context.arc(this.x(one.times[index]), box.y(value), 4, 0, 2 * Math.PI);
        Object.assign(context, { fillStyle: this.look.series[one.slot % COLOR_COUNT], strokeStyle: this.look.panel, lineWidth: 2 });
        context.stroke();
        context.fill();
      }
    }
    this.drawMoment(x);
  }

  // 십자선의 시간을 시간 축 위에 쓴다.
  drawMoment(x) {
    const context = this.foot.getContext('2d'), { left, right, foot } = this.area;
    const text = siText(this.axis.isLog ? 10 ** this.cursor : this.cursor, this.axis.unit), wide = context.measureText(text).width + 10;
    const start = Math.min(Math.max(x - wide / 2, left - 4), right - wide);
    Object.assign(context, { fillStyle: this.look.text, textAlign: 'left', textBaseline: 'top' });
    context.fillRect(start, 0, wide, foot);
    context.fillStyle = this.look.panel;
    context.fillText(text, start + 5, 4);
  }

  // ---- 십자선과 확대 ----

  // 십자선은 가장 가까운 계산 시점에 붙는다.
  setCursor(time) {
    const guide = this.guide();
    const next = time === null || !guide ? null : guide.times[nearest(guide.times, time)];
    if (next === this.cursor) return;
    this.cursor = next;
    this.drawOver();
    this.cursorMoved(next);
  }

  guide() { return this.series.reduce((best, one) => (one.times.length > (best?.times.length ?? 0) ? one : best), null); }

  startDrag(event) {
    if (event.button !== 0 || !this.full) return;
    this.element.focus({ preventScroll: true });
    const from = event.clientX;
    this.drag = { from: this.timeAt(event) };
    this.over.setPointerCapture(event.pointerId);
    const move = (at) => {
      this.setCursor(this.timeAt(at));
      this.drag.now = Math.abs(at.clientX - from) > 5 ? this.timeAt(at) : undefined;
      this.drawOver();
    };
    const end = (at) => {
      this.over.removeEventListener('pointermove', move);
      this.over.removeEventListener('pointerup', end);
      this.over.removeEventListener('pointercancel', end);
      this.stopDrag = null;
      const { from: start, now } = this.drag;
      this.drag = null;
      if (at?.type === 'pointerup' && now !== undefined) this.setRange(Math.min(start, now), Math.max(start, now));
      else this.drawOver();
    };
    this.stopDrag = end;
    this.over.addEventListener('pointermove', move);
    this.over.addEventListener('pointerup', end);
    this.over.addEventListener('pointercancel', end);
  }

  key(event) {
    if (!this.full || !this.area || event.ctrlKey || event.metaKey || event.altKey) return;
    const [low, high] = this.range, { times } = this.guide();
    const step = (sign) => {
      const [from, to] = this.window(times);
      const size = Math.max(1, Math.round((to - from) / (this.area.right - this.area.left))) * (event.shiftKey ? 20 : 1);
      const index = this.cursor === null ? (sign > 0 ? from : to - 1) : nearest(times, this.cursor) + sign * size;
      const time = times[Math.min(Math.max(index, 0), times.length - 1)];
      if (time < low || time > high) this.setRange(time - (high - low) / 2, time + (high - low) / 2);
      this.setCursor(time);
    };
    const zoom = (part) => {
      const middle = this.cursor ?? (low + high) / 2;
      this.setRange(middle - (middle - low) * part, middle + (high - middle) * part);
    };
    const actions = { ArrowLeft: () => step(-1), ArrowRight: () => step(1), Home: () => this.setCursor(low), End: () => this.setCursor(high),
      '+': () => zoom(0.5), '=': () => zoom(0.5), '-': () => zoom(2), 0: () => this.resetZoom(), Escape: () => (this.stopDrag ? this.stopDrag() : this.setCursor(null)) };
    if (!actions[event.key]) return;
    event.preventDefault();
    event.stopPropagation(); // 그림의 화살표 키와 섞이지 않게 한다.
    actions[event.key]();
  }
}
