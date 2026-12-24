// 3D 보기 위에서 스케치를 그리고 고친다. 점의 자리는 늘 조작 sketch_solve가 정한다 (에이전트와 같은 답).
// 그리는 동안 보기는 스케치 평면을 곧게 본다. 그린 것은 take()로 가져가고, 모델 파일에는 패널 "작업 고치기"가 적는다.

import { call } from './operations.js';
import { make, short } from './dom.js';
import { errorTexts } from './built_file.js';
import { dot, faceFrame, planeFrame } from './face_frame.js';
import * as data from './sketch_data.js';
import { distanceTo, line, ruleMark, spansMeet } from './sketch_marks.js';

const TOOLS = { select: '고르기', line: '선', arc: '원호', circle: '원', rectangle: '사각형' };
const HINTS = {
  select: '점이나 선을 누르면 조건과 치수를 붙입니다. 점을 끌면 움직입니다.',
  line: ['첫 점을 누르십시오.', '다음 점을 누르십시오. 같은 점을 다시 누르면 끝납니다.'],
  arc: ['원호의 첫 점을 누르십시오.', '원호의 끝점을 누르십시오.', '원호가 지나는 점을 누르십시오.'],
  circle: ['원의 중심을 누르십시오.', '원이 지나는 점을 누르십시오.'],
  rectangle: ['한 모퉁이를 누르십시오.', '맞은편 모퉁이를 누르십시오.'],
};

const svg = (tag, settings) => {
  const element = document.createElementNS('http://www.w3.org/2000/svg', tag);
  Object.entries(settings).forEach(([name, value]) => element.setAttribute(name, value));
  return element;
};
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
// 상자의 두 모퉁이에서 여덟 모퉁이를 만든다.
const corners = ([lower, upper]) =>
  [0, 1, 2, 3, 4, 5, 6, 7].map((number) => lower.map((value, axis) => ((number >> axis) & 1 ? upper[axis] : value)));
const apart = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

export class SketchEditor {
  constructor(app) {
    this.app = app;
    this.view = app.view;
    this.drawing = make('div', { className: 'sketch', hidden: true });
    this.lines = svg('svg', { class: 'sketch-lines' });
    this.chips = make('div', {});
    this.tools = make('div', { className: 'sketch-bar', role: 'toolbar', 'aria-label': '스케치 도구' });
    this.actions = make('div', { className: 'sketch-bar', role: 'toolbar', 'aria-label': '고른 것에 할 일' });
    this.state = make('div', { className: 'sketch-state', role: 'status' });
    this.undoButton = button('되돌리기', () => this.undo(), { 'aria-label': '스케치 되돌리기' });
    this.endButton = button('그리기 끝', () => this.end(), { className: 'main' });
    const buttons = make('div', { className: 'row keep' }, this.undoButton, button('그리기 취소', () => this.cancel()), this.endButton);
    this.names = make('datalist', { id: 'sketch-parameters' });
    this.drawing.append(
      this.lines,
      this.chips,
      make('div', { className: 'sketch-top' }, this.tools, this.actions),
      make('div', { className: 'sketch-bottom' }, this.state, buttons),
      this.names,
    );
    this.view.container.append(this.drawing);
    window.addEventListener('keydown', (event) => this.key(event));
  }

  get isOpen() {
    return !this.drawing.hidden;
  }

  // ---- 열고 닫기 ----

  // place: { plane } 또는 { face }. kinds: feature_describe의 sketch_rules. finish: "그리기 끝"을 눌렀을 때 부른다.
  async start({ table, place, kinds, finish, cancel }) {
    this.kinds = kinds;
    this.finish = finish;
    this.cancel = cancel;
    this.path = this.app.model.path;
    this.table = data.filled(null); // 자리를 풀 때까지는 비어 있다.
    const opened = data.filled(table);
    this.drawn = this.seen = { points: {}, radii: {} };
    this.answer = { freedom: 0, loose_points: [], extra_rules: [], outline: { ok: false } };
    this.error = null;
    this.past = [];
    this.isChanged = false;
    this.selected = [];
    this.pending = [];
    this.hovering = null;
    this.moving = null;
    this.work = Promise.resolve();
    this.isWaiting = false;
    this.setPlace(place);
    this.viewBefore = { axesNow: this.view.axesNow, zoom: this.view.zoom, target: this.view.target };
    this.drawing.hidden = false;
    this.view.container.classList.add('is-sketching');
    this.view.flat = this;
    this.view.setHover(null);
    this.app.select([]); // 고른 면의 색이 스케치를 가리지 않게 한다.
    this.choose(Object.keys(opened.points).length ? 'select' : 'line');
    this.names.replaceChildren(...Object.keys(this.app.model.parameters).map((name) => make('option', { value: name })));
    this.opened = opened;
    this.session = {};
    // 여는 풀이도 차례에 넣는다. 열자마자 한 고침과 "그리기 끝"이 빈 표를 고치지 않고, 연 스케치를 기다린다.
    await this.queue(this.showOpened(opened, this.session));
  }

  async showOpened(opened, session) {
    const solved = await this.solve(opened);
    if (session !== this.session) return;
    if (solved.error && !solved.seen.points[Object.keys(opened.points)[0]]) {
      // 자리의 식을 읽지 못했다.
      this.cancel();
      this.app.fail(solved.error);
      return;
    }
    this.accept(opened, solved);
    this.fit();
  }

  setPlace({ plane, face }) {
    const normal = face && this.app.shape?.shapes[0]?.faces.find((entry) => entry.name === face)?.normal;
    this.frame = normal ? faceFrame(normal) : planeFrame(plane);
  }

  close() {
    this.session = null;
    this.drawing.hidden = true;
    this.view.container.classList.remove('is-sketching');
    this.view.flat = null;
    Object.assign(this.view, this.viewBefore); // 그리기 전에 보던 방향으로 돌아간다.
    this.view.redraw();
  }

  // 그린 표를 주고 닫는다.
  take() {
    this.close();
    return this.opened ?? this.table; // 아직 여는 중이면 연 그대로다.
  }

  // 점과 부품이 모두 보이는 크기로 곧게 본다.
  fit() {
    const { view } = this;
    const seen = Object.values(this.seen.points);
    const places = seen.map((point) => this.space(point));
    view.axesNow = this.frame.look;
    for (const circle of this.table.circles)
      for (const point of data.trace(this.table, circle.id, this.seen)) places.push(this.space(point));
    if (view.shapes?.length) places.push(...corners(view.box));
    if (!places.length) places.push([0, 0, 0], [0.1, 0.1, 0.1]);
    const { across, up, look } = this.frame;
    const ranges = [across, up, look.back].map((way) => {
      const along = places.map((place) => dot(place, way));
      return [Math.min(...along), Math.max(...along)];
    });
    const sizes = ranges.map(([least, most]) => Math.max(most - least, 1e-3));
    const middle = ranges.map(([least, most]) => (least + most) / 2);
    view.measure();
    view.target = [0, 1, 2].map((axis) => middle[0] * across[axis] + middle[1] * up[axis] + middle[2] * look.back[axis]);
    view.zoom = 0.6 * Math.min(view.width / sizes[0], view.height / sizes[1]);
    view.redraw();
  }

  // ---- 자리 바꾸기 ----

  space([a, b]) {
    const { across, up } = this.frame;
    return across.map((value, axis) => (a * value + b * up[axis]) / 1000);
  }
  pixel(point) {
    return this.view.project(this.space(point));
  }
  flatPlace([x, y]) {
    const place = this.view.placeAt(x, y);
    return [this.frame.across, this.frame.up].map((way) => dot(place, way) * 1000);
  }

  get gridStep() {
    const least = (14 / this.view.zoom) * 1000;
    const power = 10 ** Math.floor(Math.log10(least));
    return power * ([1, 2, 5].find((factor) => factor * power >= least) ?? 10);
  }

  // 누른 자리의 점. 가까운 점이 있으면 그 점이고, 아니면 모눈에 맞춘 새 자리다. moving은 끌고 있는 점이다.
  spot(at, isTouch = false, moving = null) {
    const name = this.pointNear(at, isTouch, moving);
    if (name) return { name, place: this.seen.points[name] };
    const step = this.gridStep;
    return { place: this.flatPlace(at).map((value) => Number((Math.round(value / step) * step).toPrecision(12)) || 0) };
  }

  // 점을 끌 때는 합칠 수 있는 점만 찾는다.
  pointNear(at, isTouch, moving = null) {
    const near = Object.entries(this.seen.points)
      .filter(([name]) => name in this.table.points && (!moving || (name !== moving && data.canMerge(this.table, moving, name))))
      .map(([name, place]) => [name, apart(this.pixel(place), at)])
      .sort((a, b) => a[1] - b[1])[0];
    return near && near[1] < (isTouch ? 20 : 10) ? near[0] : null;
  }

  find(at, isTouch) {
    const point = this.pointNear(at, isTouch);
    if (point) return point;
    const near = [...this.table.edges, ...this.table.circles]
      .map(({ id }) => [id, distanceTo(this.path2d(id), at)])
      .sort((a, b) => a[1] - b[1])[0];
    return near && near[1] < (isTouch ? 16 : 7) ? near[0] : null;
  }

  path2d(name) {
    return data.trace(this.table, name, this.seen).map((point) => this.pixel(point));
  }

  // ---- 풀기 ----

  // 표를 푼다. 맞지 않는 조건이 있으면 조건 없이 그린 자리와 error를 준다.
  async solve(table, held) {
    if (!Object.keys(table.points).length)
      return {
        seen: { points: {}, radii: {} },
        drawn: { points: {}, radii: {} },
        answer: { freedom: 0, loose_points: [], extra_rules: [], outline: { ok: false } },
      };
    const ask = async (sketch) => {
      const answer = await call('sketch_solve', { path: this.path, sketch, ...(held ? { held } : {}) });
      return { answer, seen: { points: answer.points_mm, radii: answer.radii_mm } };
    };
    try {
      const drawn = held ? null : (await ask({ ...table, rules: [] })).seen;
      return { ...(await ask(table)), drawn };
    } catch (error) {
      if (held) throw error;
      try {
        const loose = await ask({ ...table, rules: [] });
        return { ...loose, drawn: loose.seen, error };
      } catch {
        return { seen: this.seen, drawn: this.drawn, answer: this.answer, error };
      }
    }
  }

  accept(table, solved) {
    this.opened = null;
    this.table = table;
    this.seen = solved.seen;
    this.drawn = solved.drawn;
    this.answer = solved.answer;
    this.error = solved.error ?? null;
    this.show();
  }

  // 표를 한 번 고친다. edit(table)는 스스로 붙일 조건을 돌려줄 수 있다. 조건이 맞지 않게 되는 고침은 넣지 않는다.
  // 앞의 고침이 끝난 뒤에 차례로 한다. 넣었으면 true.
  change(edit, refusal = '이 고침은 앞의 조건과 맞지 않아 넣지 않았습니다.') {
    const session = this.session;
    const job = this.work
      .then(async () => {
        if (session !== this.session) return false;
        const table = structuredClone(this.table);
        const before = { table: this.table, seen: this.seen, drawn: this.drawn };
        data.writePlaces(table, this.drawn, this.seen);
        const own = edit(table) ?? [];
        const count = table.rules.length;
        let solved = await this.solve({ ...table, rules: [...table.rules, ...own] });
        if (solved.error && own.length) solved = await this.solve(table);
        else {
          // 스스로 붙인 조건 가운데 이미 정해진 것은 뺀다.
          table.rules.push(...own.filter((_, index) => !solved.answer.extra_rules.includes(count + index + 1)));
          if (table.rules.length < count + own.length) solved = await this.solve(table);
        }
        if (session !== this.session) return false;
        if (solved.error && !this.error) {
          this.refuse(solved.error, refusal);
          return false;
        }
        this.past.push(before);
        this.isChanged = true;
        this.warning = '';
        this.selected = this.selected.filter((name) => this.has(table, name));
        if (!solved.error) data.writePlaces(table, solved.drawn, solved.seen);
        this.accept(table, { ...solved, drawn: this.drawnNow(table, solved) });
        return true;
      })
      .catch((error) => {
        this.app.fail(error);
        return false;
      });
    return this.queue(job);
  }

  // 다시 적은 자리는 보이는 자리이고, 그대로 둔 식은 앞에서 셈한 값이다. 둘은 1e-6 mm 안에서 같다.
  drawnNow(table, solved) {
    return solved.error ? solved.drawn : structuredClone(solved.seen);
  }

  // job을 마지막 고침으로 적는다. 끝날 때까지 기다리는 중으로 본다.
  queue(job) {
    this.work = job;
    this.isWaiting = true;
    this.showEnd();
    const settle = () => {
      if (this.work !== job) return; // 뒤에 다른 고침이 기다리거나 다른 스케치를 열었다.
      this.isWaiting = false;
      this.showEnd();
    };
    job.then(settle, settle);
    return job;
  }

  get isEmpty() {
    return !this.table.edges.length && !this.table.circles.length;
  }

  // 풀이를 기다리는 동안에도 단추를 켜 둔다. 끄면 그린 직후의 누르기가 사라진다.
  // 단추는 새로 만들지 않는다. 누르는 사이에 바뀌면 브라우저가 누르기로 보지 않는다.
  showEnd() {
    this.undoButton.disabled = !this.past.length && !this.isWaiting;
    this.endButton.disabled = this.isEmpty && !this.isWaiting;
  }

  // 앞의 고침이 끝난 뒤에 닫는다. 그 고침을 넣지 못해 빈 스케치로 남았으면 닫지 않는다.
  async end() {
    const session = this.session;
    await this.work;
    if (session === this.session && !this.isEmpty) this.finish();
  }

  has(table, name) {
    return name in table.points || [...table.edges, ...table.circles].some((entry) => entry.id === name);
  }

  refuse(error, text) {
    const { text: reason, detail } = errorTexts({ ...error, message: error.message, where: undefined });
    this.warning = error.code === 'rule_conflict' ? text : `${text} ${reason || detail}`;
    this.pending = [];
    this.show();
  }

  undo() {
    const session = this.session;
    const job = this.work.then(async () => {
      if (session !== this.session) return;
      const before = this.past.pop();
      if (!before) return;
      const solved = await this.solve(before.table);
      if (session !== this.session) return; // 기다리는 동안 닫거나 다른 스케치를 열었다.
      this.pending = [];
      this.warning = '';
      this.selected = this.selected.filter((name) => this.has(before.table, name));
      this.accept(before.table, { ...solved, drawn: before.drawn });
    });
    this.queue(job);
  }

  // ---- 마우스와 손가락 (view3d.js가 부른다) ----

  press(at, event) {
    if (this.tool !== 'select') return false;
    const isTouch = event.pointerType === 'touch';
    const point = this.pointNear(at, isTouch);
    const circle = point ? null : this.table.circles.find(({ id }) => id === this.find(at, isTouch));
    if (!point && !circle) return false;
    this.moving = { name: point ?? circle.id, isPoint: Boolean(point), isTouch, before: null };
    return true;
  }

  // 끄는 동안에는 마지막 자리만 푼다. 놓으면 그때까지를 한 번의 고침으로 적는다.
  drag(at) {
    const { moving } = this;
    if (!moving) return;
    // 다 정해진 점을 끌면 풀이가 다른 모양의 답으로 옮겨 갈 수 있다. 그래서 풀지 않고 알린다.
    if (moving.isPoint && !moving.before && !this.answer.loose_points.includes(moving.name)) {
      this.moving = null;
      this.warning = '이 점의 자리는 조건과 치수로 다 정해져 있습니다. 옮기려면 치수를 고치거나 조건을 지우십시오.';
      this.show();
      return;
    }
    moving.before ??= { table: this.table, seen: this.seen, drawn: this.drawn, answer: this.answer, error: this.error };
    moving.at = at;
    moving.solving ??= this.follow(moving).finally(() => {
      moving.solving = null;
    });
  }

  async follow(moving) {
    const session = this.session;
    await this.work;
    while (moving.at && session === this.session) {
      const at = moving.at;
      const table = structuredClone(this.table);
      moving.at = null;
      data.writePlaces(table, this.drawn, this.seen);
      const place = this.spot(at, moving.isTouch, moving.isPoint ? moving.name : null).place.map((value) => `${value} mm`);
      if (moving.isPoint) table.points[moving.name] = place;
      else {
        const circle = table.circles.find(({ id }) => id === moving.name);
        const radius = apart(this.flatPlace(at), this.seen.points[circle.center]);
        const step = this.gridStep;
        circle.radius = `${Number((Math.max(1, Math.round(radius / step)) * step).toPrecision(12))} mm`;
      }
      try {
        const solved = await this.solve(table, moving.name);
        if (session !== this.session) return;
        data.writePlaces(table, { points: this.draftOf(moving), radii: { ...this.seen.radii, [moving.name]: NaN } }, solved.seen);
        this.accept(table, { ...solved, drawn: structuredClone(solved.seen) });
      } catch {
        /* 이 자리에서는 조건을 맞출 수 없다. 앞의 자리에 둔다. */
      }
    }
  }

  // 끈 점은 늘 새 자리로 적는다.
  draftOf(moving) {
    return { ...this.seen.points, ...(moving.isPoint ? { [moving.name]: [NaN, NaN] } : {}) };
  }

  release(at) {
    const { moving } = this;
    this.moving = null;
    if (!moving?.before) return;
    const session = this.session;
    const job = (moving.solving ?? Promise.resolve()).then(() => {
      if (session !== this.session || moving.before.table === this.table) return;
      this.past.push(moving.before);
      this.isChanged = true;
      this.warning = '';
      this.show();
    });
    this.queue(job);
    const other = at && moving.isPoint && this.pointNear(at, moving.isTouch, moving.name);
    if (other)
      this.change((table) => data.merge(table, moving.name, other), '두 점을 합칠 수 없습니다. 앞의 조건과 맞지 않습니다.');
  }

  hover(at) {
    this.hovering = at;
    this.view.canvas.style.cursor = this.tool !== 'select' ? 'crosshair' : at && this.find(at) ? 'pointer' : '';
    this.view.redraw();
  }

  click(at, event) {
    const isTouch = event.pointerType === 'touch';
    this.view.canvas.focus({ preventScroll: true });
    this.warning = '';
    if (this.tool === 'select') {
      const name = this.find(at, isTouch);
      this.rule = null;
      this.selected = !name
        ? []
        : this.selected.includes(name)
          ? this.selected.filter((other) => other !== name)
          : [...this.selected, name];
      return this.show();
    }
    const spot = this.spot(at, isTouch);
    const { pending } = this;
    // 첫 점을 두고 아직 표에 없는 새 자리도 다시 누를 수 있다.
    const again = pending.find((other) => apart(this.pixel(other.place), at) < 10);
    if (this.tool === 'line') this.lineClick(again ?? spot, Boolean(again));
    else if (this.tool === 'arc' && pending.length === 2) {
      const through = this.flatPlace(at);
      this.pending = [];
      if (!data.circleThrough(pending[0].place, pending[1].place, through))
        this.warning = '세 점이 한 직선 위에 있습니다. 선에서 떨어진 자리를 누르십시오.';
      else this.change((table) => data.addArc(table, ...pending, through));
    } else if (again) this.pending = [];
    else if (this.tool !== 'arc' && pending.length === 1) this.secondClick(pending[0], spot);
    else pending.push(spot);
    this.show();
  }

  lineClick(spot, isAgain) {
    const [start] = this.pending;
    const isJoin = Boolean(spot.name);
    this.pending = start && (isAgain || isJoin) ? [] : [spot];
    if (start && !isAgain) this.change((table) => data.addLine(table, start, spot));
  }

  secondClick(first, second) {
    this.pending = [];
    if (this.tool === 'circle') return this.change((table) => data.addCircle(table, first, apart(first.place, second.place)));
    if (first.place.some((value, axis) => Math.abs(value - second.place[axis]) < 1e-9)) {
      this.warning = '두 모퉁이가 가로와 세로로 모두 떨어져 있어야 합니다.';
      return undefined;
    }
    return this.change((table) => data.addRectangle(table, first, second));
  }

  key(event) {
    if (!this.isOpen || event.target.matches?.('input, textarea, select')) return;
    if (event.key === 'Escape') this.stepBack();
    else if (event.key === 'Delete' || event.key === 'Backspace') this.erase();
    else if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'z') this.undo();
    else return;
    event.preventDefault();
    this.show();
  }

  // Esc: 그리던 도형을 버린다. 그리던 것이 없으면 고르기로 바꾼다. 고르기에서는 고른 것을 푼다.
  stepBack() {
    if (this.pending.length) {
      this.pending = [];
    } else if (this.tool !== 'select') {
      this.choose('select');
    } else {
      this.selected = [];
      this.rule = null;
    }
  }

  // ---- 할 일 ----

  choose(tool) {
    // 이은 선에서 원호로 (또는 거꾸로) 바꾸면 마지막 점에서 이어 그린다.
    if (!(['line', 'arc'].includes(tool) && ['line', 'arc'].includes(this.tool) && this.pending.length === 1)) this.pending = [];
    this.tool = tool;
    this.selected = [];
    this.rule = null;
    this.warning = '';
    this.show();
  }

  erase() {
    const { rule, selected } = this;
    this.rule = null;
    if (rule)
      return this.change((table) => {
        table.rules = table.rules.filter((other) => !isSame(other, rule));
      });
    return selected.length ? this.change((table) => data.erase(table, selected)) : undefined;
  }

  async addRule(rule) {
    const made = structuredClone(rule);
    const isIn = await this.change((table) => {
      if (made.rule === 'angle') {
        data.turnOutward(table, made.of);
        made.value = Number(data.measure(table, made, this.seen).toFixed(4));
      }
      table.rules.push(made);
    }, `"${data.RULE_TEXTS[rule.rule]}"은 앞의 조건과 맞지 않아 넣지 않았습니다.`);
    if (!isIn) return;
    this.selected = [];
    this.rule = data.hasValue(made) ? made : null;
    this.show();
    if (this.rule) this.editValue(this.rule);
  }

  setHelper(names, isHelper) {
    return this.change((table) => {
      for (const entry of [...table.edges, ...table.circles])
        if (names.includes(entry.id)) {
          if (isHelper) entry.helper = true;
          else delete entry.helper;
        }
    });
  }

  // 치수의 이름표를 눌러 값을 고친다. 단위가 없는 수는 mm로 읽는다.
  editValue(rule) {
    const chip = this.marks.find((mark) => isSame(mark.rule, rule))?.element;
    if (!chip) return;
    const input = make('input', {
      type: 'text',
      value: String(rule.value),
      'aria-label': `${data.RULE_TEXTS[rule.rule]} 값`,
      list: 'sketch-parameters',
    });
    let isDone = false;
    const save = async (saves) => {
      if (isDone) return;
      isDone = true;
      chip.classList.remove('editing');
      const text = input.value.trim();
      const isPlain = /^[-+]?(\d+\.?\d*|\.\d+)$/.test(text);
      const value = rule.rule === 'angle' && isPlain ? Number(text) : isPlain ? `${text} mm` : text;
      this.rule = null;
      if (saves && text && text !== String(rule.value))
        await this.change((table) => {
          table.rules.find((other) => isSame(other, rule)).value = value;
        }, `${data.RULE_TEXTS[rule.rule]} ${text}은(는) 넣을 수 없습니다.`);
      this.show();
    };
    input.addEventListener('keydown', (event) => {
      if (event.key === 'Enter' || event.key === 'Escape') {
        event.preventDefault();
        save(event.key === 'Enter');
      }
    });
    input.addEventListener('blur', (event) => {
      if (!chip.contains(event.relatedTarget)) save(true);
    });
    chip.replaceChildren(
      input,
      button(
        '×',
        () => {
          isDone = true;
          this.rule = rule;
          this.erase();
        },
        { title: '이 치수 지우기', 'aria-label': '이 치수 지우기' },
      ),
    );
    chip.classList.add('editing');
    input.focus({ preventScroll: true });
    input.select();
  }

  // ---- 보이기 ----

  show() {
    if (!this.isOpen) return;
    const { answer, table } = this;
    this.tools.replaceChildren(
      ...Object.entries(TOOLS).map(([name, text]) =>
        button(text, () => this.choose(name), { 'aria-pressed': String(this.tool === name) }),
      ),
    );
    this.showActions();
    const hint = this.tool === 'select' ? HINTS.select : HINTS[this.tool][this.pending.length];
    const { isEmpty } = this;
    const lines = [];
    if (this.warning) lines.push(make('span', { className: 'warning', role: 'alert' }, this.warning));
    else if (this.error) lines.push(make('span', { className: 'warning', role: 'alert' }, this.conflictText()));
    if (!isEmpty && !this.error) {
      const extra = answer.extra_rules
        .map((number) => table.rules[number - 1])
        .filter(Boolean)
        .map((rule) => `${data.RULE_TEXTS[rule.rule]} (${rule.of.join(', ')})`);
      lines.push(
        make(
          'span',
          {},
          [
            answer.freedom ? `남은 자유도 ${answer.freedom}개` : '모두 정해졌습니다',
            answer.outline.ok
              ? `닫힌 윤곽${answer.outline.outline_count > 1 ? ` ${answer.outline.outline_count}개` : ''}${answer.outline.hole_count ? `, 구멍 ${answer.outline.hole_count}개` : ''}`
              : '윤곽이 아직 닫히지 않았습니다',
            extra.length ? `없어도 되는 조건: ${extra.join(', ')}` : '',
          ]
            .filter(Boolean)
            .join(' · '),
        ),
      );
    }
    lines.push(make('span', { className: 'weak' }, hint));
    this.state.replaceChildren(...lines);
    this.showEnd();
    this.makeChips();
    this.view.redraw();
  }

  conflictText() {
    const rule = this.table.rules[Number(this.error.where?.match(/rules\.(\d+)/)?.[1]) - 1];
    return rule
      ? `"${data.RULE_TEXTS[rule.rule]} (${rule.of.join(', ')})"을 앞의 조건과 함께 맞출 수 없습니다. 조건이나 치수 하나를 지우십시오.`
      : errorTexts(this.error).text;
  }

  showActions() {
    const { selected, table, rule } = this;
    const bar = [];
    if (rule && !data.hasValue(rule))
      bar.push(
        make('span', { className: 'weak' }, `${data.RULE_TEXTS[rule.rule]} (${rule.of.join(', ')})`),
        button('조건 지우기', () => this.erase()),
      );
    if (selected.length) {
      const edges = [...table.edges, ...table.circles].filter((entry) => selected.includes(entry.id));
      bar.push(
        ...data
          .possibleRules(table, selected, this.kinds, this.seen)
          .map((made) => button(data.RULE_TEXTS[made.rule] ?? made.rule, () => this.addRule(made), { className: 'rule' })),
      );
      if (edges.length === selected.length) {
        const isHelper = edges.every((edge) => edge.helper);
        bar.push(
          button('보조선', () => this.setHelper(selected, !isHelper), {
            'aria-pressed': String(isHelper),
            title: '윤곽에 넣지 않고 조건에만 쓰는 선',
          }),
        );
      }
      bar.push(button('지우기', () => this.erase()));
    }
    this.drawing.classList.toggle('is-drawing', this.tool !== 'select');
    this.actions.hidden = !bar.length;
    this.actions.replaceChildren(...bar);
  }

  // 치수와 조건의 이름표. 자리는 draw가 정한다.
  makeChips() {
    if (this.chips.contains(document.activeElement) && this.chips.querySelector('.editing')) return;
    const choose = (rule) => {
      this.rule = rule;
      this.selected = [];
      this.tool = 'select';
      this.show();
    };
    this.marks = this.table.rules
      .filter(data.hasValue)
      .map((rule) => {
        const now = short(Number(data.measure(this.table, rule, this.seen).toFixed(6)) || 0, 6);
        const isPlain = /^\s*-?[\d.]+\s*(mm|cm|m|in)?\s*$/.test(String(rule.value));
        const element = make(
          'span',
          { className: 'chip dimension' },
          button(
            `${rule.rule === 'diameter' ? '⌀ ' : rule.rule === 'radius' ? 'R ' : ''}${isPlain ? now : `${rule.value} = ${now}`}${rule.rule === 'angle' ? '°' : ''}`,
            () => {
              choose(rule);
              this.editValue(rule);
            },
            { title: `${data.RULE_TEXTS[rule.rule]} (${rule.of.join(', ')}). 누르면 고칩니다.` },
          ),
        );
        return { rule, element };
      })
      .sort((a, b) => data.measure(this.table, a.rule, this.seen) - data.measure(this.table, b.rule, this.seen)); // 짧은 치수를 안쪽에 둔다.
    const groups = new Map();
    for (const rule of this.table.rules.filter((entry) => !data.hasValue(entry))) {
      for (const name of rule.rule === 'symmetric'
        ? rule.of.slice(2)
        : ['on', 'midpoint', 'fixed'].includes(rule.rule)
          ? rule.of.slice(0, 1)
          : rule.of) {
        if (!groups.has(name)) groups.set(name, make('span', { className: 'chip rules' }));
        groups.get(name).append(
          button(SHORT_TEXTS[rule.rule] ?? data.RULE_TEXTS[rule.rule], () => choose(rule), {
            title: `${data.RULE_TEXTS[rule.rule]} (${rule.of.join(', ')})`,
            'aria-pressed': String(isSame(rule, this.rule)),
          }),
        );
      }
    }
    this.groups = [...groups].map(([name, element]) => ({ name, element }));
    this.chips.replaceChildren(...this.groups.map(({ element }) => element), ...this.marks.map(({ element }) => element));
  }

  // 3D 보기가 그릴 때마다 부른다.
  draw() {
    if (!this.isOpen || !this.marks) return;
    const { view, table, seen } = this;
    const parts = [
      svg('path', { class: 'grid', d: this.gridPath(this.gridStep) }),
      svg('path', { class: 'grid strong', d: this.gridPath(this.gridStep * 10) }),
    ];
    const origin = this.pixel([0, 0]);
    parts.push(svg('path', { class: 'axis', d: `M0,${origin[1]} H${view.width} M${origin[0]},0 V${view.height}` }));
    const loose = new Set(this.answer.loose_points);
    const marked = new Set([...this.selected, ...(this.rule?.of ?? [])]);
    const near = this.tool === 'select' && this.hovering && !this.moving ? this.find(this.hovering) : null;
    const shown = [...table.edges, ...table.circles].filter(
      (entry) =>
        [entry.from, entry.to, entry.center, ...(entry.via ?? [])].every((name) => !name || seen.points[name]) &&
        (entry.from || entry.id in seen.radii),
    );
    for (const entry of shown) {
      const isLoose =
        [entry.from, entry.to, entry.center, ...(entry.via ?? [])].some((name) => loose.has(name)) ||
        (!entry.from && this.answer.freedom > 0 && !table.rules.some((rule) => rule.of.includes(entry.id)));
      const kind = [
        'edge',
        isLoose && 'free',
        entry.helper && 'helper',
        marked.has(entry.id) && 'chosen',
        near === entry.id && 'near',
      ]
        .filter(Boolean)
        .join(' ');
      parts.push(svg('path', { class: kind, d: line(...this.path2d(entry.id)), 'data-name': entry.id }));
    }
    // 이름표가 점을 가리면 점을 끌 수 없다.
    const taken = Object.values(seen.points).map((place) => {
        const [x, y] = this.pixel(place);
        return { x, y, width: 12, height: 12 };
      }),
      away = this.placeChips(parts, shown, taken);
    for (const [name, place] of Object.entries(seen.points)) {
      if (!(name in table.points)) continue;
      const [x, y] = this.pixel(place);
      parts.push(
        svg('circle', {
          class: ['point', loose.has(name) && 'free', marked.has(name) && 'chosen', near === name && 'near']
            .filter(Boolean)
            .join(' '),
          cx: x,
          cy: y,
          r: near === name || marked.has(name) ? 6 : 4,
          'data-name': name,
        }),
      );
    }
    this.placeGroups(away, taken);
    this.drawPending(parts);
    this.lines.replaceChildren(...parts);
  }

  gridPath(step) {
    const { width, height } = this.view;
    const corners = [this.flatPlace([0, 0]), this.flatPlace([width, height])];
    const paths = [];
    for (const axis of [0, 1]) {
      const [low, high] = [Math.min(corners[0][axis], corners[1][axis]), Math.max(corners[0][axis], corners[1][axis])];
      for (let count = Math.ceil(low / step); count * step <= high; count += 1) {
        const place = this.pixel(axis ? [0, count * step] : [count * step, 0])[axis];
        paths.push(axis ? `M0,${place.toFixed(1)} H${width}` : `M${place.toFixed(1)},0 V${height}`);
      }
    }
    return paths.join(' ');
  }

  middleOf(points) {
    return points.length ? [0, 1].map((axis) => points.reduce((sum, point) => sum + point[axis], 0) / points.length) : [0, 0];
  }

  // 치수선을 그리고 이름표를 놓는다. 이름표가 겹치면 도형에서 더 멀리 둔다. 도형의 가운데를 돌려준다.
  placeChips(parts, shown, taken) {
    const away = this.middleOf(Object.values(this.seen.points).map((point) => this.pixel(point)));
    const direction = (point) => {
      const [a, b] = [this.pixel([0, 0]), this.pixel(point)];
      const size = apart(a, b) || 1;
      return [(b[0] - a[0]) / size, (b[1] - a[1]) / size];
    };
    const names = new Set(shown.map((entry) => entry.id));
    const shape = {
      point: (name) => this.pixel(this.seen.points[name]),
      ends: (name) => (names.has(name) ? this.path2d(name) : null),
      circle: (name) => {
        const entry = shown.find((other) => other.id === name);
        return { center: this.pixel(this.seen.points[entry.center]), points: this.path2d(name) };
      },
      origin: this.pixel([0, 0]),
      across: direction([1, 0]),
      upward: direction([0, 1]),
    };
    for (const { rule, element } of this.marks) {
      const isShown = rule.of.every((name) => names.has(name) || this.seen.points[name]);
      element.hidden = !isShown;
      if (!isShown) continue;
      const mark = settle(element, taken, (step) => ruleMark(rule, shape, away, step));
      parts.push(svg('path', { class: `measure${isSame(rule, this.rule) ? ' chosen' : ''}`, d: mark.path }));
    }
    return away;
  }

  // 조건의 이름표는 치수선의 반대쪽 (도형의 안쪽)에 둔다.
  placeGroups(away, taken) {
    for (const { name, element } of this.groups) {
      const points = this.seen.points[name] ? [this.pixel(this.seen.points[name])] : this.path2d(name);
      const at = points.length === 2 ? this.middleOf(points) : points[Math.floor(points.length / 2)];
      const size = apart(away, at);
      const way = size < 1 ? [0, -1] : [(away[0] - at[0]) / size, (away[1] - at[1]) / size];
      const first = 16 + ((element.offsetWidth || 20) / 2) * Math.abs(way[0]);
      settle(element, taken, (step) => ({ at: [at[0] + way[0] * (first + 20 * step), at[1] + way[1] * (first + 20 * step)] }));
    }
  }

  // 그리는 중인 도형과 마우스가 가리키는 자리
  drawPending(parts) {
    if (this.tool === 'select') return;
    const next = this.hovering ? this.spot(this.hovering) : null;
    const places = this.pending.map((spot) => spot.place);
    const text = (at, content) => {
      const label = svg('text', { class: 'reading', x: at[0] + 12, y: at[1] - 12 });
      label.textContent = content;
      parts.push(label);
    };
    const draft = (points) => parts.push(svg('path', { class: 'draft', d: line(...points.map((point) => this.pixel(point))) }));
    if (next && places.length) {
      const [a, b] = places;
      const to = this.tool === 'arc' && b ? this.flatPlace(this.hovering) : next.place;
      const at = this.pixel(to);
      if (this.tool === 'rectangle') {
        draft([a, [to[0], a[1]], to, [a[0], to[1]], a]);
        text(at, `${short(Math.abs(to[0] - a[0]))} × ${short(Math.abs(to[1] - a[1]))} mm`);
      } else if (this.tool === 'line' || (!b && this.tool === 'arc')) {
        draft([a, to]);
        text(at, `${short(apart(a, to))} mm`);
      } else {
        const center = this.tool === 'circle' ? a : data.circleThrough(a, b, to);
        if (center) {
          const table = data.filled(null);
          if (this.tool === 'circle') data.addCircle(table, { place: a }, apart(a, to));
          else data.addArc(table, { place: a }, { place: b }, to);
          const round = table.circles[0] ?? table.edges[0];
          const radius = apart(center, to);
          const numbers = Object.fromEntries(
            Object.entries(table.points).map(([name, point]) => [name, point.map((value) => parseFloat(value))]),
          );
          if (radius > 1e-9) draft(data.trace(table, round.id, { points: numbers, radii: { [round.id]: radius } }));
          text(at, `R${short(radius)} mm`);
        }
      }
    } else if (next) text(this.pixel(next.place), next.place.map((value) => short(value)).join(', '));
    for (const place of [...places, ...(next ? [next.place] : [])]) {
      const [x, y] = this.pixel(place);
      parts.push(svg('circle', { class: 'point draft', cx: x, cy: y, r: 4 }));
    }
  }
}

// 이름표를 놓는다. 앞의 이름표와 겹치면 placeFor의 step을 올려 더 멀리 둔다.
function settle(element, taken, placeFor) {
  const [width, height] = [element.offsetWidth || 40, element.offsetHeight || 20];
  const clashes = ({ at: [x, y], span }) =>
    taken.some(
      (box) =>
        (Math.abs(box.x - x) < (box.width + width) / 2 + 2 && Math.abs(box.y - y) < (box.height + height) / 2 + 2) ||
        spansMeet(span, box.span),
    );
  let place = placeFor(0);
  for (let step = 1; step < 8 && clashes(place); step += 1) place = placeFor(step);
  const [x, y] = place.at;
  taken.push({ x, y, width, height, span: place.span });
  element.style.transform = `translate(${x}px, ${y}px) translate(-50%, -50%)`;
  return place;
}

const SHORT_TEXTS = { parallel: '∥', perpendicular: '⊥', equal: '=', tangent: '접함', on: '위', midpoint: '가운데' };
const isSame = (rule, other) => Boolean(rule && other) && rule.rule === other.rule && rule.of.join() === other.of.join();
