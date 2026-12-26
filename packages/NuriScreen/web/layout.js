// 패널의 자리를 정하고, 사용자가 끌어서 옮기고 크기를 바꾸게 한다.
// 바뀐 값만 changed(layout의 일부)로 알린다. 저장은 app.js가 조작 ui_edit으로 한다.

import { make } from './dom.js';

const AREAS = ['left', 'right', 'top', 'bottom'];
const MIN_VIEW_WIDTH = 320;
const upright = (area) => area === 'left' || area === 'right';
const clamp = (value, lowest, highest) => Math.round(Math.min(Math.max(value, lowest), Math.max(highest, lowest)));

export class Layout {
  constructor(frame, changed) {
    this.frame = frame;
    this.changed = changed;
    this.panels = new Map();
    this.absent = new Set(); // 지금 연 파일과 상관없는 패널
    this.areas = Object.fromEntries(AREAS.map((name) => [name, frame.querySelector(`[data-area="${name}"]`)]));
    for (const name of AREAS) {
      this.areas[name].append(this.grip(`${{ left: '왼쪽', right: '오른쪽', top: '위', bottom: '아래' }[name]} 자리의 크기`, {
        now: () => upright(name) ? this.areas[name].offsetWidth : this.data.areas[name].size,
        move: (start, across, down) => {
          const delta = { left: across, right: -across, top: down, bottom: -down }[name];
          const limit = upright(name) ? Math.min(this.sideLimit(name), 0.7 * this.frame.clientWidth) : 0.7 * innerHeight;
          return clamp(start + delta, 100, limit);
        },
        show: (size) => {
          this.areas[name].style.setProperty('--area-size', `${size}px`);
          if (upright(name)) this.fitSides(name, size);
        },
        save: (size) => this.changed({ areas: { [name]: { size } } }),
        along: upright(name) ? 'x' : 'y', sign: name === 'left' || name === 'top' ? 1 : -1,
      }));
    }
    this.sizes = new ResizeObserver(() => {
      this.fitSides();
      this.fitFloating();
    });
    this.sizes.observe(frame);
  }

  // 가운데 보기를 남기고 양쪽이 폭을 나눠 쓴다. 반대쪽이 비었거나 좁으면 남는 폭도 쓴다.
  sideLimit(name, otherSize) {
    const available = Math.max(0, this.frame.clientWidth - MIN_VIEW_WIDTH);
    const other = name === 'left' ? 'right' : 'left';
    const occupied = this.areas[other].classList.contains('empty') ? 0 : (otherSize ?? this.data.areas[other].size);
    const half = name === 'left' ? Math.floor(available / 2) : Math.ceil(available / 2);
    return Math.max(half, available - occupied);
  }

  // 창 크기나 패널 표시가 바뀌어도 저장한 너비는 그대로 둔다. 끌고 있을 때만 미리 보이는 값을 쓴다.
  fitSides(dragged, size) {
    if (!this.data) return;
    const available = Math.max(0, this.frame.clientHeight - 220);
    const upper = this.areas.top.classList.contains('empty') ? 0 : this.data.areas.top.size;
    const lower = this.areas.bottom.classList.contains('empty') ? 0 : this.data.areas.bottom.size;
    this.areas.top.style.maxHeight = Math.max(Math.floor(available / 2), available - lower) + 'px';
    this.areas.bottom.style.maxHeight = Math.max(Math.ceil(available / 2), available - upper) + 'px';
    for (const name of ['left', 'right']) {
      const limit = this.sideLimit(name, name === dragged ? undefined : size);
      this.areas[name].style.setProperty('--side-limit', `${limit}px`);
    }
  }

  // 저장한 위치와 크기는 그대로 두고, 창 안에 닫기 단추와 조절 손잡이까지 보인다.
  fitFloating() {
    if (!this.data || matchMedia('(max-width: 760px)').matches) return;
    // clientHeight는 소수점이 있는 프레임을 올림할 수 있으므로 실제 안쪽으로 내린다.
    const bounds = this.frame.getBoundingClientRect();
    const clientWidth = Math.floor(bounds.width), clientHeight = Math.floor(bounds.height);
    for (const [name, { element }] of this.panels) {
      const panel = this.data.panels[name];
      if (panel.area !== 'float' || element.hidden) continue;
      const width = Math.min(panel.width, clientWidth), height = Math.min(panel.height, clientHeight);
      Object.assign(element.style, {
        left: clamp(panel.x, 0, clientWidth - width) + 'px', top: clamp(panel.y, 0, clientHeight - height) + 'px',
        width: width + 'px', height: height + 'px',
      });
    }
  }

  // 패널 하나를 만든다. body를 돌려준다. 패널의 내용은 panels/<이름>.js가 채운다.
  add(name) {
    const title = make('h2');
    const body = make('div', { className: 'body' });
    const header = make('header', {}, title,
      make('button', { type: 'button', textContent: '×', title: '숨기기', 'aria-label': '이 패널 숨기기', onclick: () => this.changed({ panels: { [name]: { hidden: true } } }) }));
    const element = make('section', { className: 'panel', id: `panel-${name}` }, header, body);
    element.append(this.grip('이 패널의 크기', {
      now: () => {
        const box = element.getBoundingClientRect(), area = this.data.panels[name].area;
        return area === 'float' ? { width: box.width, height: box.height } : upright(area) ? box.height : box.width;
      },
      move: (start, across, down) => {
        const area = this.data.panels[name].area;
        if (area === 'float') return { width: clamp(start.width + across, 160, innerWidth), height: clamp(start.height + down, 80, innerHeight) };
        return clamp(start + (upright(area) ? down : across), 60, upright(area) ? innerHeight : innerWidth);
      },
      show: (size) => {
        if (typeof size === 'object') Object.assign(element.style, { width: `${size.width}px`, height: `${size.height}px` });
        else { element.classList.add('sized'); element.style.setProperty('--panel-size', `${size}px`); }
      },
      save: (size) => this.changed({ panels: { [name]: typeof size === 'object' ? size : { size } } }),
      along: 'both', sign: 1,
    }));
    header.addEventListener('pointerdown', (event) => this.startMove(name, event));
    this.panels.set(name, { element, title });
    return body;
  }

  // 크기를 바꾸는 손잡이. 끌거나, 초점을 두고 화살표 키로 바꾼다.
  grip(text, { now, move, show, save, along, sign }) {
    const grip = make('div', { className: 'grip', tabIndex: 0, role: 'separator', 'aria-label': text });
    grip.addEventListener('pointerdown', (event) => {
      if (event.button !== 0) return;
      event.preventDefault();
      event.stopPropagation();
      grip.setPointerCapture(event.pointerId);
      grip.classList.add('moving');
      const start = now(), from = [event.clientX, event.clientY];
      let size;
      const drag = (at) => { size = move(start, at.clientX - from[0], at.clientY - from[1]); show(size); };
      const end = (at) => {
        grip.removeEventListener('pointermove', drag);
        grip.removeEventListener('pointerup', end);
        grip.removeEventListener('pointercancel', end);
        grip.classList.remove('moving');
        if (size === undefined) return;
        if (at.type === 'pointerup' && size !== start) save(size);
        else this.apply(this.data);
      };
      grip.addEventListener('pointermove', drag);
      grip.addEventListener('pointerup', end, { once: true });
      grip.addEventListener('pointercancel', end, { once: true });
    });
    grip.addEventListener('keydown', (event) => {
      const step = { ArrowLeft: [-20, 0], ArrowRight: [20, 0], ArrowUp: [0, -20], ArrowDown: [0, 20] }[event.key];
      if (!step || (along === 'x' && !step[0]) || (along === 'y' && !step[1])) return;
      event.preventDefault();
      const start = now();
      const size = move(start, step[0], step[1]);
      if (size === start) return;
      show(size);
      save(size);
    });
    return grip;
  }

  // 지금 연 파일과 상관없는 패널을 감춘다. 저장한 배치는 바꾸지 않는다.
  setAbsent(name, isAbsent) {
    if (this.absent.has(name) === isAbsent) return;
    if (isAbsent) this.absent.add(name); else this.absent.delete(name);
    if (this.data) this.apply(this.data);
  }

  isShown(name) { return !this.data.panels[name].hidden && !this.absent.has(name); }

  // 배치를 화면에 옮긴다. 패널의 요소를 다시 만들지 않으므로 적던 글과 스크롤이 남는다.
  apply(data) {
    this.data = data;
    for (const [name, area] of Object.entries(this.areas)) area.style.setProperty('--area-size', `${data.areas[name].size}px`);
    const names = [...this.panels.keys()].sort((a, b) => data.panels[a].order - data.panels[b].order || a.localeCompare(b));
    for (const areaName of [...AREAS, 'float']) {
      const home = this.areas[areaName] ?? this.frame;
      const inside = names.filter((name) => data.panels[name].area === areaName);
      const visible = inside.filter((name) => this.isShown(name));
      let place = null;
      for (const name of [...inside].reverse()) {
        const { element, title } = this.panels.get(name), panel = data.panels[name];
        const next = place ?? (areaName === 'float' ? null : home.querySelector(':scope > .grip'));
        if (element.parentElement !== home || element.nextElementSibling !== next) home.insertBefore(element, next);
        place = element;
        title.textContent = panel.title;
        element.setAttribute('aria-label', panel.title);
        element.hidden = !this.isShown(name);
        const floating = areaName === 'float', last = visible.at(-1) === name;
        element.classList.toggle('floating', floating);
        element.classList.toggle('last', last && !floating);
        // 마지막 패널은 남은 자리를 채운다.
        element.classList.toggle('sized', !floating && !last && panel.size > 0);
        element.style.setProperty('--panel-size', `${panel.size}px`);
        if (!floating) Object.assign(element.style, { left: '', top: '', width: '', height: '' });
      }
      if (areaName !== 'float') home.classList.toggle('empty', !visible.length);
    }
    this.fitSides();
    this.fitFloating();
  }

  // 이름 줄을 끌면 패널이 옮겨 간다. 가장자리나 다른 패널 옆에 놓으면 붙고, 가운데에 놓으면 뜬다.
  startMove(name, event) {
    if (event.button !== 0 || event.target.closest('button') || matchMedia('(max-width: 760px)').matches) return;
    const { element } = this.panels.get(name), box = element.getBoundingClientRect(), header = event.currentTarget;
    const held = [event.clientX - box.left, event.clientY - box.top], from = [event.clientX, event.clientY];
    let mark, drop;
    header.setPointerCapture(event.pointerId);
    const drag = (at) => {
      if (!mark && Math.hypot(at.clientX - from[0], at.clientY - from[1]) < 6) return;
      if (!mark) {
        mark = make('div', { className: 'drop-mark' });
        this.frame.append(mark);
        element.classList.add('moving');
      }
      drop = this.dropPlace(name, at.clientX, at.clientY, held);
      const frame = this.frame.getBoundingClientRect(), [left, top, width, height] = drop.mark;
      Object.assign(mark.style, { left: `${left - frame.left}px`, top: `${top - frame.top}px`, width: `${width}px`, height: `${height}px` });
    };
    const end = (at) => {
      header.removeEventListener('pointermove', drag);
      header.removeEventListener('pointerup', end);
      header.removeEventListener('pointercancel', end);
      if (!mark) return;
      mark.remove();
      element.classList.remove('moving');
      if (at.type === 'pointerup') this.changed({ panels: drop.panels });
    };
    header.addEventListener('pointermove', drag);
    header.addEventListener('pointerup', end);
    header.addEventListener('pointercancel', end);
  }

  dropPlace(name, x, y, held) {
    const frame = this.frame.getBoundingClientRect(), edge = 56;
    const inside = (box) => x >= box.left && x <= box.right && y >= box.top && y <= box.bottom;
    const near = { left: x - frame.left, right: frame.right - x, top: y - frame.top, bottom: frame.bottom - y };
    const area = AREAS.find((candidate) => !this.areas[candidate].classList.contains('empty') && inside(this.areas[candidate].getBoundingClientRect()))
      ?? AREAS.filter((candidate) => near[candidate] < edge).sort((a, b) => near[a] - near[b])[0];
    if (!area) {
      const { width, height } = this.data.panels[name];
      const [left, top] = [clamp(x - held[0], frame.left, frame.right - 80), clamp(y - held[1], frame.top, frame.bottom - 40)];
      return { mark: [left, top, width, height], panels: { [name]: { area: 'float', x: Math.max(0, Math.round(left - frame.left)), y: Math.max(0, Math.round(top - frame.top)) } } };
    }
    const others = [...this.areas[area].querySelectorAll(':scope > .panel')].map((panel) => panel.id.slice(6)).filter((other) => other !== name);
    const shown = others.filter((other) => this.isShown(other)).map((other) => [other, this.panels.get(other).element.getBoundingClientRect()]);
    const middle = (box) => (upright(area) ? (box.top + box.bottom) / 2 : (box.left + box.right) / 2);
    const following = shown.find(([, box]) => (upright(area) ? y : x) < middle(box));
    others.splice(following ? others.indexOf(following[0]) : others.length, 0, name);
    const panels = Object.fromEntries(others.map((other, index) => [other, { order: index + 1 }]));
    panels[name].area = area;
    return { mark: this.dropMark(area, frame, following?.[1], shown.at(-1)?.[1]), panels };
  }

  dropMark(area, frame, following, last) {
    const size = this.data.areas[area].size;
    if (!last && !following) {
      return { left: [frame.left, frame.top, size, frame.height], right: [frame.right - size, frame.top, size, frame.height],
        top: [frame.left, frame.top, frame.width, size], bottom: [frame.left, frame.bottom - size, frame.width, size] }[area];
    }
    const box = following ?? last;
    if (upright(area)) return [box.left, following ? box.top - 3 : box.bottom - 6, box.width, 6];
    return [following ? box.left - 3 : box.right - 6, box.top, 6, box.height];
  }
}
