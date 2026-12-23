// 1D 그림판: 블록과 선을 그리고, 끌어 놓기, 옮기기, 선 잇기를 받는다. 바꾸기는 모두 app.diagram.edit으로 보낸다.

import { make } from './dom.js';
import { GRID, shapeOf } from './diagram_shape.js';
import { routeAll } from './diagram_route.js';
import { symbolGroup } from './diagram_symbols.js';
import { siText } from './graph_plot.js';

const SVG = 'http://www.w3.org/2000/svg';
const DRAG_KIND = 'application/x-nuri-block';
const NEAR_PX = 14;      // 단자를 고를 수 있는 거리 (화면의 px)
const MOVE_PX = 4;       // 이보다 적게 움직이면 누르기로 본다
const SCALES = [0.2, 3];

const draw = (tag, attributes = {}, ...children) => {
  const element = document.createElementNS(SVG, tag);
  for (const [name, value] of Object.entries(attributes)) if (value !== null && value !== undefined) element.setAttribute(name, value);
  element.append(...children);
  return element;
};
const snap = (value) => Math.round(value / GRID) * GRID;
export const terminalKey = ({ block, side, index }) => `${block}|${side}|${index}`;
const plain = ({ block, side, index }) => ({ block, side, index });
const lineText = (points) => points.map(([x, y], index) => `${index ? 'L' : 'M'}${x} ${y}`).join('');

export class DiagramView {
  constructor(container, app) {
    this.app = app;
    this.file = app.diagram;
    this.file.view = this;
    this.camera = { x: 0, y: 0, scale: 1 }; // 화면의 px = 그림의 px × scale + (x, y)
    this.moved = new Map();                 // 끄는 동안의 자리
    this.wire = null;                       // 고른 선의 id
    this.link = null;                       // 잇는 중인 선: { from, point, target }
    this.pointers = new Map();
    this.layers = Object.fromEntries(['wires', 'blocks', 'grounds', 'terminals', 'front'].map((name) => [name, draw('g', { class: name })]));
    this.world = draw('g', {}, ...Object.values(this.layers));
    this.svg = draw('svg', { tabindex: 0, role: 'application', 'aria-label': '1D 그림. 화살표로 고른 블록을 옮기고, R로 돌리고, Delete로 지웁니다.' }, this.world);
    this.menu = make('div', { className: 'diagram-menu', hidden: true });
    this.hint = make('p', { className: 'diagram-hint' });
    this.root = make('div', { className: 'diagram', hidden: true }, this.svg, this.menu, this.hint);
    container.append(this.root);
    this.listen();
    app.on('diagram', () => this.update());
    app.on('diagram-selection', () => { if (this.file.selected.size) this.wire = null; this.paint(); });
    app.on('look', () => this.paint());
  }

  get isOpen() { return !this.root.hidden; }

  // ---- 내용 ----

  update() {
    const { data, path } = this.file;
    this.root.hidden = !data;
    if (!data) { this.shownPath = ''; return; }
    this.moved.clear();
    if (this.link && !this.terminal(this.link.from)) this.stopLink();
    this.place();
    if (this.shownPath !== path) {
      this.shownPath = path;
      this.wire = null;
      this.stopLink();
      this.fit();
    }
    this.file.catalog().then(() => this.paint(), () => {}); // 값의 단위와 기호는 목록에서 온다. 읽지 못하면 블록 패널이 알린다.
  }

  // 블록마다 모양과 자리, 단자마다 그림의 좌표를 구하고 선의 길을 찾는다.
  place() {
    const { blocks, wires } = this.file.data;
    this.shapes = new Map(blocks.map((block) => {
      const [x, y, turn] = this.moved.get(block.id) ?? block.place;
      return [block.id, { block, x, y, turn, ...shapeOf(block, turn) }];
    }));
    this.spots = new Map();
    for (const shape of this.shapes.values()) {
      for (const terminal of shape.terminals) {
        const spot = { ...terminal, block: shape.block.id, x: shape.x + terminal.x, y: shape.y + terminal.y };
        this.spots.set(terminalKey(spot), spot);
      }
    }
    // 한 출력에서 여러 입력으로 가는 신호는 한 묶음으로 그려 가지를 친다.
    const nets = new Map();
    for (const wire of wires) {
      const isSignal = wire.kind === 'signal';
      const id = isSignal ? `signal ${terminalKey(wire.from)}` : `port ${wire.network}|${wire.node}`;
      const ends = (isSignal ? [wire.from, wire.to] : wire.ends).map((end) => this.terminal(end)).filter(Boolean);
      const known = nets.get(id);
      if (known) known.ends.push(...ends.slice(1));
      else nets.set(id, { id, isSignal, domain: isSignal ? 'signal' : wire.domain, ends });
    }
    this.nets = [...nets.values()].filter((net) => net.ends.length > 1);
    const boxes = [...this.shapes.values()].map(({ x, y, halfWidth, halfHeight }) => ({ left: x - halfWidth, right: x + halfWidth, top: y - halfHeight, bottom: y + halfHeight }));
    // 선이 이름과 접지 기호를 가리지 않게 한다.
    const names = [...this.shapes.values()].map(({ x, y, halfHeight }) => ({ left: x - GRID, right: x + GRID, top: y + halfHeight + GRID, bottom: y + halfHeight + GRID }));
    const grounds = this.file.data.grounds.map((end) => this.terminal(end)).filter(Boolean).map(({ x, y, out: [dx, dy] }) => ({ left: x + dx * GRID, right: x + dx * GRID, top: y + Math.min(dy, 0) * GRID, bottom: y + (dy < 0 ? 0 : GRID) }));
    this.routes = routeAll(boxes, this.nets, [...names, ...grounds]);
    this.paint();
  }

  terminal(end) { return this.spots?.get(terminalKey(end)) ?? null; }

  // ---- 그리기 ----

  paint() {
    if (!this.file.data || !this.shapes) return;
    this.aim();
    this.paintWires();
    this.layers.blocks.replaceChildren(...[...this.shapes.values()].map((shape) => this.drawBlock(shape)));
    this.layers.grounds.replaceChildren(...this.file.data.grounds.map((end) => this.terminal(end)).filter(Boolean).map((spot) => this.drawGround(spot)));
    this.paintTerminals();
    this.paintLink();
    this.hint.textContent = this.link ? '이을 단자를 누르십시오. 그만두려면 Esc를 누르십시오.'
      : this.file.data.blocks.length ? '' : '왼쪽 목록에서 블록을 끌어 놓으십시오. 그다음 단자에서 단자로 선을 끄십시오.';
    this.hint.hidden = !this.hint.textContent;
  }

  paintWires() {
    this.layers.wires.replaceChildren(...this.nets.map((net) => {
      const lines = this.routes.get(net.id) ?? [], text = lines.map(lineText).join('');
      const joints = this.jointsOf(net, lines);
      const names = net.ends.map((end) => `${this.shapes.get(end.block).block.name} ${end.name}`).join(', ');
      return draw('g', { class: `wire domain-${net.domain}${this.wire === net.id ? ' chosen' : ''}`, 'data-wire': net.id }, draw('title', {}, names),
        draw('path', { class: 'hit', d: text }), draw('path', { class: 'line', d: text }), ...joints.map(([x, y]) => draw('circle', { class: 'joint', cx: x, cy: y, r: 3.5 })),
        ...(net.isSignal ? net.ends.slice(1).map((end) => this.arrow(end)) : []));
    }));
  }

  // 가지가 갈라지는 점: 앞의 선 위에서 끝나는 점 가운데 단자가 아닌 것.
  jointsOf(net, lines) {
    return lines.map((line) => line.at(-1)).filter(([x, y]) => !net.ends.some((end) => end.x === x && end.y === y));
  }

  arrow({ x, y, out: [dx, dy] }) {
    return draw('path', { class: 'arrow', d: `M${x} ${y}L${x + dx * 9 - dy * 4.5} ${y + dy * 9 + dx * 4.5}L${x + dx * 9 + dy * 4.5} ${y + dy * 9 - dx * 4.5}Z` });
  }

  drawBlock({ block, x, y, turn, halfWidth, halfHeight, terminals }) {
    const entry = this.file.entry(block) ?? { type: block.type };
    const symbol = draw('g', { class: 'symbol' }, symbolGroup(entry));
    const isLine = Boolean(symbol.querySelector('path')); // 글자 기호는 돌리지 않는다.
    if (isLine && turn) symbol.setAttribute('transform', `rotate(${turn})`);
    const main = this.mainValue(block, entry);
    const below = halfHeight + 15;
    // 단자가 셋 이상이면 어느 것이 무엇인지 이름을 적는다.
    const names = terminals.length > 2 ? terminals.map((terminal) => this.terminalName(terminal)) : [];
    return draw('g', { class: `block${this.file.selected.has(block.id) ? ' chosen' : ''}${block.problem ? ' wrong' : ''}`, transform: `translate(${x} ${y})`, 'data-block': block.id },
      draw('title', {}, [block.label || block.type, block.problem].filter(Boolean).join('\n')),
      draw('rect', { x: -halfWidth, y: -halfHeight, width: 2 * halfWidth, height: 2 * halfHeight, rx: 4 }), symbol, ...names,
      draw('text', { class: 'name', y: below, 'text-anchor': 'middle' }, block.name),
      ...(main ? [draw('text', { class: 'main-value', y: below + 14, 'text-anchor': 'middle' }, main)] : []));
  }

  // 짧은 이름은 블록 안에, 긴 이름은 기호를 가리지 않게 블록 밖의 선 옆에 적는다. 신호 이름은 선 아래에 두어 위 단자의 접지 기호와 겹치지 않는다.
  terminalName({ x, y, out: [dx, dy], name, side }) {
    const width = [...name].reduce((sum, letter) => sum + (letter > '\u00ff' ? 2 : 1), 0);
    const text = name.length > 8 ? `${name.slice(0, 7)}…` : name;
    if (width < 3) return draw('text', { class: 'terminal-name', x: x - dx * 8, y: y - dy * 12 + 3.5, 'text-anchor': dx < 0 ? 'start' : dx > 0 ? 'end' : 'middle' }, text);
    return draw('text', { class: 'terminal-name', x: dx ? x + dx * 9 : x + 6, y: dx ? y + (side === 'port' ? -5 : 12) : y + dy * 13 + 3.5, 'text-anchor': dx < 0 ? 'end' : 'start' }, text);
  }

  // 이름 아래에 보일 값: 파일에 적은 첫 수.
  mainValue(block, entry) {
    const known = (entry.values ?? []).find((value) => typeof (block.values[value.key] ?? value.default) === 'number');
    return known ? siText(block.values[known.key] ?? known.default, known.unit, 4) : '';
  }

  drawGround(spot) {
    const [dx, dy] = spot.out, x = spot.x + dx * GRID / 2, y = spot.y + dy * GRID / 2;
    // 기준 표시는 늘 아래를 본다. 블록 위쪽의 단자에서만 위로 뒤집는다.
    const down = dy < 0 ? -1 : 1, drop = dy ? 0 : 8;
    const line = `M${spot.x} ${spot.y}L${x} ${y}V${y + down * drop}`, base = y + down * drop;
    const id = `ground ${terminalKey(spot)}`;
    return draw('g', { class: `ground${this.wire === id ? ' chosen' : ''}`, 'data-wire': id }, draw('title', {}, '기준 (접지)'),
      draw('path', { class: 'hit', d: `${line}M${x - 8} ${base + down * 3}H${x + 8}` }),
      draw('path', { class: 'line', d: `${line}M${x - 8} ${base}H${x + 8}M${x - 5} ${base + down * 3.5}H${x + 5}M${x - 2} ${base + down * 7}H${x + 2}` }));
  }

  paintTerminals() {
    const joined = new Set([...this.nets.flatMap((net) => net.ends), ...this.file.data.grounds].map(terminalKey));
    this.layers.terminals.replaceChildren(...[...this.spots.values()].map((spot) => {
      const key = terminalKey(spot);
      const state = !this.link ? '' : key === terminalKey(this.link.from) ? ' from' : this.canJoin(this.link.from, spot) ? ' possible' : ' impossible';
      const isTarget = this.link?.target && terminalKey(this.link.target) === key;
      const circle = draw('circle', { class: `terminal domain-${spot.domain}${joined.has(key) ? ' joined' : ''}${state}${isTarget ? ' target' : ''}`, cx: spot.x, cy: spot.y, r: isTarget ? 7 : 4.5, 'data-terminal': key });
      circle.append(draw('title', {}, `${this.shapes.get(spot.block).block.name} ${spot.name}${spot.unit ? ` (${spot.unit})` : ''}`));
      return circle;
    }));
  }

  paintLink() {
    const { link } = this;
    if (!link?.point) return this.layers.front.replaceChildren(...(this.marquee ? [draw('rect', { class: 'marquee', ...this.marquee })] : []));
    const from = this.terminal(link.from), to = link.target ?? { x: link.point[0], y: link.point[1] };
    this.layers.front.replaceChildren(draw('path', { class: `link domain-${from.domain}`, d: `M${from.x} ${from.y}L${from.x + from.out[0] * GRID} ${from.y + from.out[1] * GRID}L${to.x} ${to.y}` }));
  }

  // ---- 보는 자리 ----

  aim() {
    const { x, y, scale } = this.camera;
    this.world.setAttribute('transform', `translate(${x} ${y}) scale(${scale})`);
    this.root.style.setProperty('--grid', `${GRID * scale * (scale < 0.6 ? 5 : 1)}px`);
    this.root.style.setProperty('--grid-x', `${x}px`);
    this.root.style.setProperty('--grid-y', `${y}px`);
  }

  toDiagram(event) {
    const box = this.svg.getBoundingClientRect(), { x, y, scale } = this.camera;
    return [(event.clientX - box.left - x) / scale, (event.clientY - box.top - y) / scale];
  }

  zoom(factor, center) {
    const { width, height } = this.svg.getBoundingClientRect(), { camera } = this;
    const [cx, cy] = center ?? [width / 2, height / 2];
    const scale = Math.min(Math.max(camera.scale * factor, SCALES[0]), SCALES[1]), change = scale / camera.scale;
    this.camera = { scale, x: cx - (cx - camera.x) * change, y: cy - (cy - camera.y) * change };
    this.aim();
    this.closeMenu();
  }

  fit() {
    const { width, height } = this.svg.getBoundingClientRect(), shapes = [...(this.shapes?.values() ?? [])];
    if (!width || !shapes.length) {
      this.camera = { x: Math.round(width / 2), y: Math.round(height / 2), scale: 1 };
      return this.aim();
    }
    const left = Math.min(...shapes.map((shape) => shape.x - shape.halfWidth)) - 50, right = Math.max(...shapes.map((shape) => shape.x + shape.halfWidth)) + 50;
    const top = Math.min(...shapes.map((shape) => shape.y - shape.halfHeight)) - 40, bottom = Math.max(...shapes.map((shape) => shape.y + shape.halfHeight)) + 50;
    const scale = Math.min(1.25, Math.max(SCALES[0], Math.min(width / (right - left), height / (bottom - top))));
    this.camera = { scale, x: width / 2 - scale * (left + right) / 2, y: height / 2 - scale * (top + bottom) / 2 };
    this.aim();
  }

  // 보이는 자리의 가운데에서 가장 가까운 빈자리.
  freePlace(entry) {
    const box = this.svg.getBoundingClientRect(), { camera } = this;
    return this.emptyPlace(entry, snap((box.width / 2 - camera.x) / camera.scale), snap((box.height / 2 - camera.y) / camera.scale));
  }

  emptyPlace(entry, x, y) {
    const mine = shapeOf(entry), shapes = [...(this.shapes?.values() ?? [])];
    const isFree = (cx, cy) => shapes.every((shape) => Math.abs(shape.x - cx) >= shape.halfWidth + mine.halfWidth + 2 * GRID || Math.abs(shape.y - cy) >= shape.halfHeight + mine.halfHeight + 2 * GRID);
    for (let ring = 0; ring < 60; ring++) {
      for (let dx = -ring; dx <= ring; dx++) {
        for (const dy of Math.abs(dx) === ring ? Array.from({ length: 2 * ring + 1 }, (_, index) => index - ring) : [-ring, ring]) {
          if (isFree(x + dx * 2 * GRID, y + dy * 2 * GRID)) return [x + dx * 2 * GRID, y + dy * 2 * GRID, 0];
        }
      }
    }
    return [x, y, 0];
  }

  // ---- 잇기 ----

  canJoin(a, b) {
    if (terminalKey(a) === terminalKey(b)) return false;
    if (a.side === 'port' || b.side === 'port') return a.side === b.side && a.domain === b.domain;
    return a.side !== b.side;
  }

  // 마우스 가까이의 단자. 잇는 중이면 이을 수 있는 단자만 본다.
  nearTerminal([x, y], isTouch = false) {
    const limit = (isTouch ? 2 : 1) * NEAR_PX / this.camera.scale;
    let best = null, least = limit;
    for (const spot of this.spots.values()) {
      const distance = Math.hypot(spot.x - x, spot.y - y);
      if (distance < least && (!this.link || this.canJoin(this.link.from, spot))) [best, least] = [spot, distance];
    }
    return best;
  }

  startLink(from) {
    this.link = { from, point: null, target: null };
    this.wire = null;
    if (this.file.selected.size) this.file.select([]); else this.paint();
  }

  stopLink() {
    this.closeMenu();
    if (!this.link) return;
    this.link = null;
    this.paint();
  }

  finishLink(target) {
    const from = plain(this.link.from);
    this.stopLink();
    return this.file.edit({ connect: [from, target === 'ground' ? target : plain(target)] });
  }

  isJoined(spot) {
    const key = terminalKey(spot);
    return this.nets.some((net) => net.ends.some((end) => terminalKey(end) === key)) || this.file.data.grounds.some((end) => terminalKey(end) === key);
  }

  // 단자를 누르면 나오는 단추: 접지에 잇기, 떼기.
  openMenu(spot) {
    const { x, y, scale } = this.camera;
    const isGrounded = this.file.data.grounds.some((end) => terminalKey(end) === terminalKey(spot));
    const button = (text, onclick) => make('button', { type: 'button', onclick }, text);
    const items = [
      spot.side === 'port' && !isGrounded ? button('접지에 잇기 (G)', () => this.finishLink('ground')) : null,
      this.isJoined(spot) ? button('떼기', () => { this.stopLink(); this.file.edit({ disconnect: plain(spot) }); }) : null,
    ].filter(Boolean);
    this.menu.replaceChildren(make('span', { className: 'weak' }, `${this.shapes.get(spot.block).block.name} ${spot.name}${spot.unit ? ` (${spot.unit})` : ''}`), ...items);
    this.menu.hidden = false;
    const box = this.root.getBoundingClientRect();
    this.menu.style.left = `${Math.min(Math.max(spot.x * scale + x + 12, 4), Math.max(4, box.width - this.menu.offsetWidth - 4))}px`;
    this.menu.style.top = `${Math.min(Math.max(spot.y * scale + y + 14, 4), Math.max(4, box.height - this.menu.offsetHeight - 4))}px`;
  }

  closeMenu() { this.menu.hidden = true; }

  // ---- 고른 것 바꾸기 ----

  remove() {
    const { wire } = this;
    if (wire) {
      this.wire = null;
      if (wire.startsWith('ground ')) return this.file.edit({ disconnect: plain(this.spots.get(wire.slice(7))) });
      const net = this.nets.find((one) => one.id === wire);
      if (net) return this.file.edit(...(net.isSignal ? net.ends.slice(1) : net.ends.slice(0, -1)).map((end) => ({ disconnect: plain(end) })));
    }
    const ids = [...this.file.selected];
    return ids.length ? this.file.edit(...ids.map((id) => ({ remove: id }))) : null;
  }

  turn() {
    const ids = [...this.file.selected];
    if (ids.length) this.file.edit(...ids.map((id) => { const { x, y, turn } = this.shapes.get(id); return { move: id, place: [x, y, (turn + 90) % 360] }; }));
  }

  shift(dx, dy) {
    const { file } = this, ids = [...file.selected];
    // 빨리 여러 번 누르면 앞의 옮기기가 끝난 자리에서 이어서 옮긴다.
    file.waiting.then(() => file.edit(...ids.filter((id) => file.block(id)).map((id) => { const [x, y, turn] = file.block(id).place; return { move: id, place: [x + dx, y + dy, turn] }; })));
  }

  async copy() {
    const blocks = [...this.file.selected].map((id) => this.file.block(id));
    if (!blocks.length) return;
    const reply = await this.file.edit(...blocks.map(({ type, model, kind, values, place: [x, y, turn] }) => ({ add: type, model, kind, values, place: [x + 2 * GRID, y + 6 * GRID, turn] })));
    if (reply?.added) this.file.select(reply.added);
  }

  // ---- 마우스, 터치, 키 ----

  listen() {
    const { svg } = this;
    svg.addEventListener('pointerdown', (event) => this.press(event));
    svg.addEventListener('pointermove', (event) => this.drag(event));
    svg.addEventListener('pointerup', (event) => this.release(event));
    svg.addEventListener('pointercancel', (event) => this.cancel(event));
    svg.addEventListener('contextmenu', (event) => event.preventDefault());
    svg.addEventListener('wheel', (event) => {
      event.preventDefault();
      const box = svg.getBoundingClientRect();
      this.zoom(Math.exp(-event.deltaY * (event.ctrlKey ? 0.01 : 0.0015)), [event.clientX - box.left, event.clientY - box.top]);
    }, { passive: false });
    svg.addEventListener('keydown', (event) => this.pressKey(event));
    this.root.addEventListener('dragover', (event) => {
      if (!event.dataTransfer.types.includes(DRAG_KIND)) return;
      event.preventDefault();
      event.dataTransfer.dropEffect = 'copy';
    });
    this.root.addEventListener('drop', (event) => this.drop(event));
  }

  async drop(event) {
    const text = event.dataTransfer.getData(DRAG_KIND);
    if (!text) return;
    event.preventDefault();
    const [x, y] = this.toDiagram(event).map(snap), wanted = JSON.parse(text);
    await this.file.catalog();
    const entry = this.file.entry(wanted);
    await this.file.waiting; // 앞에 놓은 블록과 겹치지 않게 한다.
    if (entry) await this.file.addBlock(entry, this.emptyPlace(entry, x, y));
    focusOn(this.svg);
  }

  press(event) {
    this.pointers.set(event.pointerId, [event.clientX, event.clientY]);
    this.svg.setPointerCapture(event.pointerId);
    focusOn(this.svg);
    if (this.pointers.size === 2) return this.startPinch();
    if (this.pointers.size > 2) return;
    const point = this.toDiagram(event), start = [event.clientX, event.clientY], isTouch = event.pointerType === 'touch';
    const base = { point, start, isTouch, adds: event.shiftKey || event.ctrlKey || event.metaKey, camera: { ...this.camera } };
    if (event.button !== 0) { this.act = { ...base, kind: 'pan' }; return; }
    const spot = this.nearTerminal(point, isTouch);
    if (this.link) { // 앞에서 단자를 눌러 두었다. 놓을 때 잇는다.
      this.link.point = point;
      this.link.target = spot;
      this.closeMenu();
      this.act = { ...base, kind: 'link', isSecond: true };
      return this.paint();
    }
    this.closeMenu();
    // elementFromPoint는 그림의 요소를 준다. 포인터를 붙잡아도 바뀌지 않는다.
    const element = event.target.closest?.('[data-block], [data-wire]');
    const id = element?.dataset.block;
    const isInside = id && this.isDeepInside(id, point);
    if (spot && !isInside) {
      this.startLink(spot);
      this.act = { ...base, kind: 'link' };
    } else if (id) {
      const chosen = this.file.selected;
      const wasChosen = chosen.has(id);
      if (base.adds) this.file.select(wasChosen ? [...chosen].filter((other) => other !== id) : [...chosen, id]);
      else if (!wasChosen) this.file.select([id]);
      this.act = { ...base, kind: 'move', id, wasChosen };
    } else if (element?.dataset.wire) {
      this.wire = element.dataset.wire;
      if (this.file.selected.size) this.file.selected = new Set();
      this.app.tell('diagram-selection');
      this.act = { ...base, kind: 'none' };
    } else {
      this.act = { ...base, kind: isTouch ? 'pan' : 'marquee' };
    }
  }

  // 작은 배율에서는 단자의 잡는 범위가 블록을 덮는다. 블록의 안쪽은 늘 블록을 고른다.
  isDeepInside(id, [x, y]) {
    const shape = this.shapes.get(id);
    return Math.abs(x - shape.x) < shape.halfWidth - 10 && Math.abs(y - shape.y) < shape.halfHeight - 6;
  }

  drag(event) {
    if (this.pointers.has(event.pointerId)) this.pointers.set(event.pointerId, [event.clientX, event.clientY]);
    const { act } = this;
    if (act?.kind === 'pinch') return this.pinch();
    if (!act && this.link) {
      this.link.point = this.toDiagram(event);
      this.link.target = this.nearTerminal(this.link.point);
      if (this.menu.hidden || Math.hypot(this.link.point[0] - this.link.from.x, this.link.point[1] - this.link.from.y) * this.camera.scale > 220) this.closeMenu();
      this.paintTerminals();
      return this.paintLink();
    }
    if (!act) return;
    const far = [event.clientX - act.start[0], event.clientY - act.start[1]];
    if (!act.isMoving && Math.hypot(...far) < MOVE_PX * (act.isTouch ? 2 : 1)) return;
    act.isMoving = true;
    const point = this.toDiagram(event);
    if (act.kind === 'pan') {
      this.camera = { ...act.camera, x: act.camera.x + far[0], y: act.camera.y + far[1] };
      this.aim();
    } else if (act.kind === 'link' && this.link) {
      this.link.point = point;
      this.link.target = this.nearTerminal(point, act.isTouch);
      this.paintTerminals();
      this.paintLink();
    } else if (act.kind === 'marquee') {
      const [a, b] = [act.point, point];
      this.marquee = { x: Math.min(a[0], b[0]), y: Math.min(a[1], b[1]), width: Math.abs(a[0] - b[0]), height: Math.abs(a[1] - b[1]) };
      this.paintLink();
    } else if (act.kind === 'move') {
      const [dx, dy] = [snap(point[0] - act.point[0]), snap(point[1] - act.point[1])];
      if (act.last?.[0] === dx && act.last?.[1] === dy) return;
      act.last = [dx, dy];
      if (!this.file.selected.has(act.id)) this.file.select([act.id]);
      for (const id of this.file.selected) { const [x, y, turn] = this.file.block(id).place; this.moved.set(id, [x + dx, y + dy, turn]); }
      this.frame ??= requestAnimationFrame(() => { this.frame = null; if (this.file.data) this.place(); });
    }
  }

  release(event) {
    this.pointers.delete(event.pointerId);
    const { act } = this;
    if (act?.kind === 'pinch') { if (!this.pointers.size) this.act = null; return; }
    this.act = null;
    if (!act) return;
    if (act.kind === 'link' && this.link) {
      if (this.link.target) this.finishLink(this.link.target);
      else if (act.isMoving || act.isSecond) this.stopLink();
      else this.openMenu(this.link.from); // 누르기만 했다. 다음에 누르는 단자에 잇는다.
    } else if (act.kind === 'move') {
      if (this.moved.size && act.last?.some(Boolean)) {
        const moves = [...this.moved].map(([id, place]) => ({ move: id, place }));
        // 앞의 고치기가 끝날 때까지 새 자리에 보인다. 실패하면 파일의 자리로 돌아간다.
        this.file.edit(...moves);
      } else {
        this.moved.clear();
        if (!act.isMoving && act.wasChosen && !act.adds) this.file.select([act.id]);
      }
    } else if (act.kind === 'marquee') {
      const box = this.marquee;
      this.marquee = null;
      const inside = !box ? [] : [...this.shapes.values()].filter(({ x, y }) => x >= box.x && x <= box.x + box.width && y >= box.y && y <= box.y + box.height).map(({ block }) => block.id);
      this.wire = null;
      this.file.select(act.adds ? [...this.file.selected, ...inside] : inside);
    } else if (act.kind === 'pan' && !act.isMoving && event.pointerType === 'touch') {
      this.wire = null;
      this.file.select([]);
    }
  }

  cancel(event) {
    this.pointers.delete(event.pointerId);
    this.act = null;
    this.marquee = null;
    this.moved.clear();
    this.stopLink();
    if (this.file.data) this.place();
  }

  startPinch() {
    this.marquee = null;
    this.moved.clear();
    this.stopLink();
    this.place();
    const [a, b] = [...this.pointers.values()];
    this.act = { kind: 'pinch', camera: { ...this.camera }, middle: [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], length: Math.hypot(a[0] - b[0], a[1] - b[1]) || 1 };
  }

  pinch() {
    if (this.pointers.size < 2) return;
    const [a, b] = [...this.pointers.values()], { camera, middle, length } = this.act, box = this.svg.getBoundingClientRect();
    const scale = Math.min(Math.max(camera.scale * Math.hypot(a[0] - b[0], a[1] - b[1]) / length, SCALES[0]), SCALES[1]), change = scale / camera.scale;
    const now = [(a[0] + b[0]) / 2 - box.left, (a[1] + b[1]) / 2 - box.top], was = [middle[0] - box.left, middle[1] - box.top];
    this.camera = { scale, x: now[0] - (was[0] - camera.x) * change, y: now[1] - (was[1] - camera.y) * change };
    this.aim();
  }

  pressKey(event) {
    const isCommand = event.ctrlKey || event.metaKey, key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
    const arrow = { ArrowLeft: [-GRID, 0], ArrowRight: [GRID, 0], ArrowUp: [0, -GRID], ArrowDown: [0, GRID] }[key];
    const work = isCommand ? { z: () => this.file.undo(), d: () => this.copy(), a: () => this.file.select(this.file.data.blocks.map((block) => block.id)) }[key]
      : arrow && this.file.selected.size ? () => this.shift(...arrow)
      : { Delete: () => this.remove(), Backspace: () => this.remove(), r: () => this.turn(), Escape: () => this.escape(), g: () => this.link?.from.side === 'port' && this.finishLink('ground'),
        '+': () => this.zoom(1.25), '=': () => this.zoom(1.25), '-': () => this.zoom(0.8), 0: () => this.fit() }[key];
    if (!work || event.altKey) return;
    event.preventDefault();
    work();
  }

  escape() {
    if (this.link) return this.stopLink();
    this.wire = null;
    this.file.select([]);
  }
}

const focusOn = (svg) => svg.focus({ preventScroll: true });
