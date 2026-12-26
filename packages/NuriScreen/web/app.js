// 화면의 시작점. 연 형상과 고른 면, 화면 모양을 들고 있다가 바뀌면 패널에 알린다.
// 패널 하나는 panels/<이름>.js 하나다. 패널을 더하려면 그 파일을 만들고 look/layout.json에 이름을 적는다.

import { call, watch } from './operations.js';
import { make } from './dom.js';
import { icon } from './tool_icons.js';
import { Layout } from './layout.js';
import { ModelFile } from './model.js';
import { AssemblyFile } from './assembly.js';
import { View3D } from './view3d.js';
import { SketchEditor } from './sketch_editor.js';
import { CaseFile } from './case_file.js';
import { conditionMarks } from './conditions.js';
import { ContactParts } from './contacts.js';
import { ResultView } from './result_view.js';
import { ModelGuide } from './model_guide.js';
import { DiagramFile } from './diagram.js';
import { DiagramView } from './diagram_view.js';

const byId = (id) => document.getElementById(id);
const CASE_PANELS = ['conditions', 'settings', 'results', 'history']; // CAD 모델을 열면 감추는 패널
const SHAPE_PANELS = ['faces', 'selection']; // 1D 그림을 열면 CASE_PANELS와 함께 감추는 패널
const DIAGRAM_PANELS = ['blocks', 'block', 'simulation', 'graph']; // 1D 그림을 열 때만 보이는 패널
export const faceKey = (face) => `${face.shape}:${face.number}`;

class App extends EventTarget {
  constructor() {
    super();
    this.opensDefaultLook = new URLSearchParams(location.search).get('look') === 'default';
    this.shape = null;          // shape_mesh의 답
    this.selected = [];         // [{ shape, number }]
    this.case = new CaseFile(this); // 연 케이스 파일. 형상만 열었으면 this.case.data가 null이다.
    this.contacts = new ContactParts(this); // 접촉 해석의 부품과 맞닿은 쌍
    this.featureLabels = [];    // 작은 특징의 이름표 (결과 패널이 정한다)
    this.marks = { colors: new Map(), labels: [] }; // 고정과 하중의 색과 이름표
    this.model = new ModelFile(this); // 연 CAD 모델
    this.assembly = new AssemblyFile(this); // 연 조립품
    this.diagram = new DiagramFile(this); // 연 1D 케이스. 다른 파일이면 this.diagram.data가 null이다.
  }

  on(name, handler) { this.addEventListener(name, (event) => handler(event.detail)); }
  tell(name, detail) { this.dispatchEvent(new CustomEvent(name, { detail })); }

  // 오류를 사람이 읽는 줄로 보인다.
  fail(error) {
    console.error(error);
    this.notice([error.message, error.hint].filter(Boolean).join(' '), true);
  }

  notice(text, isWarning = false, ...buttons) {
    const line = byId('notice');
    line.hidden = !text;
    line.replaceChildren(make('span', { className: isWarning ? 'warning' : '', textContent: text }), ...buttons,
      make('button', { type: 'button', textContent: '닫기', onclick: () => { line.hidden = true; } }));
  }

  // ---- 형상 ----

  async open(path, keepCamera = false) {
    const turn = this.opening = (this.opening ?? 0) + 1;
    this.target = path; // 열려는 파일. 늦게 온 다른 파일의 답은 버린다.
    if (!keepCamera) this.message('파일을 읽는 중입니다…');
    try {
      if (path.toLowerCase().endsWith('.toml')) {
        const { data, path: shown } = await call('case_read', { path });
        if (turn !== this.opening) return;
        if (data?.case?.solver === 'system') return await this.openDiagram(shown, turn);
      }
      const shape = await call('shape_mesh', { path });
      const drawn = shape.shapes.map((mesh, index) => ({ mesh, index })).filter(({ mesh }) => mesh.data_file);
      const parts = await Promise.all(drawn.map(async ({ mesh, index }) => {
        const reply = await fetch(`/data/${mesh.data_file.split('/').at(-1)}`);
        if (!reply.ok) throw new Error('형상의 삼각형을 읽지 못했습니다.');
        return { mesh: { ...mesh, index }, buffer: await reply.arrayBuffer() };
      }));
      if (turn !== this.opening) return;
      this.target = path = shape.path;
      await this.case.read(shape.path);
      if (turn !== this.opening) return;
      const keepsView = keepCamera && (this.sketch.isOpen || Boolean(this.shape?.shapes.length)); // 비어 있던 화면에서는 새 형상에 맞춘다. 스케치를 그리는 동안에는 보는 자리를 바꾸지 않는다.
      const before = this.shape;
      this.shape = { ...shape, shapes: parts.map(({ mesh }) => mesh) };
      this.result.hide();
      this.view.setShapes(parts, keepsView);
      this.marks = conditionMarks(this);
      this.closeDiagram();
      // 형상만 열었을 때는 해석을 고를 공간을 온전히 쓴다. 저장한 배치는 바꾸지 않는다.
      this.showPanels(['conditions'], !shape.is_model && !shape.is_assembly);
      this.showPanels(['settings', 'results', 'history'], Boolean(this.case.data));
      this.showTools();
      this.select(keepCamera ? this.sameFaces(before) : []);
      const notes = shape.shapes.map((mesh) => mesh.faces_note).filter(Boolean);
      this.message(parts.length ? '' : shape.is_model ? '형상을 아직 만들지 않았습니다.' : shape.is_assembly ? '왼쪽 "조립품"에서 부품을 더하십시오.' : notes.join('\n'));
      this.showName(path);
      this.stopShapeWatch?.();
      const files = [...new Set([path, ...(shape.step ? [shape.step] : []), ...(shape.imports ?? []), ...shape.shapes.flatMap((mesh) => mesh.files), ...(this.case.check?.shape_sources ?? [])])];
      this.stopShapeWatch = watch(files, (changed) => this.filesChanged(path, changed));
      this.tell('shape');
      this.tell('case');
      await this.model.follow(shape.is_model ? path : null);
      await this.assembly.follow(shape.is_assembly ? path : null);
      if (parts.length && notes.length) this.notice(notes.join(' '));
    } catch (error) {
      if (turn !== this.opening) return;
      if (!keepCamera) this.message('형상을 열지 못했습니다.');
      this.fail(error);
    }
  }

  showName(path) {
    byId('file-title').textContent = document.title = path.split('/').at(-1);
    const address = new URL(location);
    address.searchParams.set('file', path);
    history.replaceState(null, '', address);
  }

  showPanels(names, isShown) {
    for (const name of names) this.layout.setAbsent(name, !isShown);
  }

  // ---- 1D 그림 ----

  async openDiagram(path, turn) {
    this.target = path;
    await this.diagram.read(path);
    if (turn !== this.opening) return;
    this.shape = null;
    this.result.hide();
    this.view.setShapes([], false);
    this.marks = { colors: new Map(), labels: [] };
    this.case.clear();
    this.select([]);
    this.message('');
    this.showName(path);
    this.stopShapeWatch?.();
    this.stopShapeWatch = watch([path], () => this.diagramChanged(path));
    await this.model.follow(null);
    await this.assembly.follow(null);
    if (turn !== this.opening) return;
    this.showPanels([...CASE_PANELS, ...SHAPE_PANELS], false);
    this.showPanels(DIAGRAM_PANELS, true);
    this.showTools();
    this.tell('case'); // 앞의 케이스를 보이던 패널을 비운다.
    this.diagramView.fit();
  }

  closeDiagram() {
    this.showPanels(DIAGRAM_PANELS, false);
    this.showPanels(SHAPE_PANELS, true);
    if (!this.diagram.data) return;
    this.diagram.clear();
    this.tell('diagram');
    this.tell('diagram-selection');
  }

  async diagramChanged(path) {
    if (this.target !== path) return;
    try {
      await this.diagram.follow();
    } catch {
      if (this.target === path) await this.open(path, true); // 지웠거나, 1D 케이스가 아니게 되었다.
    }
  }

  // 케이스의 조건만 바뀌었으면 형상을 다시 읽지 않는다.
  async filesChanged(path, changed) {
    if (this.target !== path) return; // 다른 파일을 여는 중이다. 앞의 파일을 다시 열지 않는다.
    // 형상을 만든 CAD 모델만 바뀌었으면 형상은 그대로다. 오래되었다고 알리기만 한다.
    const drawnFrom = new Set(this.shape?.shapes.flatMap((mesh) => mesh.files)), isAside = (file) => file === path || (this.case.check?.shape_sources ?? []).includes(file) && !drawnFrom.has(file);
    if (changed.every(isAside) && this.case.data) {
      const before = this.case.shapeText();
      await this.case.follow(changed.some((file) => file !== path));
      if (this.target !== path || (this.case.data && this.case.shapeText() === before)) return;
    }
    await this.open(path, true);
  }

  // 케이스를 다시 읽었거나 고쳤을 때.
  caseChanged() {
    this.marks = conditionMarks(this);
    this.paintFaces();
    this.showLabels();
    this.tell('case');
  }

  message(text) {
    this.messageBox.textContent = text;
    this.messageBox.hidden = !text;
  }

  face({ shape, number }) { return this.shape?.shapes[shape]?.faces[number - 1]; }

  // 앞의 형상에서 고른 면을 새 형상에서 찾는다. 다시 만들면 면 번호가 바뀌므로 이름으로 찾는다.
  // 같은 이름이 여럿이면 가운데가 가장 가까운 면이고, 이름이 없으면 가운데가 그대로인 면이다.
  sameFaces(before) {
    const found = new Map();
    for (const { shape, number } of this.selected) {
      const old = before?.shapes[shape]?.faces[number - 1];
      if (!old) continue;
      const away = (face) => Math.hypot(...face.center_m.map((value, axis) => value - old.center_m[axis]));
      const [nearest] = (this.shape.shapes[shape]?.faces ?? []).filter((face) => face.name === old.name && face.kind === old.kind).sort((one, other) => away(one) - away(other));
      if (nearest && (old.name || away(nearest) < 1e-9)) found.set(faceKey({ shape, number: nearest.number }), { shape, number: nearest.number });
    }
    return [...found.values()];
  }

  // 케이스 파일에 적을 면 목록. 같은 이름의 면을 모두 골랐으면 이름을, 아니면 번호를 쓴다.
  caseFaces(shape) {
    const all = this.shape.shapes[shape].faces;
    const chosen = new Set(this.selected.filter((place) => place.shape === shape).map((place) => place.number));
    const isWhole = (name) => name && all.every((face) => face.name !== name || chosen.has(face.number));
    return [...new Set([...chosen].map((number) => all[number - 1]).map((face) => (isWhole(face.name) ? JSON.stringify(face.name) : String(face.number))))];
  }

  select(faces) {
    this.selected = faces;
    this.paintFaces();
    this.showLabels();
    this.tell('selection');
  }

  paintFaces() {
    const keys = new Set(this.selected.map(faceKey));
    this.view.colorFaces((face) => (keys.has(faceKey(face)) ? '--face-selected' : this.marks.colors.get(faceKey(face)) ?? null));
  }

  toggleFace(face, adds) {
    const key = faceKey(face), wasSelected = this.selected.some((other) => faceKey(other) === key);
    const rest = this.selected.filter((other) => faceKey(other) !== key);
    if (adds) this.select(wasSelected ? rest : [...rest, face]);
    else this.select(wasSelected && !rest.length ? [] : [face]);
  }

  showLabels() {
    const shows = this.look?.layout.view.labels, keys = new Set(this.selected.map(faceKey));
    if (this.result.shown) return this.view.setLabels(shows ? [...this.result.labels, ...this.featureLabels] : []);
    const chosen = this.selected.map((place) => ({ point: this.face(place).center_m, direction: this.face(place).normal, text: `면 ${this.face(place).name || place.number}` }));
    // 고른 면에는 고른 면의 이름표만 둔다. 화살표가 있는 이름표는 화살표 끝에 있어서 겹치지 않는다.
    this.view.setLabels(shows ? [...chosen, ...this.featureLabels, ...this.marks.labels.filter((label) => label.arrow || !keys.has(label.key))] : []);
  }

  // ---- 화면 모양 ----

  async readLook() {
    this.showLook(await call('ui_read', this.opensDefaultLook ? { default: true } : {}));
  }

  showLook(look) {
    this.look = look;
    this.layout.apply(look.layout);
    this.view.show(look.layout.view);
    this.showLabels();
    this.showTools();
    if (!this.opensDefaultLook) this.loadTheme();
    if (look.problems.length) this.notice(`화면 모양 파일에 틀린 값이 있어 처음 값으로 보입니다: ${look.problems.map(({ where, message }) => `${where} — ${message}`).join(' / ')}`, true);
    this.tell('look');
  }

  // 새 CSS를 다 읽은 뒤에 바꿔서, 색이 깜박이지 않게 한다.
  loadTheme() {
    const turn = this.themeTurn = (this.themeTurn ?? 0) + 1;
    const fresh = make('link', { rel: 'stylesheet', href: `/ui/theme.css?${Date.now()}-${turn}` });
    fresh.addEventListener('load', () => {
      if (turn !== this.themeTurn) return fresh.remove();
      byId('own-theme').remove();
      fresh.id = 'own-theme';
      document.documentElement.removeAttribute('style');
      this.view.refreshTheme();
    });
    byId('own-theme').after(fresh);
  }

  // 색을 고르는 동안 저장하기 전에 먼저 보인다.
  previewTheme(name, value) {
    document.documentElement.style.setProperty(`--${name}`, value);
    this.view.refreshTheme();
  }

  async editLook(changes) {
    if (this.opensDefaultLook) {
      this.notice('처음 모양으로 연 화면에서는 모양을 저장하지 않습니다.', true);
      return this.readLook();
    }
    try {
      const look = await call('ui_edit', { ...changes, author: 'gui' });
      this.showLook(look);
      return look;
    } catch (error) {
      this.fail(error);
      await this.readLook().catch(() => {});
    }
  }

  // ---- 위쪽 단추 ----

  // 집중 보기는 잠깐 패널을 가리기만 한다. 저장한 배치와 되돌리기 기록에는 남기지 않는다.
  setFocusView(enabled) {
    this.layout.frame.classList.toggle('focus-view', enabled);
    this.showTools();
    byId('tools').querySelector('[data-tool="focus"]').focus();
  }

  async openPanel(name) {
    const panel = this.look.layout.panels[name];
    const opening = panel.hidden || this.layout.frame.classList.contains('focus-view');
    this.layout.frame.classList.remove('focus-view');
    if (panel.hidden || !opening) {
      await this.editLook({ layout: { panels: { [name]: { hidden: !opening } } } });
    } else this.showTools();
    const target = this.layout.panels.get(name).element;
    if (target.hidden) return;
    target.tabIndex = -1;
    target.focus({ preventScroll: true });
    target.scrollIntoView({ block: 'nearest' });
  }

  showTools() {
    const { panels, view } = this.look.layout, tools = byId('tools');
    const focused = this.layout.frame.classList.contains('focus-view');
    const active = tools.contains(document.activeElement) ? document.activeElement.dataset.tool : null;
    const button = (name, text, hint, onclick, pressed, drawing = name) => make('button', {
      type: 'button', title: hint, 'data-tool': name, onclick, 'aria-pressed': pressed,
    }, icon(drawing), make('span', {}, text));
    const toggle = (text, name) => button(name, text, text + ' 표시 전환', () => this.editLook({ layout: { view: { [name]: !view[name] } } }), String(view[name]));
    const hidden = Object.entries(panels).filter(([name, panel]) => panel.hidden && name !== 'look' && !this.layout.absent.has(name));
    const views = this.diagram.data ? [
      button('fit', '맞추기', '회로 전체 보기', () => this.diagramView.fit()),
      button('larger', '크게', '회로 확대', () => this.diagramView.zoom(1.25)),
      button('smaller', '작게', '회로 축소', () => this.diagramView.zoom(0.8)),
      button('undo', '되돌리기', '마지막 회로 편집 취소', () => this.diagram.undo()),
    ] : [
      button('fit', '맞추기', '전체 형상 맞추기 (0)', () => this.view.fit()),
      ...[['비스듬히', 'corner'], ['앞', 'front'], ['오른쪽', 'right'], ['위', 'top']].map(([text, name]) =>
        button(name, text, text === '비스듬히' ? '비스듬히 보기' : text + '에서 보기', () => this.view.look(name))),
      toggle('모서리', 'edges'), toggle('면 이름표', 'labels'),
    ];
    tools.setAttribute('aria-label', this.diagram.data ? '회로 보기' : '3D 보기');
    tools.replaceChildren(...views,
      ...hidden.map(([name, panel]) => button(name, panel.title + ' 열기', panel.title + ' 패널 열기', () => this.openPanel(name), undefined, 'panel')),
      button('focus', focused ? '패널 복원' : '집중 보기', focused ? '원래 배치로 돌아가기 (Esc)' : '작업 영역만 크게 보기',
        () => this.setFocusView(!focused), String(focused), focused ? 'restore' : 'focus'),
      button('look', '화면 바꾸기', '배치와 색, 글자 크기 설정', () => this.openPanel('look'), String(!panels.look.hidden && !focused)));
    if (active) [...tools.children].find((item) => item.dataset.tool === active)?.focus({ preventScroll: true });
  }

  async start() {
    const pick = (face, event, place) => { if (this.guide.pick(face, event)) return; if (this.result.pick(place)) return face && !this.result.isSection ? this.select([face]) : null; if (face) this.toggleFace(face, event.shiftKey || event.ctrlKey || event.metaKey || this.addsFaces || this.assembly.isSecond(face)); else if (!event.shiftKey) this.select([]); };
    this.messageBox = make('p', { className: 'message' });
    this.view = new View3D(byId('view'), { pick, hover: (face) => this.tell('hover', face), restored: () => this.shape && this.open(this.shape.path, true) });
    this.result = new ResultView(this, byId('view')); // 3D에 그린 결과
    byId('view').append(this.messageBox);
    this.diagramView = new DiagramView(byId('view'), this);
    this.sketch = new SketchEditor(this); // 3D 보기 위에서 그리는 스케치
    this.guide = new ModelGuide(this); // 평면 고르기와 그려 둔 스케치
    this.message('왼쪽 목록에서 부품이나 1D 회로를 고르십시오.');
    this.layout = new Layout(byId('frame'), (layout) => this.editLook({ layout }));
    window.addEventListener('keydown', (event) => {
      if (event.key !== 'Escape' || event.defaultPrevented || event.isComposing || this.sketch.isOpen || this.guide.isPicking) return;
      if (event.target.closest?.('input, select, textarea, [contenteditable], dialog, [role="alertdialog"]')) return;
      if (this.layout.frame.classList.contains('focus-view')) this.setFocusView(false);
    });
    const look = await call('ui_read', { default: this.opensDefaultLook });
    await Promise.all(Object.keys(look.layout.panels).map(async (name) => {
      const panel = await import(`./panels/${name}.js`);
      panel.show(this.layout.add(name), this);
    }));
    this.showLook(look);
    this.model.showPanels();
    this.assembly.showPanels();
    this.showPanels([...DIAGRAM_PANELS, ...CASE_PANELS, ...SHAPE_PANELS], false);
    this.showTools();
    if (this.opensDefaultLook) {
      this.notice('처음 모양으로 열었습니다. 바꾼 모양은 그대로 남아 있습니다.', false,
        make('button', { type: 'button', textContent: '내 모양으로 열기', onclick: () => this.leaveDefaultLook() }),
        make('button', { type: 'button', textContent: '처음 모양으로 바꾸기', onclick: () => call('ui_edit', { reset: true, author: 'gui' }).then(() => this.leaveDefaultLook(), (error) => this.fail(error)) }));
    } else {
      watch(look.files, () => this.readLook());
    }
    const file = new URLSearchParams(location.search).get('file');
    if (file) await this.open(file);
  }

  leaveDefaultLook() {
    const address = new URL(location);
    address.searchParams.delete('look');
    location.href = address;
  }
}

const app = new App();
app.start().catch((error) => app.fail(error));
window.nuri = app; // 자동 시험과 브라우저 콘솔에서 쓴다.
