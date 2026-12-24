// 패널 "조립품": 부품을 더하고, 맞춤을 고치거나 끄고, 겹친 부품을 보인다. 새 맞춤은 3D 위의 막대에서 만든다 (model_guide.js).

import { call } from '../operations.js';
import { facts, make, refill, short } from '../dom.js';
import { errorTexts } from '../built_file.js';
import { FLAT_MATES, MATE_TEXTS } from '../assembly.js';
import { button, group, weak } from '../condition_cards.js';
import { analysisStart } from '../new_analysis.js';

const AXES = ['x', 'y', 'z'];
const textBox = (label, value, save, settings = {}) => make('input', { type: 'text', value: value === undefined ? '' : String(value), 'aria-label': label, className: 'grow',
  onchange: (event) => save(event.target.value.trim()), ...settings });

export function show(body, app) {
  const assembly = app.assembly;
  const state = make('div', { className: 'group state' }), parts = make('ol', { className: 'list' }), mates = make('ol', { className: 'list' });
  const files = make('select', { 'aria-label': '더할 부품의 파일', className: 'grow' });
  const add = button('부품 더하기', async () => {
    if (!files.value) return app.notice('더할 CAD 모델이나 STEP이 없습니다. 먼저 부품을 만들거나 파일을 폴더에 넣으십시오.', true);
    add.disabled = true;
    try {
      await assembly.addPart(files.value, files.selectedOptions[0].dataset.kind === 'assembly');
    } finally {
      add.disabled = false;
    }
  }, { className: 'main' });
  const start = analysisStart(app), analyses = group('해석하기', start.element);
  const undo = button('되돌리기', () => assembly.undo(), { title: 'Ctrl+Z' });
  const redo = button('다시 하기', () => assembly.redo(), { title: 'Ctrl+Y' });
  const build = button('다시 만들기', () => assembly.build());
  body.append(state, make('div', { className: 'row' }, undo, redo, build),
    group('부품 더하기', make('div', { className: 'row tight' }, files, add)), group('부품', parts), group('맞춤', mates), analyses);

  // 부품으로 쓸 파일. CAD 모델이 만든 STEP은 모델로 고른다. 다른 조립품은 한 덩어리로 넣는다.
  async function readFiles() {
    if (!assembly.path) return;
    try {
      const found = (await call('file_list')).files;
      const made = new Set(found.filter((file) => ['model', 'assembly'].includes(file.kind)).map((file) => file.path.replace(/\.toml$/i, '.step')));
      const usable = found.filter(({ kind, path }) => kind === 'model' || (kind === 'assembly' && path !== assembly.path) || (/\.(step|stp)$/i.test(path) && !made.has(path)));
      const before = files.value;
      files.replaceChildren(...usable.map(({ path, kind }) => make('option', { value: path, selected: path === before, 'data-kind': kind }, kind === 'assembly' ? `${path} (조립품)` : path)));
    } catch (error) {
      app.fail(error);
    }
  }

  function drawState() {
    const { built, problem, building, read } = assembly;
    const lines = [];
    if (building) lines.push(make('p', { role: 'status' }, '부품을 맞추는 중입니다…'));
    else if (problem) {
      const { text, detail } = errorTexts(problem);
      lines.push(make('p', { className: 'warning', role: 'alert' }, text), detail ? make('details', { className: 'weak' }, make('summary', {}, '자세히'), detail) : null, weak('3D에는 앞에 맞춘 모습이 보입니다.'));
    } else if (read && !assembly.parts.length) lines.push(make('p', {}, '빈 조립품입니다. 부품을 더하십시오.'));
    else if (read?.step.state === 'old') lines.push(weak('STEP이 조립품이나 부품의 파일보다 오래되었습니다. "다시 만들기"를 누르십시오.'));
    if (built && !problem && !building) {
      lines.push(facts([['부피의 합', `${short(built.volume_mm3, 6)} mm³`], ['크기', `${built.size_mm.map((size) => short(size)).join(' × ')} mm`]]));
      lines.push(...(built.overlaps ?? []).map(({ parts: pair, volume_mm3: volume }) => make('div', { className: 'row tight' },
        make('p', { className: 'warning grow' }, `${pair.join('와(과) ')}이(가) ${short(volume)} mm³ 겹칩니다.`), button('보기', () => app.assembly.selectFaces((face) => pair.includes(face.solid)), { 'aria-label': `${pair.join(', ')} 겹침 보기` }))));
      if (built.overlaps?.length) lines.push(weak('억지로 끼우는 자리라면 그대로 두십시오.'));
    }
    state.replaceChildren(...lines.filter(Boolean));
    state.hidden = !lines.length;
    build.disabled = Boolean(building) || !assembly.hasShape;
    undo.disabled = !read?.can_undo;
    redo.disabled = !read?.can_redo;
  }

  // ---- 부품 ----

  function freedomText(part) {
    if (assembly.isFixed(part)) return '고정';
    const freedom = assembly.freedom(part.id);
    return freedom === undefined ? '' : freedom ? `움직임 ${freedom}개` : '자리 정해짐';
  }

  function threeBoxes(part, key, text, placeholder) {
    const values = part[key] ?? [0, 0, 0];
    const save = (axis) => (value) => assembly.changePart(part, { [key]: values.map((old, index) => (index === axis ? value || 0 : old)) });
    return make('div', { className: 'row' }, make('span', { className: 'weak' }, text),
      make('div', { className: 'row tight grow' }, ...AXES.map((name, axis) => textBox(`${part.id} ${text} ${name}`, values[axis], save(axis), { placeholder }))));
  }

  function partDetails(part) {
    const isOnly = assembly.isFixed(part) && part.fixed !== true; // 고정한 부품이 없어서 고정된 첫 부품
    const fixed = make('input', { type: 'checkbox', checked: assembly.isFixed(part), disabled: isOnly, 'aria-label': `${part.id} 고정하기`, onchange: () => assembly.changePart(part, { fixed: fixed.checked || undefined }) });
    return make('div', { className: 'group details' }, make('div', { className: 'row' }, make('label', {}, fixed, '움직이지 않게 고정'), button('부품 파일 열기', () => app.open(part.file), { title: part.file })),
      threeBoxes(part, 'at', '맞추기 전의 자리', '0 mm'), threeBoxes(part, 'turn', '맞추기 전에 돌리는 각 (도)', '0'));
  }

  function partItem(part) {
    const { id } = part, isChosen = assembly.chosen === id;
    const isShown = make('input', { type: 'checkbox', checked: !assembly.hidden.has(id), 'aria-label': `부품 ${id} 보이기`, title: '끄면 3D에서만 숨깁니다. 덮인 면을 고를 때 씁니다.', onchange: () => assembly.show(id, isShown.checked) });
    return make('li', { className: `feature${assembly.hidden.has(id) ? ' later' : ''}` }, make('div', { className: 'row tight' }, isShown,
      make('button', { type: 'button', className: 'grow', 'data-part': id, 'aria-pressed': String(isChosen), title: part.file, onclick: () => assembly.choose(isChosen ? null : id, !isChosen) },
        make('span', { className: 'name' }, id), make('span', { className: 'weak' }, freedomText(part))),
      button('×', () => assembly.remove(id), { title: '지우기', 'aria-label': `부품 ${id} 지우기` })), isChosen ? partDetails(part) : null);
  }

  // ---- 맞춤 ----

  function mateDetails(mate) {
    const types = FLAT_MATES.includes(mate.type) ? FLAT_MATES : [mate.type];
    const type = make('select', { 'aria-label': `${mate.id} 종류`, disabled: types.length === 1, onchange: () => assembly.changeType(mate, type.value) },
      ...types.map((name) => make('option', { value: name, selected: name === mate.type }, MATE_TEXTS[name])));
    const size = mate.type === 'angle' ? ['각도 (도)', textBox(`${mate.id} 각도`, mate.angle, (value) => assembly.changeMate(mate, { angle: value || 0 }))]
      : mate.type === 'coaxial' ? null : ['띄운 거리', textBox(`${mate.id} 거리`, mate.distance, (value) => assembly.changeMate(mate, { distance: value || undefined }), { placeholder: '0 mm' })];
    return make('div', { className: 'group details' }, make('div', { className: 'row' }, make('span', { className: 'weak' }, '종류'), type),
      size ? make('div', { className: 'row' }, make('span', { className: 'weak' }, size[0]), size[1]) : null);
  }

  function mateItem(mate) {
    const { id } = mate, isChosen = assembly.chosen === id, wrong = assembly.problem?.where?.match(/^mate\.([^.]+)/)?.[1] === id;
    const isOn = make('input', { type: 'checkbox', checked: !mate.off, 'aria-label': `맞춤 ${id} 켜기`, title: '끄면 이 맞춤을 쓰지 않습니다. 파일에는 남습니다.' });
    isOn.addEventListener('change', async () => {
      if (!await assembly.changeMate(mate, { off: !isOn.checked || undefined })) isOn.checked = !isOn.checked;
    });
    return make('li', { className: `feature${mate.off ? ' off' : ''}` }, make('div', { className: 'row tight' }, isOn,
      make('button', { type: 'button', className: 'grow', 'data-mate': id, 'aria-pressed': String(isChosen), onclick: () => assembly.choose(isChosen ? null : id, !isChosen) },
        make('span', { className: wrong ? 'name warning' : 'name' }, `${MATE_TEXTS[mate.type] ?? mate.type} (${id})${wrong ? ' 문제' : ''}`, make('small', { className: 'weak' }, (mate.faces ?? []).join(' ↔ ')))),
      button('×', () => assembly.remove(id), { title: '지우기', 'aria-label': `맞춤 ${id} 지우기` })), isChosen ? mateDetails(mate) : null);
  }

  // 부품이 둘 이상이고 STEP이 새것일 때만 해석을 만든다.
  function drawAnalyses() {
    const { step, is_assembly: isAssembly, shapes } = app.shape ?? {};
    const isReady = Boolean(isAssembly && shapes.length && assembly.parts.length > 1 && assembly.read?.step.state === 'current' && !assembly.building && !assembly.problem);
    analyses.hidden = !isReady;
    if (isReady) start.show(step);
  }

  function draw() {
    if (!assembly.path) return;
    drawState();
    drawAnalyses();
    refill(parts, ...(assembly.parts.length ? assembly.parts.map(partItem) : [make('li', { className: 'weak' }, '아직 부품이 없습니다.')]));
    refill(mates, ...(assembly.mates.length ? assembly.mates.map(mateItem) : [make('li', { className: 'weak' }, '아직 맞춤이 없습니다.')]));
  }

  app.on('assembly', draw);
  app.on('shape', drawAnalyses);
  app.on('assembly-choice', draw);
  app.on('files', readFiles);
  let shownPath = null;
  app.on('assembly', () => {
    if (assembly.path === shownPath) return;
    shownPath = assembly.path;
    readFiles();
  });
}
