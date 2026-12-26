// 패널 "화면 바꾸기": 패널의 자리, 색과 글자, 저장한 모양을 바꾼다. 모두 조작 ui_edit을 부른다.

import { make } from '../dom.js';

const AREA_TEXTS = { left: '왼쪽', right: '오른쪽', top: '위', bottom: '아래', float: '떠 있음' };
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });

// 키보드로 열었을 때도 취소에 먼저 초점을 둔다. Esc와 취소는 저장 파일을 건드리지 않는다.
function confirmPreset(question, action) {
  return new Promise((resolve) => {
    const dialog = make('dialog', { className: 'preset-question', 'aria-labelledby': 'preset-question-title' },
      make('h3', { id: 'preset-question-title' }, question),
      make('div', { className: 'row' },
        button('취소', () => dialog.close(), { autofocus: true }),
        button(action, () => dialog.close('apply'), { className: 'main' })));
    dialog.addEventListener('close', () => {
      dialog.remove();
      resolve(dialog.returnValue === 'apply');
    }, { once: true });
    document.body.append(dialog);
    dialog.showModal();
  });
}

export function show(body, app) {
  const presets = make('div', { className: 'row' }), panels = make('div', { className: 'group' }), theme = make('div', { className: 'group' });
  const undo = button('되돌리기', () => app.editLook({ undo: true }));
  const name = make('input', { type: 'text', placeholder: '새 이름', maxLength: 40, className: 'grow', 'aria-label': '저장할 이름' });
  const css = make('textarea', { spellcheck: false, 'aria-label': 'CSS', placeholder: '.bar h1 { font-size: 2em; }' });
  let cssShown = '';
  const save = make('form', { className: 'row', onsubmit: async (event) => {
    event.preventDefault();
    const preset = name.value.trim();
    if (!preset) return name.focus();
    if (app.look.presets.own.includes(preset)) {
      const overwrite = await confirmPreset('‘' + preset + '’을 지금 모양으로 바꿀까요?', '덮어쓰기');
      if (!overwrite) return name.focus();
    }
    if (await app.editLook({ save_as: preset }) && name.value.trim() === preset) name.value = '';
  } }, name, make('button', { type: 'submit' }, '지금 모양 저장'));
  // 숫자 입력은 한 번에 저장한다. 편집 중 다른 곳에서 바뀐 항목까지 덮어쓰지 않는다.
  const sizes = new Map();
  const sizeFields = make('div', { className: 'size-fields' });
  for (const area of ['left', 'right', 'top', 'bottom']) {
    const title = AREA_TEXTS[area] + (area === 'left' || area === 'right' ? ' 너비' : ' 높이');
    const input = make('input', { type: 'number', min: 60, max: 4000, step: 'any', required: true });
    input.addEventListener('input', () => { input.dataset.edited = 'yes'; });
    sizes.set(area, input);
    sizeFields.append(make('label', {}, title + ' (px)', input));
  }
  const report = make('span', { role: 'status', className: 'weak' });
  const apply = make('button', { type: 'submit' }, '크기 적용');
  const form = make('form', { className: 'group' }, sizeFields, make('div', { className: 'row' }, apply, report));
  form.addEventListener('submit', async (event) => {
    event.preventDefault();
    const areas = {};
    for (const [area, input] of sizes) {
      if (input.dataset.edited) areas[area] = { size: input.valueAsNumber };
    }
    if (!Object.keys(areas).length || apply.disabled) return;
    apply.disabled = true;
    const result = await app.editLook({ layout: { areas } });
    apply.disabled = false;
    const done = result && Object.entries(areas).every(([key, change]) => result.layout.areas[key].size === change.size);
    report.textContent = done ? '크기를 저장했습니다.' : '크기를 저장하지 못했습니다.';
    if (!done) return;
    for (const [area, input] of sizes) {
      if (input.valueAsNumber === areas[area]?.size) delete input.dataset.edited;
    }
  });
  const jump = make('div', { className: 'jump' });
  body.append(jump,
    group('모양', presets, make('div', { className: 'row' }, undo, button('처음 모양으로', () => app.editLook({ reset: true }))), save),
    group('자리 크기', make('p', { className: 'weak' }, '좁은 창에서는 작업 영역을 남기고 자동으로 줄입니다.'), form),
    group('패널', make('p', { className: 'weak' }, '패널의 이름 줄을 끌어도 옮길 수 있습니다.'), panels),
    group('색과 글자', theme),
    group('CSS로 더 바꾸기', make('p', { className: 'weak' }, '화면이 이상해지면 주소 끝에 ?look=default를 붙여 여십시오.'), css,
      make('div', { className: 'row' }, button('적용', () => app.editLook({ css: css.value })))));

  for (const heading of body.querySelectorAll(':scope > .group > h3')) {
    heading.tabIndex = -1;
    jump.append(button(heading.textContent.replace('로 더 바꾸기', ''), () => {
      heading.focus({ preventScroll: true });
      body.scrollTop += heading.getBoundingClientRect().top - body.getBoundingClientRect().top - 6;
    }));
  }
  sizeFields.addEventListener('input', () => { report.textContent = ''; });

  async function removePreset(preset) {
    if (await confirmPreset('저장한 모양 ‘' + preset + '’을 지울까요?', '지우기')) {
      await app.editLook({ remove_preset: preset });
      name.focus();
    }
  }

  function drawPresets() {
    const { own, built_in: builtIn } = app.look.presets;
    presets.replaceChildren(
      ...builtIn.filter((preset) => !own.includes(preset)).map((preset) => button(preset, () => app.editLook({ use: preset }))),
      ...own.map((preset) => make('span', { className: 'row' }, button(preset, () => app.editLook({ use: preset })),
        button('지우기', () => removePreset(preset), { 'aria-label': `저장한 모양 ${preset} 지우기` }))));
    undo.disabled = !app.look.can_undo;
  }

  function drawPanels() {
    const all = Object.entries(app.look.layout.panels).sort(([, a], [, b]) => a.area.localeCompare(b.area) || a.order - b.order);
    const change = (panel, values) => app.editLook({ layout: { panels: { [panel]: values } } });
    // 같은 자리의 이웃과 차례를 바꾼다.
    const swap = (panel, step) => {
      const same = all.filter(([, other]) => other.area === app.look.layout.panels[panel].area).map(([other]) => other);
      const at = same.indexOf(panel);
      [same[at], same[at + step]] = [same[at + step], same[at]];
      app.editLook({ layout: { panels: Object.fromEntries(same.map((other, index) => [other, { order: index + 1 }])) } });
    };
    panels.replaceChildren(...all.map(([panel, values]) => {
      const same = all.filter(([, other]) => other.area === values.area).map(([other]) => other), at = same.indexOf(panel);
      return make('div', { className: 'row tight' },
        make('input', { type: 'checkbox', checked: !values.hidden, 'aria-label': `${values.title} 보이기`, onchange: (event) => change(panel, { hidden: !event.target.checked }) }),
        make('input', { type: 'text', value: values.title, maxLength: 40, className: 'grow', 'aria-label': `${values.title} 패널의 이름`, onchange: (event) => event.target.value.trim() && change(panel, { title: event.target.value.trim() }) }),
        make('select', { 'aria-label': `${values.title}의 자리`, onchange: (event) => change(panel, { area: event.target.value }) },
          ...Object.entries(AREA_TEXTS).map(([area, text]) => make('option', { value: area, selected: area === values.area }, text))),
        button('↑', () => swap(panel, -1), { disabled: at === 0, 'aria-label': `${values.title} 앞으로` }),
        button('↓', () => swap(panel, 1), { disabled: at === same.length - 1, 'aria-label': `${values.title} 뒤로` }));
    }));
  }

  function drawTheme() {
    theme.replaceChildren(...app.look.theme.map((entry) => {
      const change = (value) => app.editLook({ theme: { [entry.name]: value } });
      const inputs = [make('input', { type: 'text', value: entry.value, className: 'grow', 'aria-label': entry.text, onchange: (event) => change(event.target.value.trim() || null) })];
      if (/^#[0-9a-f]{6}$/i.test(entry.value)) {
        inputs.unshift(make('input', { type: 'color', value: entry.value, 'aria-label': `${entry.text} 고르기`, oninput: (event) => app.previewTheme(entry.name, event.target.value), onchange: (event) => change(event.target.value) }));
      }
      return make('div', { className: 'theme-row' }, make('span', { title: `--${entry.name}` }, entry.text), ...inputs,
        button('처음 값', () => change(null), { disabled: entry.value === entry.default, 'aria-label': `${entry.text} 처음 값으로` }));
    }));
  }

  app.on('look', () => {
    for (const [area, input] of sizes) {
      if (!input.dataset.edited) input.value = app.look.layout.areas[area].size;
    }
    drawPresets();
    // 이 패널에서 글을 적는 동안에는 칸을 다시 만들지 않는다.
    if (!panels.contains(document.activeElement) || document.activeElement.type !== 'text') drawPanels();
    if (!theme.contains(document.activeElement) || document.activeElement.type !== 'text') drawTheme();
    if (css.value === cssShown) css.value = app.look.css;
    cssShown = app.look.css;
  });
}
