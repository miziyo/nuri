// 패널 "화면 바꾸기": 패널의 자리, 색과 글자, 저장한 모양을 바꾼다. 모두 조작 ui_edit을 부른다.

import { make } from '../dom.js';

const AREA_TEXTS = { left: '왼쪽', right: '오른쪽', top: '위', bottom: '아래', float: '떠 있음' };
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);
const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });

export function show(body, app) {
  const presets = make('div', { className: 'row' }), panels = make('div', { className: 'group' }), theme = make('div', { className: 'group' });
  const undo = button('되돌리기', () => app.editLook({ undo: true }));
  const name = make('input', { type: 'text', placeholder: '새 이름', maxLength: 40, className: 'grow', 'aria-label': '저장할 이름' });
  const css = make('textarea', { spellcheck: false, 'aria-label': 'CSS', placeholder: '.bar h1 { font-size: 2em; }' });
  let cssShown = '';
  const save = make('form', { className: 'row', onsubmit: async (event) => {
    event.preventDefault();
    if (name.value.trim() && await app.editLook({ save_as: name.value.trim() })) name.value = '';
  } }, name, make('button', { type: 'submit' }, '지금 모양 저장'));
  body.append(
    group('모양', presets, make('div', { className: 'row' }, undo, button('처음 모양으로', () => app.editLook({ reset: true }))), save),
    group('패널', make('p', { className: 'weak' }, '패널의 이름 줄을 끌어도 옮길 수 있습니다.'), panels),
    group('색과 글자', theme),
    group('CSS로 더 바꾸기', make('p', { className: 'weak' }, '화면이 이상해지면 주소 끝에 ?look=default를 붙여 여십시오.'), css,
      make('div', { className: 'row' }, button('적용', () => app.editLook({ css: css.value })))));

  function drawPresets() {
    const { own, built_in: builtIn } = app.look.presets;
    presets.replaceChildren(
      ...builtIn.filter((preset) => !own.includes(preset)).map((preset) => button(preset, () => app.editLook({ use: preset }))),
      ...own.map((preset) => make('span', { className: 'row' }, button(preset, () => app.editLook({ use: preset })),
        button('지우기', () => app.editLook({ remove_preset: preset }), { 'aria-label': `저장한 모양 ${preset} 지우기` }))));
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
      return make('div', { className: 'row' }, make('span', { className: 'grow', title: `--${entry.name}` }, entry.text), ...inputs,
        button('처음 값', () => change(null), { disabled: entry.value === entry.default, 'aria-label': `${entry.text} 처음 값으로` }));
    }));
  }

  app.on('look', () => {
    drawPresets();
    // 이 패널에서 글을 적는 동안에는 칸을 다시 만들지 않는다.
    if (!panels.contains(document.activeElement) || document.activeElement.type !== 'text') drawPanels();
    if (!theme.contains(document.activeElement) || document.activeElement.type !== 'text') drawTheme();
    if (css.value === cssShown) css.value = app.look.css;
    cssShown = app.look.css;
  });
}
