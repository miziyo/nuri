// 접촉 해석과 조립품의 진동, 흔들기 해석의 조건: 부품이 맞닿은 자리마다의 접촉, 부품마다의 재질, 볼트 조임. 고정과 하중은 부품이 하나인 해석과 같다.

import { call } from './operations.js';
import { make, short } from './dom.js';
import { facesOf, fixedOf, forceText, loadsOf } from './conditions.js';
import { button, exact, group, numberInput, numberRow, weak } from './condition_cards.js';
import { shaking, structure, vibration } from './structure_conditions.js';

const TYPE_TEXTS = { bonded: '붙임 (떨어지지 않음)', friction: '마찰 (떨어지고 미끄러짐)', frictionless: '마찰 없음 (떨어지고 미끄러짐)', none: '잇지 않음' };
const FIRST_FRICTION = 0.2; // 기름을 바르지 않은 강철끼리의 흔한 값. 카드에서 고친다.
const area = (place) => `${short(place.area_m2 * 1e6)} mm²`;

function placeText(place) {
  if (!place) return '맞닿은 면을 찾지 못했습니다. 부품의 자리를 확인하십시오.';
  if (place.state === 'overlapping') return `${short(-place.lowest_gap_m * 1000)} mm 겹침, 마주 보는 넓이 ${area(place)}`;
  if (place.state === 'touching') return `맞닿음, 마주 보는 넓이 ${area(place)}`;
  return `${short(place.lowest_gap_m * 1000)} mm 떨어짐, 마주 보는 넓이 ${area(place)}`;
}

export const contact = {
  ...structure,
  title: '접촉 해석',
  about: '맞닿은 부품들의 변형, 응력, 접촉 압력',
  materialNote: '부품마다 다른 재질은 아래의 "부품마다의 재질"에서 정합니다. 항복 강도는 결과를 판정할 때만 씁니다.',
  missing,
  cautions,
  sections: (app, redraw) => sections(app, redraw, structure),
};

// 볼트로 조이거나 일정한 하중을 준 채 흔든다. 밀고 있는 자리만 이어서 흔든다.
export const contactShaking = {
  ...shaking,
  about: '맞닿은 부품들을 흔들 때 얼마나 떨리고 힘을 받는지',
  materialNote: contact.materialNote,
  missing: (app) => [...shaking.missing(app), ...splitForces(app)],
  cautions,
  sections: (app, redraw) => sections(app, redraw, shaking),
};

// 조립품의 고유 진동. 떨어질 수 있는 자리는 볼트와 일정한 하중이 밀고 있는 곳만 잇는다.
export const contactVibration = {
  ...vibration,
  about: '맞닿은 부품들이 크게 떨리는 진동수 (고유 진동수)',
  materialNote: '부품마다 다른 재질은 아래의 "부품마다의 재질"에서 정합니다. 단단하고 가벼울수록 진동수가 높습니다.',
  missing: (app) => [...vibration.missing(app), ...splitForces(app)],
  cautions: (app) => [...vibration.cautions(app), ...cautions(app), ...unpressed(app)],
  sections: (app, redraw) => sections(app, redraw, { sections: vibration.assemblySections }),
};

// 떨어질 수 있는 접촉은 누르는 것이 있어야 이어진다.
function unpressed(app) {
  const { contacts, case: { data } } = app;
  const isPressed = loadsOf(app).length || data.bolt?.length || data.body?.gravity?.some((value) => value) || fixedOf(app).some((entry) => entry.displacement) || contacts.hasPressFit;
  const canOpen = contacts.list.some((pair) => ['friction', 'frictionless'].includes(contacts.typeOf(pair)));
  return canOpen && !isPressed ? ['누르는 것이 없습니다. 이대로 풀면 마찰로 닿은 부품을 잇지 않습니다. 볼트를 조이거나 누르는 하중을 정하십시오.'] : [];
}

// 힘은 부품 하나의 면에만 줄 수 있다. 여러 부품의 면에 나눈 비율을 정할 수 없기 때문이다.
const isSplitForce = (app, entry) => Array.isArray(entry.force) && new Set(facesOf(app, entry).map((place) => `${place.shape}:${app.face(place).solid}`)).size > 1;

const splitForces = (app) => loadsOf(app).flatMap((entry, index) => (isSplitForce(app, entry) ? [`하중 ${index + 1}의 힘이 여러 부품에 걸쳐 있습니다. 부품마다 하중을 따로 만드십시오.`] : []));

function missing(app) {
  const { data } = app.case, found = [];
  if (!fixedOf(app).length) found.push('고정할 면을 정하십시오.');
  const isMoved = data.body?.gravity?.some((value) => value) || fixedOf(app).some((entry) => entry.displacement);
  // 접촉을 찾는 동안에는 억지 끼움인지 아직 모른다.
  if (app.contacts.found && !loadsOf(app).length && !data.bolt?.length && !isMoved && !app.contacts.hasPressFit) found.push('하중이나 볼트 조임을 정하십시오. 억지로 끼운 부품이면 겹친 자리의 접촉을 "마찰 없음"이나 "마찰"로 바꾸십시오.');
  return [...found, ...splitForces(app)];
}

function cautions(app) {
  const { contacts } = app, isBondedOverlap = (pair) => pair.place?.state === 'overlapping' && contacts.typeOf(pair) === 'bonded';
  const lines = contacts.list.filter(isBondedOverlap).map(({ parts }) => `${parts.join('와(과) ')}은(는) 겹쳐 있는데 붙임입니다. 붙이면 조이는 압력이 생기지 않습니다. 나사로 이어진 자리면 그대로 두십시오.`);
  const isHeld = (name) => contacts.list.every((pair) => !pair.parts.includes(name) || ['bonded', 'none'].includes(contacts.typeOf(pair)));
  return [...lines, ...(app.case.data.bolt ?? []).filter((bolt) => contacts.found && isHeld(bolt.part)).map((bolt) => `볼트 ${bolt.part}이(가) 다른 부품에 붙어 있습니다. 볼트가 누르는 자리의 접촉을 "마찰"로 바꾸십시오.`)];
}

// `base`는 고정과 하중을 그리는 해석이다.
function sections(app, redraw, base) {
  const file = app.case, { contacts } = app, drawBase = base.sections(app, redraw);
  let materials = [];
  call('material_list').then((found) => { materials = found.materials; redraw(); }, (error) => app.fail(error));
  app.on('contacts', redraw);

  // ---- 접촉 ----

  function contactCard(pair) {
    const { parts, entry, place } = pair, title = parts.join(' ↔ ');
    const automatic = `자동: ${TYPE_TEXTS[place?.automatic ?? 'none']}`;
    const coefficient = entry?.friction_coefficient ?? FIRST_FRICTION;
    const type = make('select', { 'aria-label': `${title} 접촉의 종류`, className: 'grow', onchange: () => contacts.setType(parts, type.value || null, coefficient) },
      make('option', { value: '', selected: !entry }, automatic), ...Object.entries(TYPE_TEXTS).map(([name, text]) => make('option', { value: name, selected: entry?.type === name }, text)));
    const save = (value) => (value > 0 ? contacts.setType(parts, 'friction', value) : app.notice('마찰 계수는 0보다 커야 합니다.', true));
    const faces = (place?.faces ?? []).flatMap((numbers, side) => facesOf(app, { part: parts[side], faces: numbers }));
    return make('div', { className: 'card contact' }, make('strong', {}, title), make('p', { className: place ? 'weak' : 'warning' }, placeText(place)), make('div', { className: 'row' }, type),
      entry?.type === 'friction' ? numberRow('마찰 계수', numberInput(`${title} 마찰 계수`, coefficient, { min: 0 }, save)) : null,
      make('div', { className: 'row' }, button('면 보기', () => app.select(faces), { disabled: !faces.length, 'aria-label': `${title} 맞닿은 면 보기` })));
  }

  function drawContacts() {
    if (contacts.problem) return group('맞닿은 부품', make('p', { className: 'warning' }, [contacts.problem.message, contacts.problem.hint].filter(Boolean).join(' ')));
    if (!contacts.found) return group('맞닿은 부품', make('p', { role: 'status' }, '맞닿은 면을 찾는 중입니다…'));
    const { list } = contacts;
    return group('맞닿은 부품', ...list.map(contactCard), list.length ? weak('떨어지거나 미끄러질 수 있는 자리는 "마찰"이나 "마찰 없음"으로 바꾸십시오. 붙임보다 풀이가 오래 걸립니다.') : make('p', { className: 'warning' }, '맞닿은 부품이 없습니다. 조립품에서 부품을 맞추십시오.'));
  }

  // ---- 부품마다의 재질 ----

  function drawMaterials() {
    if (!contacts.names.length) return null;
    const keys = structure.materialKeys.map(([key]) => key);
    const rows = contacts.names.map((name) => {
      const now = contacts.materialOf(name), same = now && materials.find((entry) => keys.every((key) => entry.case[key] === now[key]));
      const choose = (event) => contacts.setMaterial(name, materials.find((entry) => entry.name === event.target.value)?.case ?? null);
      return make('div', { className: 'row keep' }, make('span', { className: 'grow' }, name), make('select', { 'aria-label': `${name}의 재질`, onchange: choose },
        make('option', { value: '', selected: !now }, '위의 재질'), now && !same ? make('option', { value: '-', selected: true, disabled: true }, '직접 적은 값') : null,
        ...materials.map((entry) => make('option', { value: entry.name, selected: entry === same }, entry.description))));
    });
    return group('부품마다의 재질', ...rows);
  }

  // ---- 볼트 ----

  const draft = { part: '', force: '' }; // 새 볼트의 값은 케이스에 적기 전까지 여기에 둔다.

  function drawBolts() {
    const bolts = file.data.bolt ?? [], rest = contacts.names.filter((name) => !bolts.some((bolt) => bolt.part === name));
    const cards = bolts.map((bolt, index) => {
      const place = (data) => (data.bolt ?? []).findIndex((entry) => entry.part === bolt.part) + 1;
      const save = (value) => (value > 0 ? file.edit((data) => (place(data) ? [{ set: `bolt[${place(data)}].force`, value }] : [])) : app.notice('조이는 힘은 0보다 커야 합니다.', true));
      return make('div', { className: 'card load' }, make('strong', {}, `${bolt.part}: ${forceText(bolt.force)}으로 조임`), numberRow('조이는 힘 (N)', numberInput(`${bolt.part}를 조이는 힘`, bolt.force, { min: 0 }, save)),
        make('div', { className: 'row' }, button('지우기', () => file.edit((data) => (place(data) ? [{ remove: `bolt[${place(data)}]` }] : [])), { 'aria-label': `볼트 ${index + 1} 지우기` })));
    });
    if (!rest.includes(draft.part)) draft.part = rest.find((name) => /bolt|screw|볼트/i.test(name)) ?? rest[0] ?? '';
    const add = async (event) => {
      event.preventDefault();
      const force = Number(draft.force);
      if (!(force > 0)) return app.notice('조이는 힘을 0보다 큰 수로 적으십시오.', true);
      const kept = { ...draft };
      draft.force = '';
      if (!await file.edit({ append: 'bolt', value: { part: draft.part, force: exact(force) } })) Object.assign(draft, kept);
    };
    const form = rest.length ? make('form', { className: 'row', onsubmit: add },
      make('select', { 'aria-label': '볼트인 부품', className: 'grow', onchange: (event) => { draft.part = event.target.value; } }, ...rest.map((name) => make('option', { value: name, selected: name === draft.part }, name))),
      make('input', { type: 'number', step: 'any', min: 0, value: draft.force, 'aria-label': '볼트를 조이는 힘', oninput: (event) => { draft.force = event.target.value; } }), make('span', {}, 'N'),
      make('button', { type: 'submit' }, '볼트 조이기')) : null;
    return group('볼트 조임', ...cards, form, weak('너트가 따로 있으면 볼트와 너트의 접촉은 붙임으로 두십시오. 머리와 너트가 판을 누르는 자리는 마찰로 바꾸십시오.'));
  }

  return () => [drawMaterials(), drawContacts(), ...drawBase(), drawBolts()].filter(Boolean);
}
