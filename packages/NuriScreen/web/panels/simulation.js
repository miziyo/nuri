// 패널 "풀이": 풀이 설정을 정하고, 풀고, 결과를 읽어 app.diagram.result에 둔다. 풀이는 따로 켠 프로그램이 하므로 도는 동안에도 그림을 고칠 수 있다.

import { call } from '../operations.js';
import { make, refill } from '../dom.js';
import { parseNumber, whenReleased } from './block.js';

const METHODS = [
  ['bdf', 'BDF', '대부분의 회로에 맞습니다. 빠른 변화와 느린 변화가 섞여도 잘 풉니다. 간격은 저절로 정합니다.'],
  ['ndf', 'NDF', 'BDF와 비슷하고 같은 정확도에서 조금 더 크게 나아갑니다. 간격은 저절로 정합니다.'],
  ['dopri5', 'Dormand-Prince 5차', '부드러운 움직임에 빠르고 정확합니다. 빠른 변화가 섞이면 느려집니다. 간격은 저절로 정합니다.'],
  ['rk4', 'Runge-Kutta 4차', '간격이 일정합니다. 간격 = 끝 시간 ÷ 출력 점의 수. 간격이 크면 값이 발산할 수 있습니다.'],
  ['heun', 'Heun 2차', '간격이 일정합니다. RK4보다 간단하지만 덜 정확합니다.'],
  ['euler', 'Euler 1차', '간격이 일정합니다. 가장 간단하고 오차가 큽니다. 비교할 때만 쓰십시오.'],
];
// 풀이 방법마다 쓸 수 있는 설정. packages/NuriSystem/src/case_solver.jl의 simulation_method와 같다.
const TOLERANCES = ['relative_tolerance', 'absolute_tolerance', 'maximum_step', 'auto_scale_absolute_tolerance'];
const ORDERS = ['order', 'variable_order'];
const OPTIONS = { bdf: [...TOLERANCES, ...ORDERS], ndf: [...TOLERANCES, ...ORDERS], dopri5: TOLERANCES, rk4: [], heun: [], euler: [] };
const ACTIVE = ['starting', 'running'];

const button = (text, onclick, settings = {}) => make('button', { type: 'button', textContent: text, onclick, ...settings });
const weak = (text) => make('p', { className: 'weak' }, text);
const group = (title, ...children) => make('div', { className: 'group' }, make('h3', {}, title), ...children);
const samePath = (one, other) => String(one).replaceAll('\\', '/') === String(other).replaceAll('\\', '/');
const seconds = (value) => (value < 60 ? `${Number(value.toFixed(value < 10 ? 1 : 0))}초` : `${Math.floor(value / 60)}분 ${Math.floor(value % 60)}초`);
const pause = (milliseconds) => new Promise((done) => setTimeout(done, milliseconds));

// 결과의 목록을 그리기 좋은 꼴로 바꾼다. null (NaN과 무한대)은 NaN으로, 같은 시간 목록은 하나로 둔다.
function readSeries(list) {
  const numbers = (values) => Float64Array.from(values, (value) => (typeof value === 'number' ? value : NaN));
  let times = new Float64Array();
  return list.map((one) => {
    const own = numbers(one.along_values);
    if (own.length !== times.length || own.some((time, index) => time !== times[index])) times = own;
    return { name: one.name, unit: one.unit ?? '', times, values: numbers(one.values) };
  });
}

export function show(body, app) {
  const file = app.diagram;
  const runs = new Map();   // 케이스의 경로 -> 이 화면이 지켜보는 풀이
  const drafts = new Map(); // 틀린 값을 적은 칸: 이름 -> { text, error }
  const clock = make('span');
  let shownPath = null, isDetailOpen = false;

  const now = () => runs.get(file.path);
  const isShown = () => body.offsetParent !== null;

  // ---- 풀이 ----

  async function start() {
    if (!file.data || ACTIVE.includes(now()?.state)) return;
    const { path } = file, run = { path, run_id: null, state: 'starting', from: performance.now(), problem: '', log: '' };
    runs.set(path, run);
    draw();
    try {
      if (document.activeElement?.matches('input, textarea')) document.activeElement.blur(); // 적던 값을 먼저 저장한다.
      await file.waiting;
      if (file.path !== path) { runs.delete(path); return; }
      if (drafts.size || file.data.problems.length) {
        runs.delete(path);
        if (!isShown()) app.notice(drafts.size ? '풀이 설정에 틀린 값이 있습니다.' : `풀 수 없습니다. ${file.data.problems[0].message}`, true);
        return draw();
      }
      const reply = await call('run_start', { path, revision: file.data.revision });
      Object.assign(run, { run_id: reply.run_id, note: reply.note ?? '' });
      if (!isShown()) app.notice('풀이를 시작했습니다.');
      if (run.wantsStop) stop(run);
      await follow(run);
    } catch (error) {
      if (error.code === 'conflict') await file.follow().catch(() => {});
      fail(run, error.code === 'conflict' ? '방금 다른 프로그램이 이 파일을 고쳤습니다. 새 내용을 보고 다시 푸십시오.' : [error.message, error.hint].filter(Boolean).join(' '));
    }
  }

  function fail(run, text) {
    Object.assign(run, { state: 'failed', problem: text });
    if (runs.get(run.path) !== run) return;
    draw();
    if (file.path === run.path && !isShown()) app.notice(text, true);
  }

  // 끝날 때까지 기다린다. 서버가 5초까지 답을 미루므로 자주 묻지 않는다.
  async function follow(run) {
    while (runs.get(run.path) === run) {
      let status;
      try {
        status = await call('run_status', { run_id: run.run_id, wait_s: 5 });
      } catch (error) {
        if (error.code !== 'offline') return fail(run, error.message);
        run.isOffline = true;
        tick();
        await pause(2000);
        continue;
      }
      const before = run.state;
      Object.assign(run, { state: status.state, log: status.log_tail ?? '', isOffline: false, elapsed_s: status.elapsed_s });
      if (ACTIVE.includes(status.state)) {
        if (before !== status.state) draw();
        continue;
      }
      if (status.state === 'failed') return fail(run, status.message || '풀이가 실패했습니다.');
      if (status.state === 'done' && file.path === run.path) await readResult(run.path, run.run_id, () => runs.get(run.path) === run);
      return draw();
    }
  }

  async function stop(run) {
    run.isStopping = true;
    draw();
    if (!run.run_id) { run.wantsStop = true; return; }
    try {
      await call('run_stop', { run_id: run.run_id });
    } catch (error) {
      run.isStopping = false;
      app.fail(error);
      draw();
    }
  }

  async function readResult(path, run_id, isWanted) {
    try {
      const first = await call('result_read', { run_id, decisions: false });
      const full = first.series_names.length ? await call('result_read', { run_id, decisions: false, series: first.series_names }) : first;
      if (file.path !== path || !isWanted()) return; // 그사이에 다른 파일을 열었거나 새로 풀었다.
      file.result = { path, run_id, revision: full.case_revision, series: readSeries(full.series ?? []), warnings: full.warnings ?? [], elapsed_s: full.elapsed_s };
      app.tell('diagram-result');
    } catch (error) {
      if (file.path === path) app.fail(error);
    }
  }

  // 케이스를 열면 마지막으로 끝난 풀이의 결과를 읽는다. 아직 도는 풀이가 있으면 이어서 지켜본다.
  async function readNewest(path) {
    try {
      const { runs: found } = await call('run_list', { limit: 1000 });
      if (file.path !== path) return;
      const own = found.filter((run) => samePath(run.case, path));
      const active = own.find((run) => ACTIVE.includes(run.state)), done = own.find((run) => run.state === 'done');
      if (active && !ACTIVE.includes(now()?.state)) {
        const run = { path, run_id: active.run_id, state: active.state, from: performance.now() - 1000 * active.elapsed_s, problem: '', log: '' };
        runs.set(path, run);
        draw();
        follow(run);
      }
      if (done && !file.result) await readResult(path, done.run_id, () => !file.result);
      draw();
    } catch (error) {
      if (file.path === path) app.fail(error);
    }
  }

  // ---- 설정 ----

  const save = (values) => file.edit({ simulation: values });

  function changeMethod(name) {
    const set = file.data.simulation ?? {};
    const useless = [...TOLERANCES, ...ORDERS].filter((key) => key in set && !OPTIONS[name].includes(key));
    save({ ...Object.fromEntries(useless.map((key) => [key, null])), method: name });
  }

  function field(key, text, { unit = '', standard = null, isWhole = false, isRequired = false, allowsZero = false } = {}) {
    const value = file.data.simulation?.[key], draft = drafts.get(key);
    const problem = make('p', { className: 'warning field-note', hidden: !draft }, draft?.error ?? '');
    const change = (event) => {
      const typed = event.target.value.trim(), number = parseNumber(typed);
      const error = typed === '' ? (isRequired ? '꼭 적어야 하는 값입니다.' : '')
        : number === null ? '수를 적으십시오. 예: 0.5, 1e-3, 10m'
          : number < 0 || (number === 0 && !allowsZero) ? '0보다 큰 수를 적으십시오.'
            : isWhole && !Number.isInteger(number) ? '정수를 적으십시오.' : '';
      event.target.defaultValue = event.target.value;
      if (error) drafts.set(key, { text: event.target.value, error }); else drafts.delete(key);
      problem.textContent = error;
      problem.hidden = !error;
      event.target.setAttribute('aria-invalid', String(Boolean(error)));
      if (!error && (typed === '' ? value !== undefined : number !== value)) save({ [key]: typed === '' ? null : number });
      else drawState();
    };
    return make('label', { className: 'field' }, make('span', { className: 'field-name' }, text),
      make('input', { type: 'text', inputMode: 'decimal', autocomplete: 'off', defaultValue: draft?.text ?? (value === undefined || value === null ? '' : String(value)), placeholder: standard === null ? '' : `기본값 ${standard}`,
        'aria-label': text, 'aria-invalid': String(Boolean(draft)), onchange: change }), make('span', { className: 'field-unit' }, unit), problem);
  }

  function check(key, text, standard) {
    const isOn = file.data.simulation?.[key] ?? standard;
    return make('label', {}, make('input', { type: 'checkbox', checked: isOn, 'aria-label': text, onchange: (event) => save({ [key]: event.target.checked === standard ? null : event.target.checked }) }), text);
  }

  function drawSettings() {
    const name = file.data.simulation?.method ?? '', method = METHODS.find(([key]) => key === name), options = OPTIONS[name] ?? [];
    const details = options.length ? make('details', { open: isDetailOpen }, make('summary', { 'aria-label': '정확도와 간격', onclick: () => { isDetailOpen = !details.open; } }, '정확도와 간격'),
      field('relative_tolerance', '상대 오차', { standard: '1e-6' }), field('absolute_tolerance', '절대 오차', { standard: '1e-9' }), field('maximum_step', '가장 큰 간격', { unit: 's', standard: '없음' }),
      check('auto_scale_absolute_tolerance', '절대 오차를 값의 크기에 맞추기', false),
      options.includes('order') ? field('order', '가장 높은 차수', { standard: '5', isWhole: true }) : null, options.includes('variable_order') ? check('variable_order', '차수를 저절로 바꾸기', true) : null) : null;
    return group('풀이 설정', field('t_end', '끝 시간', { unit: 's', isRequired: true }), field('n_steps', '출력 점의 수', { unit: '개', isWhole: true, isRequired: true }),
      make('label', { className: 'field' }, make('span', { className: 'field-name' }, '풀이 방법'), make('select', { 'aria-label': '풀이 방법', onchange: (event) => changeMethod(event.target.value) },
        method ? null : make('option', { value: '', selected: true, disabled: true }, name || '고르십시오'), ...METHODS.map(([key, text]) => make('option', { value: key, selected: key === name }, text)))),
      method ? weak(method[2]) : null, details);
  }

  // ---- 상태 ----

  const reason = () => (drafts.size ? '틀린 값을 먼저 고치십시오.' : file.data.problems.length ? `문제 ${file.data.problems.length}개를 먼저 고치십시오.` : '');
  const state = make('div', { className: 'group' });

  function tick() {
    const run = now();
    if (!run || !ACTIVE.includes(run.state)) return;
    const text = run.isOffline ? 'Nuri가 답하지 않습니다. 다시 켜지면 이어집니다.' : run.isStopping ? '멈추는 중입니다…' : run.state === 'starting' ? '풀이를 준비하는 중입니다…' : '푸는 중입니다…';
    clock.textContent = `${text} ${seconds((performance.now() - run.from) / 1000)}`;
  }

  const drawState = whenReleased(body, () => {
    if (!file.data) return;
    const run = now(), isBusy = ACTIVE.includes(run?.state), why = reason(), result = file.result?.path === file.path ? file.result : null;
    tick();
    refill(state, make('div', { className: 'row' },
      isBusy ? button('멈추기', () => stop(run), { disabled: Boolean(run.isStopping), 'aria-label': '풀이 멈추기' }) : button('풀기', start, { className: 'main', disabled: Boolean(why), title: why || 'Ctrl+Enter', 'aria-label': '풀기' }),
      button('되돌리기', () => file.undo(), { title: '이 케이스의 마지막 고치기를 되돌립니다', 'aria-label': '되돌리기' }), isBusy ? null : make('span', { className: 'weak' }, why || 'Ctrl+Enter')),
      isBusy ? make('div', { className: 'run-progress' }, make('progress', { 'aria-label': '풀이 진행' }), clock) : null,
      isBusy && run.state === 'starting' ? weak('처음 풀 때는 준비에 시간이 더 걸립니다.') : null,
      isBusy && run.note ? weak(run.note) : null,
      run?.state === 'stopped' ? make('p', {}, '풀이를 멈췄습니다.') : null,
      run?.state === 'failed' ? make('div', { role: 'alert' }, make('p', { className: 'warning' }, run.problem), run.log ? make('details', { open: true }, make('summary', {}, '기록의 끝'), make('pre', { className: 'run-log', tabIndex: 0 }, run.log)) : null) : null,
      !isBusy && result ? weak(result.revision === file.data.revision ? `풀이가 끝났습니다 (${seconds(result.elapsed_s ?? 0)}).` : '그래프는 그림을 고치기 전의 결과입니다. 다시 풀면 새 값이 나옵니다.') : null,
      ...(result?.warnings.map((text) => make('p', { className: 'warning' }, `주의: ${text}`)) ?? []));
    const log = state.querySelector('.run-log');
    if (log) log.scrollTop = log.scrollHeight;
  });

  function drawProblems() {
    const { problems } = file.data;
    if (!problems.length) return null;
    return group(`고칠 문제 ${problems.length}개`, make('ul', { className: 'list problem-list' }, ...problems.map(({ block, message }) => {
      const name = block ? file.block(block)?.name ?? block : '', text = make('span', { className: 'warning' }, name ? make('strong', {}, `${name}: `) : null, message);
      return make('li', {}, block ? make('button', { type: 'button', title: '이 블록 고르기', onclick: () => file.select([block]) }, text) : text);
    })));
  }

  const rest = make('div', { className: 'simulation-rest' });

  const draw = whenReleased(body, () => {
    if (!file?.data) return refill(body, weak('1D 케이스를 열면 여기에서 풉니다.'));
    if (state.parentElement !== body) body.replaceChildren(state, rest);
    drawState();
    refill(rest, drawProblems(), drawSettings());
  });

  function changed() {
    const path = file?.data ? file.path : '';
    if (path !== shownPath) {
      shownPath = path;
      drafts.clear();
      if (!ACTIVE.includes(now()?.state) && now()?.state !== 'failed') runs.delete(path);
      if (file && file.result && file.result.path !== path) {
        file.result = null;
        app.tell('diagram-result');
      }
      if (path) readNewest(path);
    }
    draw();
  }

  setInterval(tick, 500);
  document.addEventListener('keydown', (event) => {
    if (event.key !== 'Enter' || !(event.ctrlKey || event.metaKey) || event.defaultPrevented || !file?.data) return;
    event.preventDefault();
    start();
  });
  app.on('diagram', changed);
  app.on('diagram-result', draw);
  changed();
}
