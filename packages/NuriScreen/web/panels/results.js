// 패널 "결과": 풀이를 시작하고 멈추고, 판정과 믿을 근거와 숫자를 보이고, 3D에 결과를 그린다.

import { call } from '../operations.js';
import { facts, make, refill, short } from '../dom.js';
import { KELVIN, temperatureText } from '../conditions.js';
import { numberInput } from '../condition_cards.js';
import { missingOf } from '../analyses.js';

const STATE_TEXTS = { starting: '풀이를 준비하는 중입니다', running: '푸는 중입니다', failed: '풀이가 실패했습니다', stopped: '풀이를 멈췄습니다' };
const VERDICT_TEXTS = { ok: '기준을 만족합니다', fail: '기준보다 약합니다', unknown: '판정하지 못합니다' };
const CHECK_TEXTS = { ok: '확인함', warning: '주의', unknown: '확인하지 않음' };
const QUANTITY_TEXTS = { max_von_mises: '최대 응력 (von Mises)', max_displacement: '최대 변위', buckling_load_factor: '좌굴하는 하중 배수', element_count: '요소 수', node_count: '절점 수', unknown_count: '미지수의 수',
  max_temperature: '가장 높은 온도', min_temperature: '가장 낮은 온도', heat_source: '부품 안에서 나는 열' };
const UNITS = { m: ['mm', 1e-3], Pa: ['MPa', 1e6] };
// 표면의 값을 3D에 그릴 수 있는 솔버: 처음에 보일 값이 앞에 온다.
const TEMPERATURE = [['온도', 'temperature']];
const FIELDS_OF = { solid3d_static: [['응력', 'von_mises'], ['변위', 'displacement']], heat3d_steady: TEMPERATURE, heat3d_transient: TEMPERATURE };
const POLL_MS = 1000;
const weak = (text) => make('p', { className: 'weak' }, text);

function nameText(name) {
  if (name.startsWith('excluded_von_mises')) return '판정에서 뺀 자리의 응력';
  const heat = name.match(/^heat_in_(\d+)$/);
  return heat ? `열 조건 ${heat[1]}에서 들어온 열` : QUANTITY_TEXTS[name] ?? name;
}
function valueText({ value, unit }) {
  if (unit === 'K' && typeof value === 'number') return temperatureText(value);
  const [shown, scale] = UNITS[unit] ?? [unit, 1];
  return typeof value === 'number' ? `${short(value / scale)}${shown ? ` ${shown}` : ''}` : String(value);
}

export function show(body, app) {
  const file = app.case, view = app.result;
  let status = null;  // 가장 최근 실행의 상태 (도는 중이거나 실패함)
  let result = null;  // 가장 최근에 끝난 실행의 result_read
  let turn = 0, path = '', isStarting = false, showsWhenDone = null;

  async function start() {
    if (isStarting) return;
    isStarting = true;
    draw();
    try {
      await file.waiting; // 고치는 중이면 그 내용을 푼다.
      const run = await call('run_start', { path: file.path });
      showsWhenDone = run.run_id;
      app.notice('');
    } catch (error) {
      app.fail(error);
    }
    isStarting = false;
    await read();
  }

  const stop = () => call('run_stop', { run_id: status.run_id }).then(read, (error) => app.fail(error));

  // 이 케이스의 실행을 읽는다. 도는 중이면 끝날 때까지 되풀이한다.
  async function read() {
    const now = ++turn, isOld = () => now !== turn;
    if (file.path !== path) {
      [status, result, path] = [null, null, file.path];
      view.hide();
    }
    draw();
    if (!file.data) return;
    try {
      const { runs } = await call('run_list', { path, limit: 20 });
      if (isOld()) return;
      const latest = runs[0], done = runs.find((run) => run.state === 'done');
      const found = done ? await call('result_read', { run_id: done.run_id, decisions: false }) : null;
      if (isOld()) return;
      result = found;
      status = latest && latest.state !== 'done' ? latest : null;
      if (view.isShown && !(result?.is_current && result.run_id === view.shown.run_id)) hideView(); // 옛 결과를 지금 조건의 결과로 읽지 않게 한다.
      draw();
      if (result && result.run_id === showsWhenDone) {
        showsWhenDone = null;
        if (canDraw()) await showView(FIELDS_OF[file.solver][0][1]);
      }
      while (status && ['starting', 'running'].includes(status.state)) {
        const next = await call('run_status', { run_id: status.run_id, log_lines: 6 });
        if (isOld()) return;
        status = next;
        if (status.state === 'done') return app.tell('case'); // 자동 설정 패널도 풀이가 정한 값을 읽는다.
        draw();
        await new Promise((ready) => setTimeout(ready, POLL_MS));
        if (isOld()) return;
      }
    } catch (error) {
      if (!isOld()) app.fail(error);
    }
  }

  const canDraw = () => file.solver in FIELDS_OF;

  async function showView(name) {
    try {
      await view.show(result, name);
    } catch (error) {
      app.fail(error);
    }
    draw();
  }

  function hideView() {
    view.hide();
    app.showLabels();
  }

  // ---- 그리기 ----

  function drawRun() {
    const isRunning = status && ['starting', 'running'].includes(status.state);
    const problems = file.check.errors.length + missingOf(app).length;
    const button = isRunning ? make('button', { type: 'button', onclick: stop }, '멈추기')
      : make('button', { type: 'button', className: 'main', onclick: start, disabled: isStarting || problems > 0 }, result ? '다시 풀기' : '풀기');
    return make('div', { className: 'group' }, make('div', { className: 'row' }, button, isRunning ? make('span', { role: 'status' }, `${STATE_TEXTS[status.state]} (${Math.round(status.elapsed_s ?? 0)}초)`) : null),
      problems && !isRunning ? weak('"조건" 패널의 남은 일을 먼저 끝내십시오.') : null,
      status && !isRunning ? make('p', { className: 'warning' }, `${STATE_TEXTS[status.state] ?? status.state}. ${status.message ?? ''}`) : null,
      status?.log_tail ? make('div', { className: 'log', tabIndex: 0, 'aria-label': '풀이 기록' }, status.log_tail) : null,
      !result && !status ? weak('풀면 여기에 판정과 값이 나옵니다. 풀이는 다른 프로세스에서 돌아서 화면을 닫아도 끝까지 갑니다.') : null);
  }

  function drawJudgement() {
    const { judgement } = result;
    if (!judgement) return null;
    if ('limit_K' in judgement) return drawTemperatureJudgement(judgement);
    const required = make('input', { type: 'number', step: 'any', min: 0, value: String(judgement.required), 'aria-label': '안전 기준', disabled: !result.is_current,
      onchange: (event) => { const value = Number(event.target.value); if (value > 0) file.edit({ set: 'criteria.safety_factor', value }); else app.notice('안전 기준은 0보다 커야 합니다.', true); } });
    return make('div', { className: 'group' }, make('p', { className: `verdict ${judgement.verdict}` }, VERDICT_TEXTS[judgement.verdict]),
      judgement.safety_factor === null ? null : make('p', {}, `여유 ${short(judgement.safety_factor, 3)}배 (항복 강도 / 최대 응력)`),
      make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '안전 기준 (이 배수 이상이어야 함)'), required),
      ...judgement.reasons.map(weak));
  }

  // 열전도: 가장 높은 온도를 허용 온도와 견준다. 허용 온도를 적지 않으면 판정하지 않는다.
  function drawTemperatureJudgement({ verdict, limit_K: limit, reasons }) {
    const save = (value) => file.edit(value === null ? { remove: 'criteria.max_temperature' } : { set: 'criteria.max_temperature', value });
    const input = numberInput('허용 온도', limit ?? undefined, { offset: KELVIN, disabled: !result.is_current }, save);
    const texts = { ok: '허용 온도보다 낮습니다', fail: '허용 온도를 넘습니다', unknown: limit === null ? '허용 온도를 적으면 판정합니다' : VERDICT_TEXTS.unknown };
    return make('div', { className: 'group' }, make('p', { className: `verdict ${verdict}` }, texts[verdict]),
      make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '허용 온도 (°C)'), input), ...reasons.filter((text) => !text.includes('criteria.')).map(weak));
  }

  function drawView() {
    if (!canDraw()) return null;
    const isPressed = (name) => String(view.isShown ? view.name === name : name === null);
    const choice = (text, name) => make('button', { type: 'button', 'aria-pressed': isPressed(name), onclick: () => (name ? showView(name) : (hideView(), draw())) }, text);
    const amount = () => (view.swell === 0 ? '변형 없이' : `변형 ${short(view.swell, 3)}배`);
    const shown = make('span', {}, view.isShown ? amount() : '');
    const slider = view.isShown && view.canSwell ? make('input', { type: 'range', min: 0, max: 2 * view.automaticSwell, step: view.automaticSwell / 10, value: view.swell, className: 'grow', 'aria-label': '변형을 키우는 배수',
      oninput: (event) => { view.setSwell(Number(event.target.value)); shown.textContent = amount(); } }) : null;
    const real = view.isShown && view.canSwell ? make('button', { type: 'button', onclick: () => { view.setSwell(1); draw(); } }, '실제 크기') : null;
    return make('div', { className: 'group' }, make('h3', {}, '3D에 보이기'), make('div', { className: 'row' }, choice('조건', null), ...FIELDS_OF[file.solver].map(([text, name]) => choice(text, name))),
      view.isShown && view.canSwell ? make('div', { className: 'row' }, shown, slider, real) : null);
  }

  function drawTrust() {
    const warnings = result.warnings.map((text) => text.replace(/^[a-z_.]+: (경고: )?/, ''));
    return make('div', { className: 'group' }, make('h3', {}, '믿을 근거'),
      ...result.checks.map((check) => make('p', { className: check.status === 'ok' ? '' : 'warning' }, `${CHECK_TEXTS[check.status]}: ${check.text}`)),
      ...warnings.map((text) => make('p', { className: 'warning' }, `주의: ${text}`)),
      make('p', { className: 'weak' }, `풀이 시간 ${Math.round(result.elapsed_s ?? 0)}초, 실행 ${result.run_id}`));
  }

  function draw() {
    if (!file.data) return refill(body, weak('해석을 만들거나 열면 여기서 풀고 결과를 봅니다.'));
    refill(body, drawRun(), result && !result.is_current ? make('p', { className: 'warning' }, '아래는 조건을 고치기 전의 결과입니다. 다시 푸십시오.') : null,
      ...(result ? [drawJudgement(), make('div', { className: 'group' }, make('h3', {}, '값'), facts(result.quantities.map((entry) => [nameText(entry.name), valueText(entry)]))), drawView(), drawTrust()] : []));
  }

  app.on('case', read);
  draw();
}
