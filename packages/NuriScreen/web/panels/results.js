// 패널 "결과": 풀이를 시작하고 멈추고, 판정과 믿을 근거와 숫자를 보이고, 3D에 결과를 그린다.

import { call } from '../operations.js';
import { facts, make, refill, short } from '../dom.js';
import { AXES, isInternalFlow, KELVIN, LITER_PER_MINUTE, temperatureText, timeText } from '../conditions.js';
import { TimeCurves } from '../time_curves.js';
import { STANDARD_GRAVITY } from '../random_shaking.js';
import { numberInput, oldShapeNote } from '../condition_cards.js';
import { featureLabels, featureList } from '../small_features.js';
import { missingOf } from '../analyses.js';

const STATE_TEXTS = { starting: '풀이를 준비하는 중입니다', running: '푸는 중입니다', failed: '풀이가 실패했습니다', stopped: '풀이를 멈췄습니다' };
const VERDICT_TEXTS = { ok: '기준을 만족합니다', fail: '기준보다 약합니다', unknown: '판정하지 못합니다' };
const CHECK_TEXTS = { ok: '확인함', warning: '주의', unknown: '확인하지 않음' };
const QUANTITY_TEXTS = { max_von_mises: '최대 응력 (von Mises)', max_displacement: '최대 변위', buckling_load_factor: '좌굴하는 하중 배수', buckling_load_factor_above: '좌굴하지 않는 하중 배수 (여기까지 봄)', element_count: '요소 수', node_count: '절점 수', unknown_count: '미지수의 수',
  max_plastic_strain: '최대 영구 변형률', mass: '질량', rigid_mode_count: '고정이 없어 통째로 움직이는 방향의 수',
  max_temperature: '가장 높은 온도', min_temperature: '가장 낮은 온도', max_temperature_time: '가장 높은 온도가 나온 때', end_max_temperature: '끝날 때 가장 높은 온도', end_min_temperature: '끝날 때 가장 낮은 온도', heat_source: '부품 안에서 나는 열',
  max_displacement_frequency: '변위가 가장 큰 진동수', max_von_mises_frequency: '응력이 가장 큰 진동수', steady_max_displacement: '일정한 하중의 최대 변위', steady_max_von_mises: '일정한 하중의 최대 응력', combined_max_von_mises: '일정한 하중과 흔들림을 합친 최대 응력',
  max_peak_von_mises: '일정한 응력 + 흔들리는 응력의 3σ, 최대', max_rms_von_mises: '흔들리는 응력의 1σ, 최대', peak_point_steady_von_mises: '그 자리의 일정한 응력', max_rms_displacement: '변위의 1σ, 최대', peaks_per_second: '1초에 나오는 응력의 봉우리', base_rms_acceleration: '바닥 가속도의 1σ',
  max_contact_pressure: '최대 접촉 압력', max_pressure_drop: '가장 큰 압력 강하', max_pressure_drop_time: '압력 강하가 가장 큰 때', max_speed: '가장 빠른 속도', max_speed_time: '속도가 가장 빠른 때' };
// 접촉 해석에서 부품이나 맞닿은 쌍마다 나오는 값: <부품>_<값>, <부품>-<부품>_<값>.
const PART_TEXTS = { max_von_mises: '최대 응력', max_plastic_strain: '최대 영구 변형률', combined_max_von_mises: '일정한 하중과 흔들림을 합친 최대 응력', max_peak_von_mises: '일정한 응력 + 흔들리는 응력의 3σ, 최대', max_rms_von_mises: '흔들리는 응력의 1σ, 최대', max_displacement: '최대 변위', contact_force: '미는 힘', contact_area: '눌린 넓이', mean_pressure: '평균 접촉 압력', max_pressure: '최대 접촉 압력', max_tension: '당기는 응력',
  slipping_area: '미끄러진 넓이', max_slip: '가장 많이 미끄러진 길이', bolt_force: '볼트의 축력', rms_displacement: '변위의 1σ', rms_acceleration: '가속도의 1σ', point_displacement: '변위', point_von_mises: '응력 (von Mises)', point_stress: '응력의 성분', point_plastic_strain: '영구 변형률', bolt_shortening: '볼트를 조인 길이' };
const PART_NAME = new RegExp(`^(.+?)_(${Object.keys(PART_TEXTS).join('|')})$`);
const UNITS = { 'm²': ['mm²', 1e-6], m: ['mm', 1e-3], Pa: ['MPa', 1e6], 'm³/s': ['L/min', LITER_PER_MINUTE] };
// 표면의 값을 3D에 그릴 수 있는 솔버: 처음에 보일 값이 앞에 온다.
const TEMPERATURE = [['온도', 'temperature'], ['단면의 온도', 'temperature_inside']];
const STRESS = [['응력', 'von_mises'], ['변위', 'displacement'], ['단면의 응력', 'von_mises_inside'], ['단면의 변위', 'displacement_inside']];
// 금속의 영구 변형을 풀었을 때.
const YIELDED_STRESS = [['영구 변형률', 'plastic_strain'], ...STRESS, ['단면의 영구 변형률', 'plastic_strain_inside']];
// 일정한 하중을 받으며 흔들릴 때. 항복은 합친 응력으로 판정한다.
const LOADED_STRESS = [['합친 응력', 'combined_von_mises'], ['흔들리는 응력', 'von_mises'], ['변위', 'displacement'],
  ['단면의 합친 응력', 'combined_von_mises_inside'], ['단면의 흔들리는 응력', 'von_mises_inside'], ['단면의 변위', 'displacement_inside']];
// 불규칙한 진동. 항복은 3σ를 더한 응력으로 판정한다.
const RANDOM = [['응력 (3σ)', 'peak_von_mises'], ['흔들리는 응력 (1σ)', 'rms_von_mises'], ['변위 (1σ)', 'rms_displacement'],
  ['단면의 응력 (3σ)', 'peak_von_mises_inside'], ['단면의 흔들리는 응력 (1σ)', 'rms_von_mises_inside'], ['단면의 변위 (1σ)', 'rms_displacement_inside']];
const FIELDS_OF = { solid3d_static: STRESS, solid3d_harmonic: STRESS, solid3d_random: RANDOM,
  solid3d_contact: [...STRESS, ['접촉 압력', 'contact_pressure']], heat3d_steady: TEMPERATURE, heat3d_transient: TEMPERATURE,
  flow3d: [['단면의 속도', 'speed'], ['단면의 압력', 'pressure'], ['벽의 압력', 'wall_pressure']] };
// 솔버의 결과를 읽을 때 함께 읽을 목록.
const SERIES_OF = { solid3d_modal: ['x', 'y', 'z'].map((axis) => `effective_mass_fraction_${axis}`), heat3d_transient: ['max_temperature', 'min_temperature'], solid3d_harmonic: ['max_displacement', 'peak_point_von_mises'], solid3d_random: ['base_acceleration_density', 'peak_point_von_mises_density'] };
const PLAY_MS = 120; // 시간을 움직여 볼 때 한 시각을 보이는 시간
const SMALL_SHARE = 0.1; // 유효 질량이 이보다 작으면 그 방향으로 흔들어도 잘 떨리지 않는다.
const POLL_MS = 1000;
const weak = (text) => make('p', { className: 'weak' }, text);

// 영구 변형을 풀다가 부품이 무너지면 풀이가 이 글로 멈춘다 (NuriSolid3D의 solve_plastic). 어느 하중까지 버텼는지 알린다.
function failureText(message) {
  const [, factor, cause] = message.match(/no equilibrium found beyond ([\d.e+-]+) of the (load|bolt force|press fit)/) ?? [];
  if (cause === 'bolt force') return `볼트를 정한 힘의 약 ${short(Number(factor), 3)}배까지만 조일 수 있고, 그 뒤에는 부품이 무너집니다. 조이는 힘을 줄이거나, 볼트를 굵게 하거나, 더 강한 재질을 고르십시오.`;
  if (cause === 'press fit') return `정한 겹침의 약 ${short(Number(factor), 3)}배까지만 끼울 수 있고, 그 뒤에는 부품이 무너집니다. 겹침을 줄이거나, 부품을 두껍게 하거나, 더 강한 재질을 고르십시오.`;
  return factor ? `부품이 정한 하중의 약 ${short(Number(factor), 3)}배까지만 버티고 무너집니다. 하중을 줄이거나, 부품을 두껍게 하거나, 더 강한 재질을 고르십시오.` : message;
}

function nameText(name, note = '') {
  // 설명의 첫 문장이 어느 자리인지 알린다.
  if (name.startsWith('excluded_von_mises')) return `판정에서 뺀 자리의 응력${note ? ` (${note.split('. ')[0]})` : ''}`;
  if (name in QUANTITY_TEXTS) return QUANTITY_TEXTS[name];
  const [, part, value] = name.match(PART_NAME) ?? [];
  if (part) return `${part}: ${PART_TEXTS[value]}`;
  const heat = name.match(/^heat_in_(\d+)$/);
  if (heat) return `열 조건 ${heat[1]}에서 들어온 열`;
  if (name.startsWith('resonance_')) return `크게 떨리는 진동수 ${name.slice(10)}`;
  const [, plain, statistic] = name.match(/^(.+)_(mean|max|min)$/) ?? [];
  if (statistic && /_(Pa|m3_s)$/.test(plain)) return `${nameText(plain)} (마지막 한 주기의 ${{ mean: '평균', max: '최댓값', min: '최솟값' }[statistic]})`;
  const [, drop, port, kind] = name.match(/^pressure_drop_(.+)_Pa$|^(.+)_(flow_rate_m3_s|pressure_Pa)$/) ?? [];
  if (drop) return `압력 강하: ${drop.replace('_to_', ' → ')}`;
  return port ? `${port}의 ${kind === 'pressure_Pa' ? '압력' : '유량'}` : name;
}
// 시간에 따라 변하는 흐름에서 끝 시각의 값.
const isPortValue = (name) => /_(flow_rate_m3_s|pressure_Pa)$|^pressure_drop_.+_Pa$/.test(name);
const HIDDEN = ['max_divergence_1_per_s', 'time', 'step_count', 'response_change']; // 풀이를 살피는 값이고 답이 아니다.
// 다른 자리에 이미 보이는 값 (진동수의 목록과 오차)은 값의 표에서 뺀다.
const isListed = ({ name, value }) => !name.startsWith('frequency_') && !(name === 'rigid_mode_count' && value === 0) && !HIDDEN.includes(name) && !name.endsWith('_max_penetration');
function valueText({ name, value: found, unit }) {
  if (/(max|point)_plastic_strain$/.test(name)) return `${short(100 * found, 3)} %`;
  if (name.endsWith('_point_stress')) return `${['xx', 'yy', 'zz', 'yz', 'xz', 'xy'].map((axes, at) => `${axes} ${short(found[at] / 1e6, 3)}`).join(', ')} MPa`;
  const value = Array.isArray(found) ? Math.hypot(...found) : found; // 힘은 크기만 보인다.
  if (unit === 's' && typeof value === 'number') return timeText(value);
  if (unit === 'K' && typeof value === 'number') return temperatureText(value);
  if (name.endsWith('rms_acceleration')) return `${short(value / STANDARD_GRAVITY, 3)} g`;
  if (unit === '1/s') return `${short(value, 3)}번`;
  // 유체의 압력은 재질의 응력보다 훨씬 작다.
  const [shown, scale] = unit === 'Pa' && Math.abs(value) < 1e4 ? ['Pa', 1] : UNITS[unit] ?? [unit, 1];
  return typeof value === 'number' ? `${short(value / scale)}${shown ? ` ${shown}` : ''}` : String(value);
}

export function show(body, app) {
  const file = app.case, view = app.result;
  let status = null;  // 가장 최근 실행의 상태 (도는 중이거나 실패함)
  let result = null;  // 가장 최근에 끝난 실행의 result_read
  let picked = new Set(), pickedRun = null; // 3D에 이름표를 보일 작은 특징
  const curves = new TimeCurves(), responses = new TimeCurves({ name: '진동수', unit: 'Hz' }), densities = new TimeCurves({ name: '진동수', unit: 'Hz', isLog: true });
  let playing = null; // 시간을 움직이는 타이머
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
      const names = found?.series_names ?? [], wanted = file.solver === 'flow3d' ? names : SERIES_OF[file.solver]?.filter((name) => names.includes(name)) ?? []; // 옛 결과에는 없을 수 있다.
      if (wanted.length) found.series = (await call('result_read', { run_id: done.run_id, decisions: false, series: wanted })).series;
      if (isOld()) return;
      result = found;
      status = latest && latest.state !== 'done' ? latest : null;
      if (view.isShown && !(result?.is_current && result.run_id === view.shown.run_id)) hideView(); // 옛 결과를 지금 조건의 결과로 읽지 않게 한다.
      draw();
      if (result && result.run_id === showsWhenDone) {
        showsWhenDone = null;
        if (canDraw()) await showView(firstField());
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

  const isRandom = () => file.solver === 'solid3d_random';
  const isVibration = () => file.solver === 'solid3d_modal';
  const canDraw = () => (file.solver in FIELDS_OF && (file.solver !== 'flow3d' || isInternalFlow(app))) || (isVibration() && modes().length > 0);
  const hasCombined = () => result.quantities.some(({ name }) => name === 'combined_max_von_mises');
  const hasYielding = () => result.quantities.some(({ name }) => name === 'max_plastic_strain');
  const fields = () => (hasCombined() ? LOADED_STRESS : hasYielding() ? [...YIELDED_STRESS, ...FIELDS_OF[file.solver].filter(([, name]) => name === 'contact_pressure')] : FIELDS_OF[file.solver]);
  const firstField = () => (isVibration() ? 'mode_1' : hasYielding() && !result.quantities.find(({ name }) => name === 'max_plastic_strain').value ? 'von_mises' : fields()[0][1]);
  const modes = () => result.quantities.filter((entry) => /^frequency_\d+$/.test(entry.name));

  async function showView(name) {
    try {
      await view.show(result, name);
    } catch (error) {
      app.fail(error);
    }
    draw();
  }

  function hideView() {
    play(false);
    view.hide();
    app.showLabels();
  }

  // ---- 그리기 ----

  function drawRun() {
    const isRunning = status && ['starting', 'running'].includes(status.state);
    const problems = file.check.errors.length + missingOf(app).length;
    const button = isRunning ? make('button', { type: 'button', onclick: stop }, '멈추기')
      : make('button', { type: 'button', className: 'main', onclick: start, disabled: isStarting || file.isRebuilding || problems > 0 }, result ? '다시 풀기' : '풀기');
    return make('div', { className: 'group' }, make('div', { className: 'row' }, button, isRunning ? make('span', { role: 'status' }, `${STATE_TEXTS[status.state]} (${Math.round(status.elapsed_s ?? 0)}초)`) : null),
      file.oldShapes.length && !isRunning ? oldShapeNote(file) : null,
      problems && !isRunning ? weak('"조건" 패널의 남은 일을 먼저 끝내십시오.') : null,
      status && !isRunning ? make('p', { className: 'warning' }, `${STATE_TEXTS[status.state] ?? status.state}. ${failureText(status.message ?? '')}`) : null,
      status?.log_tail ? make('div', { className: 'log', tabIndex: 0, 'aria-label': '풀이 기록' }, status.log_tail) : null,
      !result && !status ? weak('풀면 여기에 판정과 값이 나옵니다. 풀이는 다른 프로세스에서 돌아서 화면을 닫아도 끝까지 갑니다.') : null);
  }

  function drawJudgement() {
    const { judgement } = result;
    if (!judgement) return null;
    if ('limit_K' in judgement) return drawTemperatureJudgement(judgement);
    if ('avoid_Hz' in judgement) return drawVibrationJudgement(judgement);
    if ('limit_Pa' in judgement) return drawPressureDropJudgement(judgement);
    const required = make('input', { type: 'number', step: 'any', min: 0, value: String(judgement.required), 'aria-label': '안전 기준', disabled: !result.is_current,
      onchange: (event) => { const value = Number(event.target.value); if (value > 0) file.edit({ set: 'criteria.safety_factor', value }); else app.notice('안전 기준은 0보다 커야 합니다.', true); } });
    return make('div', { className: 'group' }, make('p', { className: `verdict ${judgement.verdict}` }, VERDICT_TEXTS[judgement.verdict]),
      judgement.parts ? facts(judgement.parts.map((part) => [part.name, partVerdictText(part)])) : null,
      judgement.safety_factor === null ? null : make('p', {}, `여유 ${short(judgement.safety_factor, 3)}배 (항복 강도 / 최대 응력)`),
      judgement.fatigue?.safety_factor ? make('p', {}, `피로의 여유 ${short(judgement.fatigue.safety_factor, 3)}배 (${isRandom() ? '응력을 이만큼 키워도 흔드는 시간을 견딤' : `견디는 응력 / ${judgement.fatigue.mean_Pa > 0 ? '흔들리는 응력' : '최대 응력'}`})`) : null,
      make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '안전 기준 (이 배수 이상이어야 함)'), required),
      judgement.plastic_limit ? drawPlasticLimit(judgement) : null,
      judgement.fatigue ? drawShakingTime(judgement.fatigue) : null,
      ...judgement.reasons.map(weak));
  }

  // 영구 변형: 재료가 항복한 뒤에는 응력이 거의 늘지 않으므로 영구 변형률로 판정한다.
  function drawPlasticLimit({ plastic_limit: limit }) {
    const save = (value) => (value === null ? file.edit({ remove: 'criteria.plastic_strain' }) : value > 0 ? file.edit({ set: 'criteria.plastic_strain', value }) : app.notice('허용 영구 변형률은 0보다 커야 합니다.', true));
    return make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '허용 영구 변형률 (%)'), numberInput('허용 영구 변형률', limit, { scale: 0.01, min: 0, disabled: !result.is_current }, save));
  }

  // 흔들리는 조립품의 부품 하나: 판정과 항복, 피로의 여유.
  function partVerdictText({ verdict, safety_factor: margin, fatigue_safety_factor: fatigue }) {
    const margins = [['항복', margin], ['피로', fatigue]].filter(([, value]) => value !== null).map(([text, value]) => `${text} ${short(value, 3)}배`);
    return [{ ok: '만족', fail: '약함', unknown: '판정 못 함' }[verdict], ...margins].join(', ');
  }

  // 흔들기: 흔드는 시간이 짧으면 더 큰 응력도 견딘다. 비우면 끝없이 견뎌야 한다. 불규칙한 진동은 시간을 적어야 판정한다.
  function drawShakingTime({ shaking_time_s: time }) {
    const save = (value) => (value === null ? file.edit({ remove: 'criteria.shaking_time' }) : value > 0 ? file.edit({ set: 'criteria.shaking_time', value }) : app.notice('흔드는 시간은 0보다 커야 합니다.', true));
    return make('div', { className: 'row keep' }, make('span', { className: 'grow' }, isRandom() ? '흔드는 시간 (시간)' : '흔드는 시간 (시간, 비우면 끝없이)'),
      numberInput('흔드는 시간', time ?? undefined, { scale: 3600, min: 0, placeholder: isRandom() ? '적으면 판정' : '끝없이', disabled: !result.is_current }, save));
  }

  // 열전도: 가장 높은 온도를 허용 온도와 견준다. 허용 온도를 적지 않으면 판정하지 않는다.
  function drawTemperatureJudgement({ verdict, limit_K: limit, reasons }) {
    const save = (value) => file.edit(value === null ? { remove: 'criteria.max_temperature' } : { set: 'criteria.max_temperature', value });
    const input = numberInput('허용 온도', limit ?? undefined, { offset: KELVIN, disabled: !result.is_current }, save);
    const texts = { ok: '허용 온도보다 낮습니다', fail: '허용 온도를 넘습니다', unknown: limit === null ? '허용 온도를 적으면 판정합니다' : VERDICT_TEXTS.unknown };
    return make('div', { className: 'group' }, make('p', { className: `verdict ${verdict}` }, texts[verdict]),
      make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '허용 온도 (°C)'), input), ...reasons.filter((text) => !text.includes('criteria.')).map(weak));
  }

  // 관 속 흐름: 압력 강하를 허용 압력 강하와 견준다.
  function drawPressureDropJudgement({ verdict, limit_Pa: limit, reasons }) {
    const save = (value) => (value === null ? file.edit({ remove: 'criteria.max_pressure_drop' }) : value > 0 ? file.edit({ set: 'criteria.max_pressure_drop', value }) : app.notice('허용 압력 강하는 0보다 커야 합니다.', true));
    const texts = { ok: '허용 압력 강하보다 작습니다', fail: '허용 압력 강하를 넘습니다', unknown: limit === null ? '허용 압력 강하를 적으면 판정합니다' : VERDICT_TEXTS.unknown };
    return make('div', { className: 'group' }, make('p', { className: `verdict ${verdict}` }, texts[verdict]),
      make('div', { className: 'row keep' }, make('span', { className: 'grow' }, '허용 압력 강하 (Pa)'), numberInput('허용 압력 강하', limit ?? undefined, { min: 0, disabled: !result.is_current }, save)),
      ...reasons.filter((text) => !text.includes('criteria.')).map(weak));
  }

  // 진동: 고유 진동수가 부품을 흔드는 진동수에서 떨어져 있는지 본다.
  function drawVibrationJudgement({ verdict, avoid_Hz: avoid, required, reasons }) {
    const save = (value) => (value === null ? file.edit({ remove: 'criteria.avoid_frequency' }) : value > 0 ? file.edit({ set: 'criteria.avoid_frequency', value }) : app.notice('흔드는 진동수는 0보다 커야 합니다.', true));
    const saveMargin = (value) => (value > 0 ? file.edit({ set: 'criteria.frequency_margin', value }) : app.notice('떨어져야 하는 비율은 0보다 커야 합니다.', true));
    const input = (label, scale) => numberInput(label, avoid ?? undefined, { scale, min: 0, disabled: !result.is_current }, save);
    const row = (text, field) => make('div', { className: 'row keep' }, make('span', { className: 'grow' }, text), field);
    const texts = { ok: '흔드는 진동수에서 떨어져 있습니다', fail: '흔드는 진동수에 가깝습니다. 크게 떨릴 수 있습니다', unknown: avoid === null ? '흔드는 진동수를 적으면 판정합니다' : VERDICT_TEXTS.unknown };
    return make('div', { className: 'group' }, make('p', { className: `verdict ${verdict}` }, texts[verdict]),
      row('부품을 흔드는 진동수 (Hz)', input('흔드는 진동수', 1)), row('도는 기계면 분당 회전수 (rpm)', input('분당 회전수', 1 / 60)),
      avoid === null ? null : row('떨어져야 하는 비율 (%)', numberInput('떨어져야 하는 비율', required, { scale: 0.01, min: 0, disabled: !result.is_current }, saveMargin)),
      ...reasons.filter((text) => !text.includes('criteria.')).map(weak));
  }

  // 진동수의 목록. 누르면 그 진동수의 떨리는 모양을 3D에서 움직여 보인다.
  function drawModes() {
    const shares = Object.fromEntries((result.series ?? []).map((entry) => [entry.name.at(-1), entry.values]));
    const wayText = (at) => {
      const [axis, share] = ['x', 'y', 'z'].map((name) => [name, shares[name]?.[at] ?? 0]).reduce((best, next) => (next[1] > best[1] ? next : best));
      return share < SMALL_SHARE ? '' : `${axis} 방향으로 흔들면 크게 떨림`;
    };
    const rows = modes().map((entry, at) => {
      const name = `mode_${at + 1}`;
      return make('button', { type: 'button', 'aria-pressed': String(view.isShown && view.name === name), onclick: () => showView(name) }, make('span', {}, `${at + 1}번 ${valueText(entry)}`), make('span', { className: 'weak' }, wayText(at)));
    });
    const size = view.isShown && view.isMode ? make('input', { type: 'range', min: 0, max: 2 * view.automaticSwell, step: view.automaticSwell / 10, value: view.swell, className: 'grow', 'aria-label': '움직임의 크기',
      oninput: (event) => { view.swell = Number(event.target.value); if (!view.isSwinging) view.setSwell(view.swell); } }) : null;
    return make('div', { className: 'group' }, make('h3', {}, '고유 진동수와 떨리는 모양'), make('div', { className: 'list' }, ...rows),
      size ? make('div', { className: 'row' }, make('button', { type: 'button', onclick: () => { view.swing(!view.isSwinging); draw(); } }, view.isSwinging ? '멈추기' : '움직이기'),
        make('button', { type: 'button', onclick: () => { hideView(); draw(); } }, '조건 보기'), size) : null,
      size ? weak('모양만 뜻이 있습니다. 움직임의 크기와 빠르기는 보기 좋게 정한 것입니다.') : null);
  }

  function drawView() {
    if (!canDraw() || isVibration()) return null;
    const isPressed = (name) => String(view.isShown ? view.name === name : name === null);
    const choice = (text, name) => make('button', { type: 'button', 'aria-pressed': isPressed(name), onclick: () => (name ? showView(name) : (hideView(), draw())) }, text);
    const amount = () => (view.swell === 0 ? '변형 없이' : `변형 ${short(view.swell, 3)}배`);
    const shown = make('span', {}, view.isShown ? amount() : '');
    const slider = view.isShown && view.canSwell ? make('input', { type: 'range', min: 0, max: 2 * view.automaticSwell, step: view.automaticSwell / 10, value: view.swell, className: 'grow', 'aria-label': '변형을 키우는 배수',
      oninput: (event) => { view.swell = Number(event.target.value); if (!view.isSwinging) view.setSwell(view.swell); shown.textContent = amount(); } }) : null;
    const real = view.isShown && view.canSwell ? make('button', { type: 'button', onclick: () => { view.swing(false); view.setSwell(1); draw(); } }, '실제 크기') : null;
    const swing = view.isShown && view.isMoving ? make('button', { type: 'button', onclick: () => { view.swing(!view.isSwinging); draw(); } }, view.isSwinging ? '멈추기' : '움직이기') : null;
    return make('div', { className: 'group' }, make('h3', {}, '3D에 보이기'), make('div', { className: 'row' }, choice('조건', null), ...fields().map(([text, name]) => choice(text, name))),
      view.isShown && view.canSwell ? make('div', { className: 'row' }, swing, shown, slider, real) : null,
      view.isShown && view.isMoving ? weak(isRandom() ? '가장 크게 흔들리는 모양으로 움직입니다. 실제로는 크기가 불규칙하게 바뀌고, 드물게 1σ의 3배까지 움직입니다.' : '움직임은 보기 좋게 느리게 보입니다. 실제로는 이 진동수로 떨립니다.') : null,
      file.data.base && (isRandom() || file.solver === 'solid3d_harmonic') ? weak('변위는 흔들리는 바닥에서 잰 값입니다.') : null, ...(view.isShown && view.isSection ? drawSection() : []));
  }

  // 시간을 움직여 본다. 끝까지 가면 멈춘다.
  function play(isOn) {
    clearInterval(playing);
    playing = null;
    if (!isOn) return;
    if (view.isLastTime) view.setMoment(0);
    playing = setInterval(() => {
      if (!view.isShown || !body.isConnected) return play(false);
      view.setMoment(view.moment + 1);
      if (view.isLastTime) play(false);
      if (playing) showMoment(); else draw();
    }, PLAY_MS);
  }

  const isChangingFlow = () => file.solver === 'flow3d' && Boolean(result.series?.length);
  // 값의 표. 시간에 따라 변하는 흐름에서는 포트의 값이 끝 시각의 값이라고 알린다. 한 주기의 평균이 있으면 그것만 보인다.
  function drawValues() {
    const names = new Set(result.quantities.map(({ name }) => name)), isChanging = isChangingFlow();
    const shown = result.quantities.filter((entry) => isListed(entry) && !(isChanging && names.has(`${entry.name}_mean`)));
    const title = ({ name, note }) => name === 'max_von_mises' && hasCombined() ? '흔들리는 응력의 최대 (von Mises)' : `${isChanging && isPortValue(name) ? '끝날 때 ' : ''}${nameText(name, note)}`;
    return make('div', { className: 'group' }, make('h3', {}, '값'), facts(shown.map((entry) => [title(entry), valueText(entry)])));
  }

  // 시간 그래프의 선: 온도, 또는 압력 강하와 포트의 유량. 누른 점의 값도 더한다.
  function linesInTime() {
    const isFlow = isChangingFlow(), series = result.series ?? [], line = (name, unit, { values, along_values: times }, scale, zero = 0) => ({ name, unit, times, values: values.map((value) => (value - zero) / scale) });
    const field = isFlow ? view.name : 'temperature', [unit, zero] = isFlow ? [field === 'speed' ? 'm/s' : 'Pa', 0] : ['°C', KELVIN];
    const points = view.points.list.flatMap((entry, at) => {
      const history = entry.values[!isFlow && entry.isInside ? 'temperature_inside' : field]?.history;
      return history ? [line(`점 ${at + 1}`, unit, { values: history, along_values: view.times }, 1, zero)] : [];
    });
    if (!isFlow) return [...Object.entries({ max_temperature: '가장 뜨거운 곳', min_temperature: '가장 찬 곳' }).flatMap(([name, text]) => series.filter((entry) => entry.name === name).map((entry) => line(text, '°C', entry, 1, KELVIN))), ...points];
    return [...series.filter(({ name }) => name === 'pressure_drop').map((entry) => line('압력 강하', 'Pa', entry, 1)),
      ...series.filter(({ name }) => name.endsWith('_flow_rate_m3_s')).map((entry) => line(nameText(entry.name), 'L/min', entry, LITER_PER_MINUTE)), ...points];
  }

  let showMoment = () => {}, pointGroup = null; // 누른 점의 값을 보이는 자리

  // 시간에 따라 변하는 결과: 시각을 고르는 막대와 값의 변화.
  function drawTime() {
    if (!view.isShown || !view.times) return null;
    const { times } = view, shown = make('span', {});
    const slider = make('input', { type: 'range', min: 0, max: times.length - 1, step: 1, value: view.moment, className: 'grow', 'aria-label': '보는 시각',
      oninput: (event) => { play(false); toggle.textContent = '움직이기'; view.setMoment(Number(event.target.value)); showMoment(); }, onchange: () => draw() });
    const toggle = make('button', { type: 'button', onclick: () => { play(!playing); draw(); } }, playing ? '멈추기' : '움직이기');
    showMoment = () => { shown.textContent = timeText(times[view.moment]); slider.value = view.moment; curves.mark(times[view.moment]); const old = pointGroup; old?.replaceWith(pointGroup = drawPoints()); };
    curves.show(linesInTime());
    showMoment();
    return make('div', { className: 'group' }, make('h3', {}, '시간'), make('div', { className: 'row' }, toggle, slider, shown), curves.element,
      isChangingFlow() ? weak(`3D에는 ${timeText(times[0])}부터 ${timeText(times.at(-1))}까지를 보입니다. 들어오는 유량은 0보다 크고, 나가는 유량은 0보다 작습니다.`) : null);
  }

  // 흔드는 진동수마다 가장 크게 움직인 거리와, 최대 응력이 나는 자리의 응력.
  function drawResponse() {
    const names = { max_displacement: ['가장 크게 움직인 곳의 변위', 'mm', 1e-3], peak_point_von_mises: ['최대 응력이 나는 자리의 응력', 'MPa', 1e6] };
    const lines = file.solver === 'solid3d_harmonic' ? (result.series ?? []).filter(({ name }) => name in names) : [];
    if (!lines.length) return null;
    responses.show(lines.map(({ name, values, along_values: at }) => { const [text, unit, scale] = names[name]; return { name: text, unit, times: at, values: values.map((value) => value / scale) }; }));
    responses.mark((view.isShown ? view.frequency : null) ?? result.quantities.find(({ name }) => name === 'max_von_mises_frequency').value);
    return make('div', { className: 'group' }, make('h3', {}, '흔드는 진동수마다'), responses.element);
  }

  // 불규칙한 진동: 바닥의 세기와, 응력이 가장 큰 자리의 응력의 세기. 두 축이 모두 로그다.
  function drawDensities() {
    const names = { base_acceleration_density: ['바닥의 세기', 'g²/Hz', STANDARD_GRAVITY ** 2], peak_point_von_mises_density: ['최대 응력이 나는 자리의 응력의 세기', 'MPa²/Hz', 1e12] };
    const lines = isRandom() ? (result.series ?? []).filter(({ name }) => name in names) : [];
    if (!lines.length) return null;
    densities.show(lines.map(({ name, values, along_values: at }) => { const [text, unit, scale] = names[name]; return { name: text, unit, times: at, values: values.map((value) => value / scale) }; }));
    return make('div', { className: 'group' }, make('h3', {}, '진동수마다의 세기'), densities.element, weak('응력의 봉우리가 높은 진동수가 부품을 가장 많이 흔듭니다. 그 진동수를 피하게 부품을 단단하게 하면 응력이 줄어듭니다.'));
  }

  // 3D에서 누른 점마다의 값.
  function drawPoints() {
    if (!view.isShown) return null;
    const { list } = view.points, names = isVibration() ? [[null, view.name]] : fields();
    const valuesOf = (entry) => names.filter(([, name]) => view.isSectionField(name) === entry.isInside).map(([text, name]) => [text, view.pointText(entry, name), entry.values[name]?.vector]).filter(([, shown]) => shown !== null);
    const rows = list.map((entry, at) => make('li', {}, make('div', { className: 'row keep' }, make('strong', { className: 'grow' }, `점 ${at + 1}`),
      make('button', { type: 'button', 'aria-label': `점 ${at + 1} 빼기`, onclick: () => { view.points.remove(entry); view.pointsChanged(); } }, '빼기')),
      ...valuesOf(entry).map(([text, shown, vector]) => make('p', {}, `${text ? `${text} ` : ''}${shown}`, text && vector ? make('span', { className: 'weak' }, ` (${AXES.map((axis, way) => `${axis} ${short(1000 * vector[way], 3)}`).join(', ')})`) : null)),
      weak(`자리 ${AXES.map((axis, way) => `${axis} ${short(1000 * entry.point[way], 4)}`).join(', ')} mm`)));
    return make('div', { className: 'group' }, make('h3', {}, '누른 점의 값'), list.length ? make('ol', { className: 'points' }, ...rows) : weak('3D에서 부품을 누르면 그 자리의 값이 나옵니다.'),
      list.length > 1 ? make('button', { type: 'button', onclick: () => { view.points.clear(); view.pointsChanged(); } }, '모두 빼기') : null);
  }

  // 자른 면의 방향과 자리.
  function drawSection() {
    const { axis, place } = view.section, [lower, upper] = view.sectionRange(axis);
    const placeText = () => `${AXES[axis]} = ${short(1000 * view.section.place, 3)} mm`;
    const shown = make('span', {}, placeText());
    const slider = make('input', { type: 'range', min: 0, max: 1, step: 0.005, value: (place - lower) / (upper - lower), className: 'grow', 'aria-label': '자른 면의 자리',
      oninput: (event) => { view.setSection(axis, lower + Number(event.target.value) * (upper - lower)); shown.textContent = placeText(); } });
    const ways = AXES.map((name, at) => make('button', { type: 'button', 'aria-pressed': String(at === axis), 'aria-label': `${name}에 수직으로 자르기`,
      onclick: () => { const ends = view.sectionRange(at); view.setSection(at, (ends[0] + ends[1]) / 2); draw(); } }, name));
    return [make('div', { className: 'row' }, make('span', {}, '자르는 방향'), ...ways), make('div', { className: 'row' }, shown, slider)];
  }

  function drawTrust() {
    // 난류, 정상 상태, 감쇠비의 경고는 믿을 근거에 이미 있다.
    const warnings = result.warnings.filter((text) => !/^(flow\.reynolds_number|result\.steady|analysis\.damping_ratio):|^정상 상태에/.test(text)).map((text) => text.replace(/^[a-z_.]+: ((경고|주의): )?/, ''));
    return make('div', { className: 'group' }, make('h3', {}, '믿을 근거'),
      ...result.checks.map((check) => make('p', { className: check.status === 'ok' ? '' : 'warning' }, `${CHECK_TEXTS[check.status]}: ${check.text}`)),
      ...warnings.map((text) => make('p', { className: 'warning' }, `주의: ${text}`)),
      make('p', { className: 'weak' }, `풀이 시간 ${Math.round(result.elapsed_s ?? 0)}초, 실행 ${result.run_id}`));
  }

  // 새 결과에서는 지운 특징의 자리를 처음부터 보인다.
  function showFeatures() {
    if (result?.run_id !== pickedRun) [picked, pickedRun] = [new Set((result?.features ?? []).filter((feature) => feature.state === 'removed').map((feature) => feature.number)), result?.run_id];
    app.featureLabels = featureLabels(result?.features, picked);
    app.showLabels();
  }

  function draw() {
    showFeatures();
    if (!file.data) return refill(body, weak('해석을 만들거나 열면 여기서 풀고 결과를 봅니다.'));
    refill(body, drawRun(), result && !result.is_current ? make('p', { className: 'warning' }, '아래는 조건을 고치기 전의 결과입니다. 다시 푸십시오.') : null,
      ...(result ? [drawJudgement(), isVibration() ? drawModes() : null, drawValues(), drawView(), drawTime(), drawResponse(), drawDensities(), pointGroup = drawPoints(), featureList(app, result, picked, draw), drawTrust()] : []));
  }

  app.on('case', read);
  app.on('points', draw);
  draw();
}
