function records = lib_electrical_312r_probe(output_folder, selected, tolerance_factor)
% 작업 312r: Magnetic Core, Stepper Motor Driver 두 종류, Dynamic Load 두 종류를 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312r_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312r_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312r_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9 (사례마다 다르면 tolerance에 적었다), AbsTol = RelTol/100. Simscape 국소 풀이기는 쓰지 않는다.
% 열은 블록의 시뮬레이션 기록(simlog)에서 읽는다. 적지 않은 파라미터는 블록 기본값이다.
% 결과 설명: docs/problems/312r-pc-probe.md
%
% Magnetic Core (mc_*). 처음 H, B는 0이다.
%   mc_ja, mc_datasheet, mc_table: Jiles-Atherton, 자기 특성, BH 표 방식. 5 V (진폭) 50 Hz → 5 Ω → Winding (100회). 60 ms.
%   mc_eddy:       자기 특성 방식 + 맴돌이 손실. 같은 회로.
%   mc_eddy_mmf:   Jiles-Atherton + 맴돌이 손실. 기자력 96 A·t (진폭), 50 Hz로 직접 구동.
%   mc_heat:       Jiles-Atherton + 열. 권선 회로. 열 질량 1 mJ/K, 0.05 W/K로 300 K 외기에 식힌다.
%   mc_average:    Jiles-Atherton, 손실 평균 시간 20 ms. 기자력 구동.
%   mc_minor:      Jiles-Atherton. 기자력 20·sin(2π·50t) + 12·sin(2π·150t). 작은 고리를 만든다.
%   mc_map:        자기 특성 방식에서 Br/Bs 8개, Hs/Hc 5개를 바꾼 처음 자화 곡선. 블록이 거부한 조건은 뺀다. 첫 열은 t_s가 아니라 조건 번호다.
% Stepper Motor Driver (sd_*), Unipolar (su_*). ENA는 0/5 V, 100 Hz 펄스 (처음 상승 2 ms, 폭 5 ms). REV는 64 ms에 0 → 5 V. 120 ms.
%   sd_full, sd_half, sd_micro: 상마다 5 Ω. sd_micro_rl: 상마다 1 Ω + 2 mH. sd_micro_weak: 상마다 20 Ω (전류가 1.2 A에 못 미친다).
%   sd_supply_full, sd_supply_micro: 전원 포트 있음, 12 V. sd_enable_high: ENA가 처음부터 5 V이고 5 ms에 0이 된다.
%   sd_averaged, sd_averaged_half: ENA −3 V → 7 V 경사. su_full, su_half, su_averaged: 가운데 탭과 끝 사이마다 5 Ω.
% Dynamic Load (dl_*)
%   dl_dc_voltage: 1 kW. −50 V → 150 V (1 s). dl_dc_width: 천이 전압 폭 5 V. dl_dc_power: 50 V, P = −500 → 500 W.
%   dl_ac_*: 300 V (실효값) 60 Hz. step: P 1 → 2 kW (0.1 s), Q 0 → 800 var (0.15 s). sag, low: 0.1 s에 240 V, 140 V로. phase: 0.1 s에 위상 +30°.
%            initial: 초기 추정 100 V, 40°. sag, low, phase, initial은 P 1 kW, Q 500 var.
%   dl_3ph_*: 상간 200 V (실효값) 60 Hz. 같은 이름의 같은 변화 (0.05 s, sag 140 V, low 60 V). unbalance: a상만 절반으로.
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [core_cases(T), driver_cases(T), load_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
if isempty(selected) || any(strcmp(selected, 'mc_map')), records.mc_map = record_map(T, output_folder, tolerance_factor); end
end

function spec = make_spec(name, blocks, stop_s, steps, device, columns, tolerance)
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'device', device, 'columns', {columns}, 'tolerance', tolerance);
end

function block = ramp(name, node, initial, slope)
block = {name, 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str(slope, 17), 'initial_output', num2str(initial, 17)}, {'R1', node}};
end

% ---------- Magnetic Core ----------
function parameters = core_mode(name), parameters = {'parameterization_option', ['ee.enum.passive.parameterizationOption.' name]}; end

function blocks = mmf_drive(signal_blocks)
blocks = [{{'Drive', 'fl_lib/Magnetic/Magnetic Sources/Controlled MMF Source', {}, {'L1', 'n', 'R1', 's', 'R2', 'mground'}}
           {'Reference', 'fl_lib/Magnetic/Magnetic Elements/Magnetic Reference', {}, {'L1', 'mground'}}}; signal_blocks];
end

function cases = core_cases(T)
core = @(parameters, ports) {'Core', 'ee_lib/Passive/Magnetic Core', parameters, ports};
ports = {'L1', 'n', 'R1', 'mground'};
thermal_ports = {'L1', 'n', 'L2', 'h', 'R1', 'mground'};
winding = {{'Winding', 'ee_lib/Passive/Winding', {'Nw', '100'}, {'L1', 'p', 'L2', 'ground', 'R1', 'n', 'R2', 'mground'}}
           {'Reference', 'fl_lib/Magnetic/Magnetic Elements/Magnetic Reference', {}, {'L1', 'mground'}}
           T.sine_signal('Signal', 's', 5, 0, 50, 0); T.voltage_source('Supply', 's', 'q'); T.resistor('Series', 'q', 'p', 5)};
cooling = {{'Convection', 'fl_lib/Thermal/Thermal Elements/Convective Heat Transfer', {'area', '1', 'heat_tr_coeff', '0.05'}, {'L1', 'h', 'R1', 'ambient'}}
           {'Ambient', 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature', '300'}, {'L1', 'ambient'}}};
full_drive = mmf_drive({T.sine_signal('Signal', 's', 96, 0, 50, 0)});
minor_drive = mmf_drive({T.sine_signal('Signal1', 's1', 20, 0, 50, 0); T.sine_signal('Signal2', 's2', 12, 0, 150, 0)
                         {'Sum', 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', 's1', 'L2', 's2', 'R1', 's'}}});
eddy = {'computeEddyLosses', 'true'};
base = {'mmf', 'mmf_A', 'A'; 'phi', 'flux_Wb', 'Wb'; 'H', 'H_A_per_m', 'A/m'; 'B', 'B_T', 'T'; 'M', 'M_A_per_m', 'A/m'
        'power_dissipated_hysteresis', 'hysteresis_loss_W', 'W'};
coil = [{'Winding.v', 'winding_V', 'V'; 'Winding.i', 'winding_A', 'A'}; base];
with_eddy = {'power_dissipated_eddy_currents', 'eddy_loss_W', 'W'};
heat = {'T', 'T_K', 'K'; 'Q', 'heat_in_W', 'W'};
cases = {
  make_spec('mc_ja', [{core(core_mode('JilesAtherton'), ports)}; winding], 0.06, 3000, 'Core', coil, 1e-9)
  make_spec('mc_datasheet', [{core(core_mode('magneticParams'), ports)}; winding], 0.06, 3000, 'Core', coil, 1e-9)
  make_spec('mc_table', [{core(core_mode('BH'), ports)}; winding], 0.06, 3000, 'Core', coil, 1e-9)
  make_spec('mc_eddy', [{core([core_mode('magneticParams') eddy], ports)}; winding], 0.06, 3000, 'Core', [coil; with_eddy], 1e-6)
  make_spec('mc_eddy_mmf', [{core([core_mode('JilesAtherton') eddy], ports)}; full_drive], 0.06, 6000, 'Core', [base; with_eddy], 1e-9)
  make_spec('mc_heat', [{core([core_mode('JilesAtherton') {'thermalEnable', 'true', 'thermalMass', '1e-3'}], thermal_ports)}; winding; cooling], 0.06, 3000, 'Core', [coil; heat], 1e-8)
  make_spec('mc_average', [{core([core_mode('JilesAtherton') {'averaging_period', '2e-2'}], ports)}; full_drive], 0.06, 6000, 'Core', base, 1e-9)
  make_spec('mc_minor', [{core(core_mode('JilesAtherton'), ports)}; minor_drive], 0.04, 8000, 'Core', base, 1e-9)}';
end

function data = record_map(T, output_folder, factor)
% 처음 자화 곡선 (H를 0에서 Hs까지 sin 모양으로 올림)만 필요하다. Hc = 151 A/m, Bs = 1.25 T, 길이 32 mm.
Hc = 151; Bs = 1.25;
data = zeros(0, 7);
condition = 0;
for remanence_ratio = [0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9]
  for field_ratio = [5 10 20 40 80]
    Hs = field_ratio*Hc;
    parameters = [core_mode('magneticParams') {'remanence', num2str(remanence_ratio*Bs, 17), 'Hs', num2str(Hs, 17)}];
    blocks = [{{'Core', 'ee_lib/Passive/Magnetic Core', parameters, {'L1', 'n', 'R1', 'mground'}}}; mmf_drive({T.sine_signal('Signal', 's', Hs*0.032, 0, 1, 0)})];
    columns = {'H', '', 'A/m'; 'M', '', 'A/m'; 'Heq', '', 'A/m'; 'dMdHH', '', '1'};
    condition = condition + 1;
    try
      values = simulate(T, make_spec('mc_map', blocks, 0.24, 48, 'Core', columns, 1e-9), factor);
    catch problem
      fprintf('mc_map 조건 %d (Br/Bs %g, Hs/Hc %g)은 블록이 거부했다: %s\n', condition, remanence_ratio, field_ratio, problem.identifier);
      continue
    end
    data = [data; repmat([condition remanence_ratio field_ratio], 48, 1), values(2:end, 2:end)]; %#ok<AGROW>
  end
end
write_csv(output_folder, 'mc_map', {'condition', 'Br_per_Bs', 'Hs_per_Hc', 'H_A_per_m', 'M_A_per_m', 'H_effective_A_per_m', 'dM_dH'}, data);
end

% ---------- 스테퍼 구동기 ----------
function cases = driver_cases(T)
bipolar = 'ee_lib/Electromechanical/Reluctance & Stepper/Stepper Motor Driver';
unipolar = 'ee_lib/Electromechanical/Reluctance & Stepper/Unipolar Stepper~Motor Driver';
root = 'ee.enum.electromech.';
mode = @(name) {'stepping_mode', [root 'steppingMode.' name]};
half = {'half_stepping', [root 'steppingModeAveraged.halfStep']};
averaged = {'step_or_av', [root 'simulationMode.averaged']};
supply = {'supply_ports', 'ee.enum.supply_ports.showsupply'};
logic = {'L1', 'ena', 'L2', 'ground', 'L3', 'rev'};
two_phase = [logic {'R1', 'ap', 'R2', 'am', 'R3', 'bp', 'R4', 'bm'}];
two_phase_supply = [logic {'L4', 'vm', 'R1', 'ap', 'R2', 'am', 'R3', 'bp', 'R4', 'bm', 'R5', 'ground'}];
six_wire = [logic {'R1', 'ap', 'R2', 'a0', 'R3', 'am', 'R4', 'bp', 'R5', 'b0', 'R6', 'bm'}];
pulse = {{'Enable', 'ee_lib/Sources/Pulse Voltage Source', {'V1', '0', 'V2', '5', 'TD', '2e-3', 'TR', '1e-6', 'TF', '1e-6', 'PW', '5e-3', 'PER', '10e-3'}, {'L1', 'ena', 'R1', 'ground'}}
         T.step_signal('Direction', 'r', 0.064, 0, 5); T.voltage_source('Reverse', 'r', 'rev')};
high = {T.step_signal('EnableSignal', 'e', 5e-3, 5, 0); T.voltage_source('Enable', 'e', 'ena'); T.dc_voltage('Reverse', 'rev', 0)};
rise = {ramp('EnableSignal', 'e', -3, 10); T.voltage_source('Enable', 'e', 'ena'); T.step_signal('Direction', 'r', 0.8, 0, 5); T.voltage_source('Reverse', 'r', 'rev')};
tie = {T.resistor('TieA', 'am', 'ground', 1e3); T.resistor('TieB', 'bm', 'ground', 1e3)};
plain = @(ohm) [{T.resistor('LoadA', 'ap', 'am', ohm); T.resistor('LoadB', 'bp', 'bm', ohm)}; tie];
coils = [{T.resistor('LoadA', 'ap', 'xa', 1); T.inductor('CoilA', 'xa', 'am', 2e-3, 0); T.resistor('LoadB', 'bp', 'xb', 1); T.inductor('CoilB', 'xb', 'bm', 2e-3, 0)}; tie];
source = {T.dc_voltage('Motor', 'vm', 12)};
taps = {T.resistor('LoadA1', 'ap', 'a0', 5); T.resistor('LoadA2', 'am', 'a0', 5); T.resistor('LoadB1', 'bp', 'b0', 5); T.resistor('LoadB2', 'bm', 'b0', 5)};
pins = {'ENA.v', 'ENA_V', 'V'; 'REV.v', 'REV_V', 'V'; 'pA.v', 'Ap_V', 'V'; 'nA.v', 'Am_V', 'V'; 'pB.v', 'Bp_V', 'V'; 'nB.v', 'Bm_V', 'V'};
currents = {'iA', 'iA_into_Ap_A', 'A'; 'iB', 'iB_into_Bp_A', 'A'};
two = @(name, parameters, others, stop_s, steps) make_spec(['sd_' name], [{{'Driver', bipolar, parameters, two_phase}}; others], stop_s, steps, 'Driver', [pins; currents], 1e-9);
mean_two = @(name, parameters) make_spec(['sd_' name], [{{'Driver', bipolar, parameters, two_phase}}; rise; plain(5)], 1, 100, 'Driver', pins, 1e-9);
with_supply = @(name, parameters) make_spec(['sd_' name], [{{'Driver', bipolar, [supply parameters], two_phase_supply}}; pulse; plain(5); source], 0.12, 2400, 'Driver', ...
    [pins; {'Motor.i', 'supply_A', 'A'}], 1e-9);
six = @(name, parameters, others, stop_s, steps) make_spec(['su_' name], [{{'Driver', unipolar, parameters, six_wire}}; others; taps], stop_s, steps, 'Driver', ...
    {'ENA.v', 'ENA_V', 'V'; 'REV.v', 'REV_V', 'V'; 'pA.v', 'Ap_V', 'V'; 'cA.v', 'A0_V', 'V'; 'nA.v', 'Am_V', 'V'; 'pB.v', 'Bp_V', 'V'; 'cB.v', 'B0_V', 'V'; 'nB.v', 'Bm_V', 'V'}, 1e-9);
cases = {two('full', mode('fullStep'), [pulse; plain(5)], 0.12, 2400), two('half', mode('halfStep'), [pulse; plain(5)], 0.12, 2400), ...
         two('micro', mode('microStep'), [pulse; plain(5)], 0.12, 2400), two('micro_rl', mode('microStep'), [pulse; coils], 0.12, 6000), ...
         two('micro_weak', mode('microStep'), [pulse; plain(20)], 0.12, 2400), two('enable_high', mode('fullStep'), [high; plain(5)], 0.01, 1000), ...
         mean_two('averaged', averaged), mean_two('averaged_half', [averaged half]), ...
         with_supply('supply_full', mode('fullStep')), with_supply('supply_micro', mode('microStep')), ...
         six('full', {}, pulse, 0.12, 2400), six('half', half, pulse, 0.12, 2400), six('averaged', averaged, rise, 1, 100)};
end

% ---------- 동적 부하 ----------
function cases = load_cases(T)
single = 'ee_lib/Passive/Dynamic Load';
constant = @(name, node, value) T.constant_signal(name, node, value);
drive = T.voltage_source('Supply', 's', 'p');
dc_columns = {'P', 'P_W', 'W'; 'v', 'v_V', 'V'; 'i', 'i_A', 'A'};
dc = @(name, parameters, others) make_spec(['dl_dc_' name], [{{'Load', single, parameters, {'L1', 'p', 'L2', 'pw', 'R1', 'ground'}}}; others], 1, 1000, 'Load', dc_columns, 1e-9);
sweep = {ramp('Signal', 's', -50, 200); drive; constant('Power', 'pw', 1000)};
cases = {dc('voltage', {}, sweep), dc('width', {'deltaV', '5'}, sweep), dc('power', {}, {T.dc_voltage('Supply', 'p', 50); ramp('Power', 'pw', -500, 1000)})};
changes = {T.step_signal('Active', 'pw', 0.1, 1000, 2000); T.step_signal('Reactive', 'qw', 0.15, 0, 800)};
steady = {constant('Active', 'pw', 1000); constant('Reactive', 'qw', 500)};
peak = 300*sqrt(2);
rotate = {2*sin(pi/12), pi/2 + pi/12};
ac = @(name, parameters, extra, others) make_spec(['dl_ac_' name], ...
    [{{'Load', single, [{'load_type', 'ee.enum.dc_ac.ac'} parameters], {'L1', 'p', 'L2', 'pw', 'L3', 'qw', 'R1', 'ground'}}; drive}; changing_sine(T, '', 's', peak, 0, 0.1, extra{1}*peak, extra{2}); others], ...
    0.2, 2000, 'Load', {'P', 'P_W', 'W'; 'Q', 'Q_var', 'V*A'; 'v', 'v_V', 'V'; 'i', 'i_A', 'A'}, 1e-6);
cases = [cases, {ac('step', {}, {0, 0}, changes), ac('sag', {}, {-0.2, 0}, steady), ac('low', {}, {-160/300, 0}, steady), ac('phase', {}, rotate, steady), ...
                 ac('initial', {'Vrms_ini', '100', 'Vang_ini', '40'}, {0, 0}, steady)}];
cases = [cases, {three_phase(T, 'step', {}, {0, 0}, [1 1 1], {T.step_signal('Active', 'pw', 0.04, 1000, 2000); T.step_signal('Reactive', 'qw', 0.08, 0, 800)}), ...
                 three_phase(T, 'sag', {}, {-0.3, 0}, [1 1 1], steady), three_phase(T, 'low', {}, {-0.7, 0}, [1 1 1], steady), ...
                 three_phase(T, 'phase', {}, rotate, [1 1 1], steady), three_phase(T, 'initial', {'Vline_rms_ini', '60', 'Vang_ini', '40'}, {0, 0}, [1 1 1], steady), ...
                 three_phase(T, 'unbalance', {}, {-0.5, 0}, [1 0 0], steady)}];
end

function spec = three_phase(T, name, parameters, extra, applies, others)
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'L4', 'pw', 'L5', 'qw'};
blocks = [{{'Load', 'ee_lib/Passive/Dynamic Load~(Three-Phase)', [{'port_option', 'ee.enum.threePhasePort.expanded'} parameters], ports}}; others];
peak = 200*sqrt(2/3);
for k = 1:3
  phase = char('a' + k - 1);
  blocks = [blocks; changing_sine(T, phase, ['s' phase], peak, -2*pi/3*(k - 1), 0.05, extra{1}*peak*applies(k), extra{2}); {T.voltage_source(['Supply' phase], ['s' phase], phase)}]; %#ok<AGROW>
end
columns = {'P', 'P_W', 'W'; 'Q', 'Q_var', 'V*A'; 'a.v', 'va_V', 'V'; 'b.v', 'vb_V', 'V'; 'c.v', 'vc_V', 'V'; 'I', {'ia_A', 'ib_A', 'ic_A'}, 'A'};
spec = make_spec(['dl_3ph_' name], blocks, 0.12, 2400, 'Load', columns, 1e-9);
end

% peak·sin(ωt + φ)에, start_s부터 extra·sin(ωt + φ + shift)를 더한 신호 (60 Hz).
function blocks = changing_sine(T, tag, node, peak, phase, start_s, extra, shift)
blocks = {T.sine_signal(['Main' tag], ['main' tag], peak, 0, 60, phase); T.sine_signal(['Extra' tag], ['extra' tag], 1, 0, 60, phase + shift)
          T.step_signal(['Gate' tag], ['gate' tag], start_s, 0, extra)
          {['Product' tag], 'fl_lib/Physical Signals/Functions/PS Product', {}, {'L1', ['extra' tag], 'L2', ['gate' tag], 'R1', ['added' tag]}}
          {['Sum' tag], 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', ['main' tag], 'L2', ['added' tag], 'R1', node}}};
end

% ---------- 실행과 저장 ----------
function data = simulate(T, spec, factor)
model = T.model('k312r_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
tolerance = spec.tolerance*factor;
% 평균과 창 적분이 지연 연산을 쓰므로 지연 기록의 메모리 한도 [kB]를 올린다.
set_param([model '/Solver'], 'DelaysMemoryBudget', '1000000');
set_param(model, 'RelTol', num2str(tolerance, 17), 'AbsTol', num2str(tolerance/100, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
if strncmp(spec.name, 'dl_ac_', 6), set_param(model, 'MaxStep', '2e-4'); end
result = sim(model, 'TimeOut', 400);
if numel(result.tout) ~= spec.steps + 1, error('%s: 제한 시간 안에 끝나지 않았다 (%d점).', spec.name, numel(result.tout)); end
data = result.tout(:);
for k = 1:size(spec.columns, 1)
  parts = strsplit(spec.columns{k, 1}, '.');
  node = result.simlog;
  if ~any(strcmp(parts{1}, {'Winding', 'Motor'})), node = node.(spec.device); end
  for part = parts, node = node.(part{1}); end
  time_s = node.series.time;
  if ~isequal(time_s(:), result.tout(:)), error('%s: 기록 시각이 출력 시각과 다르다.', spec.name); end
  data = [data, node.series.values(spec.columns{k, 3})]; %#ok<AGROW>
end
end

function data = record(T, spec, output_folder, factor)
data = simulate(T, spec, factor);
names = {'t_s'};
for k = 1:size(spec.columns, 1), names = [names, spec.columns{k, 2}]; end %#ok<AGROW>
write_csv(output_folder, spec.name, names, data);
end

function write_csv(output_folder, name, names, data)
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312r_' name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', name, size(data, 1), size(data, 2));
end
