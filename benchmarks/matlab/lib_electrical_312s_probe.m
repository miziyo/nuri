function records = lib_electrical_312s_probe(output_folder, selected, tolerance_factor)
%LIB_ELECTRICAL_312S_PROBE 작업 312s: N-Channel IGBT, LDMOS FET (N, P), SPICE NIGBT를 밖에서 측정한다.
%
%   lib_electrical_312s_probe('../data')                 % 모든 사례
%   lib_electrical_312s_probe('../data', {'ig_out_10'})  % 고른 사례만
%   lib_electrical_312s_probe(folder, {}, 10)            % 허용 오차를 10배로
%
% 블록 원본은 열지 않는다. 파라미터 창, 단자 값, 공개된 simlog만 쓴다.
% 출력: simscape_lib_electrical_312s_<사례>.csv. 첫 열은 시간 t_s다. 식과 결론: docs/problems/312s-pc-probe.md
% 따로 적지 않은 값은 블록 기본값이다. 정적 사례는 0.1 s까지 게이트를 올리고, 컬렉터나 드레인은 천천히 올린다.
%
% ig_ : N-Channel IGBT
%   ig_out_7, _10, _15     출력 특성, V_GE = 7, 10, 15 V, V_CE 0 -> 8 V
%   ig_transfer            전달 특성, V_CE = 8 V, V_GE 0 -> 12 V
%   ig_leakage             V_GE = 0 V, V_CE 0 -> 700 V
%   ig_hot_sat, ig_hot_eg  398.15 K, 온도 방식 두 가지 (Ices와 Vce(sat), Vce(sat)와 EG)
%   ig_cap_vge0            표 용량 (Cies, Cres, Coes, 이 스크립트의 표), V_GE = 0, V_CE = 40 sin(2 pi 250 t)
%   ig_cap_two             표 용량 (Cge, Cgc, Cce, V_GE 축 포함, 이 스크립트의 표), V_GE 사인, V_CE 램프
%   ig_cap_oxide           비선형 C_GC (산화막 용량), V_CE = 0, V_GE = 12 sin(2 pi 1000 t)
%   ig_gate_charge         게이트 전류 1 A로 켜기, 300 V와 3 Ohm
%   ig_switch_r            저항 부하 300 V, 3 Ohm, 게이트 저항 10 Ohm, 0/15 V
%   ig_switch_l            유도 부하 300 uH + 30 Ohm과 환류 다이오드
%   ig_transit             저항 부하, TF = 1 us (작은 용량)
%   ig_table               2차원 표 (이 스크립트의 표), V_GE = 7 V, V_CE 0 -> -3 -> 12 V
%   ig_table_beyond        같은 표, V_GE = 20 V, V_CE 0 -> 30 V (표 밖)
%   ig_table_tail          같은 표, TT = 2 us, 저항 부하
%   ig_table_hot           3차원 표, 75 degC, V_GE = 12 V
%   ig_heat                열 포트가 있는 형태, V_GE = 7 V, V_CE 0 -> 2 V, 열 포트 300 K
% ln_, lp_ : N-Channel, P-Channel LDMOS FET. 게이트 저항 1 Ohm, 드레인 저항 1 Ohm을 직렬로 단다
%   ln_out_3, _5, _8, _12  출력 특성 (전원 0 -> 30 V), lp_out_5는 부호를 바꾼 P채널
%   ln_transfer            전원 10 V, V_GS 0 -> 12 V
%   ln_channel             채널만: 이득 1 A/V^2, 드리프트 저항 1 mOhm, 전원 5 V, V_GS 0 -> 12 V
%   ln_drift               드리프트 영역만: 채널 이득 1e4 A/V^2, V_GS = 8 V
%   ln_charge, ln_charge0  ln_channel에 채널 산화막 용량만 남긴 것, 전원 5 V와 0 V
%   ln_diode               바디 다이오드, V_GS = -3 V
%   ln_hot                 125 degC, V_GS = 5 V
%   ln_switch, ln_recovery 저항 부하 20 V, 10 Ohm / 다이오드 역회복 (-2 V -> 5 V)
% sn_ : SPICE NIGBT. 게이트 저항 10 Ohm, 컬렉터 저항 1 Ohm을 직렬로 단다
%   sn_out_6, _8, _10, _15 출력 특성 (전원 0 -> 60 V), sn_high는 V_GE = 8 V, 전원 0 -> 600 V
%   sn_switch_r            300 V, 30 Ohm, 게이트 저항 100 Ohm, 1~11 us 켜짐
%   sn_switch_tau          같은 회로, TAU = 2 us
%   sn_switch_l            유도 부하 300 uH + 30 Ohm과 환류 다이오드
if nargin < 1, output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
load_system('ee_lib');
T = simscape_record_tools();
cases = [igbt_cases(T), ldmos_cases(T), hefner_cases(T)];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  try
    records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
  catch problem
    fprintf('!! %s: %s\n', spec.name, problem.message);
  end
end
end

function spec = make_spec(name, blocks, stop_s, steps, columns, tolerance)
spec = struct('name', name, 'blocks', {blocks}, 'stop_s', stop_s, 'steps', steps, 'columns', {columns}, 'tolerance', tolerance);
end

function blocks = piecewise(name, node, time_s, value)
% 조각 선형 신호: 상수와 램프의 합
slope = [diff(value)./diff(time_s), 0];
change = [slope(1), diff(slope)];
blocks = {{[name 'Start'], 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', num2str(value(1), 17)}, {'R1', [node 'a0']}}};
for k = 1:numel(time_s)
  target = sprintf('%sa%d', node, k);
  if k == numel(time_s), target = node; end
  blocks = [blocks
            {{sprintf('%sRamp%d', name, k), 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', num2str(change(k), 17), 'start_time', num2str(time_s(k), 17)}, {'R1', sprintf('%sp%d', node, k)}}
             {sprintf('%sAdd%d', name, k), 'fl_lib/Physical Signals/Functions/PS Add', {}, {'L1', sprintf('%sa%d', node, k-1), 'L2', sprintf('%sp%d', node, k), 'R1', target}}}]; %#ok<AGROW>
end
end

function blocks = supply(T, name, node, time_s, value)
blocks = [piecewise(name, [node 's'], time_s, value); {T.voltage_source([name 'Source'], [node 's'], node)}];
end

function blocks = clamped_inductor(from, to)
blocks = {{'Coil', 'fl_lib/Electrical/Electrical Elements/Inductor', {'l', '300e-6', 'r', '0', 'g', '0'}, {'L1', from, 'R1', 'mid'}}
          {'LoadR', 'fl_lib/Electrical/Electrical Elements/Resistor', {'R', '30'}, {'L1', 'mid', 'R1', to}}
          {'Freewheel', 'fl_lib/Electrical/Electrical Elements/Diode', {'Vf', '0.6', 'Ron', '0.05', 'Goff', '1e-6'}, {'L1', to, 'R1', from}}};
end

% ---------- N-Channel IGBT ----------
function cases = igbt_cases(T)
source = 'ee_lib/Semiconductors &~Converters/N-Channel IGBT';
ports = {'L1', 'g', 'R1', 'c', 'R2', 'ground'};
root = 'ee.enum.igbt.';
device = @(parameters) {{'Device', source, parameters, ports}};
pins = {'vge', 'vge_V', 'V'; 'vce', 'vce_V', 'V'; 'ig', 'ig_A', 'A'; 'ic', 'ic_A', 'A'};
inner = [pins; {'mosfet.vgs', 'mos_vgs_V', 'V'; 'mosfet.vds', 'mos_vds_V', 'V'; 'mosfet.ids', 'mos_id_A', 'A'
                'transistor.vbe', 'pnp_vbe_V', 'V'; 'transistor.vbc', 'pnp_vbc_V', 'V'; 'transistor.Icc', 'pnp_icc_A', 'A'; 'transistor.Iec', 'pnp_iec_A', 'A'}];
fixed_caps = [pins; {'capacitor_ge.i', 'ige_A', 'A'; 'capacitor_cg.i', 'icg_A', 'A'}];
table_caps = [pins; {'capacitors.iGE', 'ige_A', 'A'; 'capacitors.iCG', 'icg_A', 'A'; 'capacitors.iCE', 'ice_A', 'A'}];
static = @(name, parameters, gate, time_s, value, columns, steps) make_spec(name, ...
    [device(parameters); supply(T, 'Gate', 'g', [0 .1], [0 gate]); supply(T, 'Collector', 'c', time_s, value)], 1, steps, columns, 1e-8);
hot = @(name) {'T_param', [root 'temperatureParameterization.' name], 'Tdevice', '398.15'};
capacitance = @(name) {'C_param', [root 'capacitanceParam.' name]};
axis_v = {'C_Vce_vec', '[0 1 2 5 10 20 40]'};
own_cies = [capacitance('tabulatedciss') axis_v {'C_ies_vec', '[60 40 32 28 27 26 25]', 'C_res_vec', '[40 12 7 4 3 2 1.5]', 'C_oes_vec', '[48 22 14 9 6.5 4.5 3.5]'}];
own_cge = [capacitance('tabluatedcge') axis_v {'C_Vge_vec', '[-5 0 10]', 'C_GE_vec', '[25 31 27 25 24 24 23;22 28 24 22 21 21 20;35 41 37 35 34 34 33]', ...
    'C_GC_vec', '[40 12 7 4 3 2 1.5;50 22 17 14 13 12 11.5;70 42 37 34 33 32 31.5]', 'C_CE_vec', '[8 10 7 5 3.5 2.5 2]'}];
oxide = [capacitance('fixedcge') {'charge_linearity_param', [root 'cgcLinearity.nonlinear'], 'C_CE', '1.5'}];
sine = @(name, node, amplitude, hertz) {T.sine_signal(name, [node 's'], amplitude, 0, hertz, 0); T.voltage_source([name 'Source'], [node 's'], node)};
table_mode = {'model_type', [root 'parameterization.lookuptable2D'], 'Vge_vec', '[0 5 10 15]', 'Vce_vec', '[0 1 2 4 8]', 'Ic_mat', '[0 0 0 0 0;0 5 12 18 20;0 40 110 160 180;0 60 190 330 400]'};
table_hot = {'model_type', [root 'parameterization.lookuptable3D'], 'Vge_vec', '[0 5 10 15]', 'Vce_vec', '[0 1 2 4 8]', 'T_vec', '[25 125]', 'Tdevice_3D', '75', ...
    'Ic_mat_3D', 'cat(3,[0 0 0 0 0;0 5 12 18 20;0 40 110 160 180;0 60 190 330 400],[0 0 0 0 0;0 9 16 22 25;0 30 80 120 140;0 45 140 250 300])'};
drive = @() [supply(T, 'Gate', 'gg', [2e-6 2.2e-6 22e-6 22.2e-6], [0 15 15 0]); {T.dc_voltage('Bus', 'b', 300); T.resistor('GateR', 'gg', 'g', 10)}];
resistive = {T.resistor('Load', 'b', 'c', 3)};
fast = {'C_ies', '2.64', 'C_res', '0.27'};
quick = @() [supply(T, 'Bus', 'b', [0 1e-6], [0 300]); supply(T, 'Gate', 'gg', [2e-6 2.05e-6 10e-6 10.05e-6], [0 15 15 0]); {T.resistor('GateR', 'gg', 'g', 10)}];
thermal_device = {{'Device', source, {'SourceFile', 'ee.semiconductors.n_igbt_thermal', 'T_param', [root 'temperatureParameterization.VceEG']}, {'L1', 'g', 'L2', 'h', 'R1', 'c', 'R2', 'ground'}}
                  {'Case', 'fl_lib/Thermal/Thermal Sources/Temperature Source', {'temperature', '300'}, {'L1', 'h'}}};
cases = {
  static('ig_out_7', {}, 7, [0 1], [0 8], inner, 400)
  static('ig_out_10', {}, 10, [0 1], [0 8], inner, 400)
  static('ig_out_15', {}, 15, [0 1], [0 8], inner, 400)
  make_spec('ig_transfer', [device({}); supply(T, 'Collector', 'c', [0 .1], [0 8]); supply(T, 'Gate', 'g', [.1 1], [0 12])], 1, 600, inner, 1e-8)
  static('ig_leakage', {}, 0, [.1 1], [0 700], inner, 400)
  static('ig_hot_sat', hot('IcesVce'), 10, [0 1], [0 8], inner, 400)
  static('ig_hot_eg', hot('VceEG'), 10, [0 1], [0 8], inner, 400)
  make_spec('ig_cap_vge0', [device(own_cies); sine('Collector', 'c', 40, 250); {T.dc_voltage('Gate', 'g', 0)}], 1e-3, 1000, table_caps, 1e-8)
  make_spec('ig_cap_two', [device(own_cge); sine('Gate', 'g', 4, 250); supply(T, 'Collector', 'c', [0 1e-3], [0 7])], 1e-3, 1000, table_caps, 1e-8)
  make_spec('ig_cap_oxide', [device(oxide); sine('Gate', 'g', 12, 1000); {T.dc_voltage('Collector', 'c', 0)}], 1e-3, 1000, fixed_caps, 1e-8)
  make_spec('ig_gate_charge', [device({}); supply(T, 'Bus', 'b', [0 1e-6], [0 300]); resistive; piecewise('Gate', 'gs', [2e-6 2.01e-6], [0 1]); {T.current_source('GateSource', 'gs', 'g')}], 4e-6, 4000, fixed_caps, 1e-7)
  make_spec('ig_switch_r', [device({}); drive(); resistive], 60e-6, 4000, fixed_caps, 1e-7)
  make_spec('ig_switch_l', [device({}); drive(); clamped_inductor('b', 'c')], 60e-6, 4000, fixed_caps, 1e-6)
  make_spec('ig_transit', [device([fast {'TF', '1'}]); quick(); resistive], 20e-6, 4000, [inner; {'pnp_charge.i', 'transit_A', 'A'}], 1e-6)
  static('ig_table', table_mode, 7, [.1 .3 1], [0 -3 12], pins, 400)
  static('ig_table_beyond', table_mode, 20, [.1 1], [0 30], pins, 900)
  make_spec('ig_table_tail', [device([fast table_mode {'TT', '2'}]); quick(); resistive], 20e-6, 4000, [pins; {'transistor.Ic', 'channel_A', 'A'}], 1e-8)
  static('ig_table_hot', table_hot, 12, [.1 1], [0 12], pins, 400)
  make_spec('ig_heat', [thermal_device; supply(T, 'Gate', 'g', [0 .1], [0 7]); supply(T, 'Collector', 'c', [0 1], [0 2])], 1, 400, ...
      [inner; {'mosfet.T', 'T_junction_K', 'K'; 'Case.Q', 'case_heat_W', 'W'}], 1e-7)}';
end

% ---------- LDMOS FET ----------
function cases = ldmos_cases(T)
negative = 'ee_lib/Semiconductors &~Converters/N-Channel LDMOS FET';
positive = 'ee_lib/Semiconductors &~Converters/P-Channel LDMOS FET';
ports = {'L1', 'g', 'R1', 'd', 'R2', 'ground'};
columns = {'V_gs', 'vgs_V', 'V'; 'V_ds', 'vds_V', 'V'; 'Ig', 'ig_A', 'A'; 'Id', 'id_A', 'A'; 'Vgb', 'vgb_minus_vfb_V', 'V'; 'Vsb', 'vsb_V', 'V'
           'Vkb', 'vkb_V', 'V'; 'Vdb', 'vdb_V', 'V'; 'QGoverCox', 'qg_per_cox_V', 'V'; 'QDoverCox', 'qd_per_cox_V', 'V'};
series = {T.resistor('GateR', 'gg', 'g', 1); T.resistor('DrainR', 'dd', 'd', 1)};
circuit = @(source, parameters, gate_t, gate, drain_t, drain) [{{'Device', source, parameters, ports}}; series; supply(T, 'Gate', 'gg', gate_t, gate); supply(T, 'Drain', 'dd', drain_t, drain)];
output = @(name, source, parameters, gate, drain) make_spec(name, circuit(source, parameters, [0 .1], [0 gate], [.1 1], [0 drain]), 1, 600, columns, 1e-5);
transfer = @(name, parameters, drain) make_spec(name, circuit(negative, parameters, [0 .1 .2 1], [0 0 0 12], [0 .1], [0 drain]), 1, 600, columns, 1e-5);
channel = {'Rdref', '1e-3', 'Rdriftref', '1e-3', 'betaref', '[1 1000]'};
channel_charge = [channel {'Cgso', '1e-6', 'Cgdo', '1e-6', 'Cox', '[1600 1e-3]'}];
drift = {'betaref', '[1e4 .01]', 'Rdref', '1e-3'};
hot = {'Tprm', 'ee.enum.temperatureParameterization.simulation', 'Tsim', '125'};
load = {T.dc_voltage('Bus', 'b', 20); T.resistor('Load', 'b', 'd', 10); T.resistor('GateR', 'gg', 'g', 10)};
pulse = {'Pulse', 'ee_lib/Sources/Pulse Voltage Source', {'V1', '-2', 'V2', '5', 'TD', '5e-7', 'TR', '1e-8', 'TF', '1e-8', 'PW', '1', 'PER', '2'}, {'L1', 'dd', 'R1', 'ground'}};
cases = {
  output('ln_out_3', negative, {}, 3, 30)
  output('ln_out_5', negative, {}, 5, 30)
  output('ln_out_8', negative, {}, 8, 30)
  output('ln_out_12', negative, {}, 12, 30)
  output('lp_out_5', positive, {}, -5, -30)
  transfer('ln_transfer', {}, 10)
  transfer('ln_channel', channel, 5)
  output('ln_drift', negative, drift, 8, 100)
  transfer('ln_charge', channel_charge, 5)
  transfer('ln_charge0', channel_charge, 0)
  output('ln_diode', negative, {}, -3, -3)
  make_spec('ln_hot', [{{'Device', negative, hot, ports}; T.resistor('GateR', 'gg', 'g', 100); T.resistor('DrainR', 'dd', 'd', 1); T.dc_voltage('Gate', 'gg', 5)}; supply(T, 'Drain', 'dd', [0 1], [1 30])], 1, 600, columns, 1e-4)
  make_spec('ln_switch', [{{'Device', negative, {}, ports}}; load; supply(T, 'Gate', 'gg', [1e-7 1.1e-7 1.1e-6 1.11e-6], [0 8 8 0])], 2.5e-6, 5000, columns, 1e-5)
  make_spec('ln_recovery', [{{'Device', negative, {}, ports}}; series; {pulse; T.dc_voltage('Gate', 'gg', 0)}], 1e-6, 2000, columns, 1e-4)}';
end

% ---------- SPICE NIGBT ----------
function cases = hefner_cases(T)
source = 'ee_lib/Additional~Components/SPICE Semiconductors/SPICE NIGBT';
ports = {'L1', 'g', 'R1', 'c', 'R2', 'ground'};
core = 'igbt_body.igbt_core.';
inner = @(name, label, unit) {[core name], label, unit};
columns = [{'gx.v', 'vge_V', 'V'; 'cx.v', 'vce_V', 'V'}
           inner('IT', 'ic_A', 'A'); inner('Imos', 'i_mos_A', 'A'); inner('Icss', 'i_css_A', 'A'); inner('Ibss', 'i_bss_A', 'A'); inner('Iqeb', 'i_qeb_A', 'A'); inner('Iccer', 'i_ccer_A', 'A')
           inner('Icdg', 'i_cdg_A', 'A'); inner('Qeb', 'q_base_C', 'C'); inner('Qdg', 'q_dg_C', 'C'); inner('Vbc', 'v_bc_V', 'V'); inner('Vebd', 'v_ebd_V', 'V'); inner('Vae', 'v_ae_V', 'V'); inner('Vgd', 'v_gd_V', 'V')
           inner('Wqb', 'w_quasi_neutral_m', 'm')];
static = @(name, gate, bus) make_spec(name, [{{'Device', source, {}, ports}; T.dc_voltage('Gate', 'gg', gate); T.resistor('GateR', 'gg', 'g', 10); T.resistor('CollectorR', 'cc', 'c', 1)}; supply(T, 'Collector', 'cc', [0 1], [0 bus])], 1, 600, columns, 1e-5);
switching = @(name, parameters, load, tolerance) make_spec(name, [{{'Device', source, parameters, ports}; T.dc_voltage('Bus', 'b', 300); T.resistor('GateR', 'gg', 'g', 100)}; load
    supply(T, 'Gate', 'gg', [1e-6 1.1e-6 11e-6 11.1e-6], [0 15 15 0])], 30e-6, 6000, columns, tolerance);
resistive = {T.resistor('Load', 'b', 'c', 30)};
cases = {
  static('sn_out_6', 6, 60)
  static('sn_out_8', 8, 60)
  static('sn_out_10', 10, 60)
  static('sn_out_15', 15, 60)
  static('sn_high', 8, 600)
  switching('sn_switch_r', {}, resistive, 1e-5)
  switching('sn_switch_tau', {'TAU', '2e-6'}, resistive, 1e-5)
  switching('sn_switch_l', {}, clamped_inductor('b', 'c'), 1e-4)}';
end

% ---------- 실행과 저장 ----------
function data = record(T, spec, output_folder, factor)
model = T.model('k312s_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
tolerance = spec.tolerance*factor;
set_param(model, 'RelTol', num2str(tolerance, 17), 'AbsTol', num2str(tolerance/100, 17), 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off');
result = sim(model, 'TimeOut', 60);
if numel(result.tout) ~= spec.steps + 1, error('제한 시간 안에 끝나지 않았다 (%d점).', numel(result.tout)); end
data = result.tout(:);
names = {'t_s'};
for k = 1:size(spec.columns, 1)
  parts = strsplit(spec.columns{k, 1}, '.');
  node = result.simlog;
  if ~strcmp(parts{1}, 'Case'), node = node.Device; end
  for part = parts, node = node.(part{1}); end
  values = node.series.values(spec.columns{k, 3});
  if numel(values) ~= numel(result.tout), error('%s: 기록 점의 수가 출력과 다르다.', spec.columns{k, 1}); end
  data = [data, values]; %#ok<AGROW>
  names = [names, spec.columns{k, 2}]; %#ok<AGROW>
end
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312s_' spec.name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(names, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('== %s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
