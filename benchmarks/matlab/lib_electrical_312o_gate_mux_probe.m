function records = lib_electrical_312o_gate_mux_probe(output_folder, selected)
% 작업 312o: Gate Multiplexer 5종과 그것을 쓰는 변환기의 게이트 대응을 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312o_gate_mux_probe()                        -> 모두 잰다. CSV는 benchmarks/data/에 쓴다
%   lib_electrical_312o_gate_mux_probe(output_folder, selected) -> 고른 묶음만 ({'mux', 'converter', 'wired', 'record'})
% 묶음:
%   mux:       멀티플렉서만 (G는 열어 둠), Electrical 모드. 포트마다 다른 전압을 1 kΩ을 통해 준다. 화면에 찍는다:
%              묶음 벡터의 원소가 어느 포트의 전압인지, 포트로 들어가는 전류의 최대값.
%   converter: 멀티플렉서 + 변환기. 화면에 찍는다: 입력마다 다른 전압 (모두 문턱 6 V 아래)을 줄 때 어느 소자가 어느 입력을 받는지,
%              그 소자의 양 끝 전압. CSV: 입력을 하나씩 10 V로 켤 때의 소자 전류 (static_<변환기>).
%   wired:     Six-Pulse Electrical의 기준 포트를 변환기의 a, b, c, −에 1 mΩ으로 이을 때의 전류. 화면에 찍는다.
%   record:    Six-Pulse + Converter (Three-Phase), 직류 100 V (+60 V, −40 V), 부하 10, 20, 30 Ω (Y, 접지), 50 Hz 180° 도통, 20 ms.
%              CSV: six_pulse_electrical (게이트 전원은 전원 회로와 분리), six_pulse_ps (같은 게이트를 신호로 줌).
% 파일 이름: simscape_lib_electrical_312o_<이름>.csv. 첫 줄에 열 이름이 있다.
% 결과 설명: docs/problems/312o-pc-probe.md
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {'mux', 'converter', 'wired', 'record'}; end
warning('off', 'all');
T = simscape_record_tools();
records = struct();
if any(strcmp(selected, 'mux')), mux_only(T); end
if any(strcmp(selected, 'converter')), converter_maps(T, output_folder); end
if any(strcmp(selected, 'wired')), wired_case(T); end
if any(strcmp(selected, 'record'))
  records.electrical = six_pulse_record(T, 'electrical', output_folder);
  records.ps = six_pulse_record(T, 'ps', output_folder);
end
end

function path = library(name), path = ['ee_lib/Semiconductors &~Converters/Converters/' name]; end

% 포트 이름은 아이콘에 적힌 순서 (LConn의 순서)다.
function names = port_names(pulses, mode)
electrical = strcmp(mode, 'elec');
switch pulses
  case 'Two',   ps = {'G1', 'G2'};                                         elec = {'G1', 'a', 'G2', 'L'};
  case 'Four',  ps = {'G1', 'G2', 'G3', 'G4'};                             elec = {'G1', 'a', 'G3', 'b', 'G2', 'G4', 'L'};
  case 'Six',   ps = {'GaH', 'GaL', 'GbH', 'GbL', 'GcH', 'GcL'};           elec = {'GaH', 'a', 'GbH', 'b', 'GcH', 'c', 'GaL', 'GbL', 'GcL', 'L'};
  case 'Eight', ps = {'G1', 'G2', 'G3', 'G4', 'G5', 'G6', 'G7', 'G8'};     elec = {'G1', 'a', 'G3', 'b', 'G5', 'c', 'G7', 'd', 'G2', 'G4', 'G6', 'G8', 'L'};
  case 'Twelve'
    ps = {}; elec = {};
    for phase = 'abc', for k = 1:4
      ps{end+1} = sprintf('G%s%d', phase, k); elec = [elec, {sprintf('G%s%d', phase, k), sprintf('K%s%d', phase, k)}]; %#ok<AGROW>
    end, end
end
if electrical, names = elec; else, names = ps; end
end

% 멀티플렉서와 입력 원천. values는 포트마다의 전압 [V]이다.
function blocks = driven_mux(T, pulses, mode, values)
names = port_names(pulses, mode);
ports = {'R1', 'G'};
blocks = {};
for k = 1:numel(names)
  ports = [ports, {sprintf('L%d', k), ['in_' names{k}]}]; %#ok<AGROW>
  if strcmp(mode, 'ps')
    blocks = [blocks; {T.constant_signal(['P_' names{k}], ['in_' names{k}], values(k))}]; %#ok<AGROW>
  else
    blocks = [blocks; {T.dc_voltage(['P_' names{k}], ['src_' names{k}], values(k)); T.resistor(['Z_' names{k}], ['src_' names{k}], ['in_' names{k}], 1e3)}]; %#ok<AGROW>
  end
end
blocks = [{{'Mux', library([pulses '-Pulse Gate~Multiplexer']), {'port_option', ['ee.enum.controlport.' mode]}, ports}}; blocks];
end

function log = static_log(T, blocks)
model = T.model('k312o_', 'static', @(name) struct('blocks', {blocks}, 'stop_s', 1e-6, 'steps', 10), 1);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogToSDI', 'off', 'RelTol', '1e-6', 'AbsTol', '1e-8');
result = sim(model, 'TimeOut', 60);
log = result.nuri_log;
end

function value = last(node), values = node.series.values; value = values(end, :); end

function mux_only(T)
for pulses = {'Two', 'Four', 'Six', 'Eight', 'Twelve'}
  names = port_names(pulses{1}, 'elec');
  values = 1 + 0.1*(1:numel(names));
  log = static_log(T, driven_mux(T, pulses{1}, 'elec', values));
  vector = last(log.Mux.p.V);
  labels = cell(1, numel(vector));
  for k = 1:numel(vector), labels{k} = names{abs(values - vector(k)) < 1e-9}; end
  current = 0;
  for k = 1:numel(names), current = max(current, max(abs(log.(['Z_' names{k}]).i.series.values))); end
  fprintf('%s-Pulse, G 열림: 벡터 = [%s], 포트 전류 최대 %g A\n', pulses{1}, strjoin(labels, ' '), current);
end
end

% 이름, 펄스 수, 블록, 매개변수, 전원 회로의 모양
function table = converter_table()
bidirectional = 'ee.semiconductors.converters.dcdc_converters.bidirectional.';
two = 'ee.semiconductors.converters.choppers.two_quadrant.';
expanded = {'port_option', 'ee.enum.threePhasePort.expanded'};
table = {
  'two_quadrant_12', 'Two', 'Two-Quadrant Chopper', {'SourceFile', [two 'quadrant12']}, 'dc'
  'two_quadrant_14', 'Two', 'Two-Quadrant Chopper', {'SourceFile', [two 'quadrant14']}, 'dc'
  'bidirectional_nonisolated', 'Two', 'Bidirectional DC-DC~Converter', {'SourceFile', [bidirectional 'nonisolated']}, 'dc'
  'four_quadrant', 'Four', 'Four-Quadrant~Chopper', {}, 'dc'
  'bidirectional_isolated', 'Six', 'Bidirectional DC-DC~Converter', {'SourceFile', [bidirectional 'isolated']}, 'dc2'
  'converter_three_phase', 'Six', 'Converter~(Three-Phase)', expanded, 'abc'
  'bidirectional_dab', 'Eight', 'Bidirectional DC-DC~Converter', {'SourceFile', [bidirectional 'dab']}, 'dc2'
  'three_level', 'Twelve', 'Three-Level~Converter~(Three-Phase)', expanded, 'abc0'};
end

% dc: 1+ = 100 V, 1− = 0 V, 2+와 2− 사이 10 Ω, 2−와 접지 사이 10 kΩ. dc2: 2쪽에 30 V (2+ = 35 V, 2− = 5 V)를 준다.
% abc: + = 60 V, − = −40 V, 상 부하 10, 20, 30 Ω. abc0: 가운데 5 V가 더 있다.
function blocks = power_circuit(T, row)
three = {T.dc_voltage('Vp', 'p', 60); T.dc_voltage('Vm', 'm', -40); T.resistor('Ra', 'a', 'ground', 10)
         T.resistor('Rb', 'b', 'ground', 20); T.resistor('Rc', 'c', 'ground', 30)};
direct = {'L1', 'G', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', 'n2'};
switch row{5}
  case 'dc',   ports = direct; blocks = {T.dc_voltage('V1', 'p1', 100); T.resistor('R1', 'p2', 'n2', 10); T.resistor('R2', 'n2', 'ground', 1e4)};
  case 'dc2',  ports = direct; blocks = {T.dc_voltage('V1', 'p1', 100); T.dc_voltage('V2p', 'p2', 35); T.dc_voltage('V2n', 'n2', 5)};
  case 'abc',  ports = {'L1', 'G', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'm'}; blocks = three;
  case 'abc0', ports = {'L1', 'G', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'z', 'R3', 'm'}; blocks = [three; {T.dc_voltage('Vz', 'z', 5)}];
end
blocks = [{{'Converter', library(row{3}), row{4}, ports}}; blocks];
end

% 게이트 G와 양 끝 A, K가 있는 부품이 스위치다. 번호 순서로 돌려준다.
function names = switches(converter)
names = fieldnames(converter);
keep = ~cellfun(@isempty, regexp(names, '^[SQ]\d+$', 'once'));
names = names(keep);
[~, order] = sort(cellfun(@(name) str2double(name(2:end)), names));
names = names(order)';
end

function converter_maps(T, output_folder)
table = converter_table();
for r = 1:size(table, 1)
  row = table(r, :);
  power = power_circuit(T, row);
  for mode = {'ps', 'elec'}
    inputs = port_names(row{2}, mode{1});
    values = 1 + 0.1*(1:numel(inputs));
    log = static_log(T, [driven_mux(T, row{2}, mode{1}, values); power]);
    fprintf('%s, %s\n', row{1}, mode{1});
    for name = switches(log.Converter)
      device = log.Converter.(name{1});
      gate = last(device.G);
      fprintf('  %s: 입력 %s, 양 끝 %.4f → %.4f V\n', name{1}, inputs{abs(values - gate) < 1e-6}, last(device.A.v), last(device.K.v));
    end
    if strcmp(mode{1}, 'elec')
      references = inputs(cellfun(@(name) name(1) ~= 'G', inputs));
      for name = references, fprintf('  기준 포트 %s: %.3g V, 들어가는 전류 %.4g A\n', name{1}, last(log.(['Z_' name{1}]).n.v), last(log.(['Z_' name{1}]).i)); end
      gates = inputs(cellfun(@(name) name(1) == 'G', inputs));
      fprintf('  게이트 포트 전류 최대 %g A\n', max(cellfun(@(name) abs(last(log.(['Z_' name]).i)), gates)));
    end
  end
  % 하나씩 켠다 (PS 모드).
  inputs = port_names(row{2}, 'ps');
  count = numel(inputs);
  data = zeros(count, count + 1);
  for k = 1:count
    values = zeros(1, count);
    values(k) = 10;
    log = static_log(T, [driven_mux(T, row{2}, 'ps', values); power]);
    names = switches(log.Converter);
    data(k, :) = [k, cellfun(@(name) last(log.Converter.(name).ideal_switch.i), names)];
  end
  write_csv(output_folder, ['static_' row{1}], [{'input_on'}, strcat('i_', names, '_A')], data);
end
end

function write_csv(output_folder, name, columns, data)
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312o_' name '.csv']), 'w');
fprintf(file, '%s\n', strjoin(columns, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', name, size(data, 1), size(data, 2));
end

% 기준 포트를 전원 회로에 잇는다. 게이트 전원은 기준 절점 위의 10 V다 (GaH, GbL, GcL을 켬).
function wired_case(T)
names = port_names('Six', 'elec');
power = power_circuit(T, {'', 'Six', 'Converter~(Three-Phase)', {'port_option', 'ee.enum.threePhasePort.expanded'}, 'abc'});
ports = {'R1', 'G'};
blocks = {};
node = struct('a', 'a', 'b', 'b', 'c', 'c', 'L', 'm', 'GaH', 'a', 'GbH', 'b', 'GcH', 'c', 'GaL', 'm', 'GbL', 'm', 'GcL', 'm');
on = {'GaH', 'GbL', 'GcL'};
for k = 1:numel(names)
  name = names{k};
  ports = [ports, {sprintf('L%d', k), ['in_' name]}]; %#ok<AGROW>
  if name(1) == 'G'
    blocks{end+1, 1} = {['P_' name], 'fl_lib/Electrical/Electrical Sources/DC Voltage Source', {'v0', num2str(10*any(strcmp(on, name)))}, ...
        {'L1', ['in_' name], 'R1', node.(name)}}; %#ok<AGROW>
  else
    blocks{end+1, 1} = T.resistor(['W_' name], node.(name), ['in_' name], 1e-3); %#ok<AGROW>
  end
end
mux = {'Mux', library('Six-Pulse Gate~Multiplexer'), {'port_option', 'ee.enum.controlport.elec'}, ports};
log = static_log(T, [{mux}; blocks; power]);
fprintf('기준 포트를 전원 회로에 이음 (1 mΩ)\n');
for name = {'a', 'b', 'c', 'L'}, fprintf('  %s로 들어가는 전류 %.5g A\n', name{1}, last(log.(['W_' name{1}]).i)); end
for name = switches(log.Converter), fprintf('  %s: 게이트 값 %.4g V, 전류 %.4g A\n', name{1}, last(log.Converter.(name{1}).G), last(log.Converter.(name{1}).ideal_switch.i)); end
end

% 50 Hz 180° 도통. a, b, c의 위 소자는 0, 1/3, 2/3 주기에 켜지고 반 주기 동안 켜져 있다. 아래 소자는 반대다.
% 주기를 0.1 ms 늦춰 t = 0에 바뀌지 않게 한다. 켜짐 10 V, 꺼짐 0 V.
function data = six_pulse_record(T, mode, output_folder)
period_s = 20e-3;
gates = {'GaH', 'GaL', 'GbH', 'GbL', 'GcH', 'GcL'};
delay_s = 1e-4 + period_s*[0 1/2 1/3 5/6 2/3 1/6];
power = power_circuit(T, {'', 'Six', 'Converter~(Three-Phase)', {'port_option', 'ee.enum.threePhasePort.expanded'}, 'abc'});
electrical = strcmp(mode, 'electrical');
option = 'ps';
if electrical, option = 'elec'; end
names = port_names('Six', option);
ports = {'R1', 'G'};
for k = 1:numel(names), ports = [ports, {sprintf('L%d', k), ['in_' names{k}]}]; end %#ok<AGROW>
blocks = {{'Mux', library('Six-Pulse Gate~Multiplexer'), {'port_option', ['ee.enum.controlport.' option]}, ports}};
references = struct('GaH', 'a', 'GbH', 'b', 'GcH', 'c', 'GaL', 'L', 'GbL', 'L', 'GcL', 'L');
for k = 1:6
  signal = ['in_' gates{k}];
  if electrical, signal = ['signal_' gates{k}]; end
  blocks = [blocks; pulse_blocks(gates{k}, signal, delay_s(k), period_s)]; %#ok<AGROW>
  if electrical
    % 제어 전압원 (+ → 100 Ω → 게이트 포트, − → 기준 포트). 전원 회로와는 잇지 않는다.
    blocks = [blocks; {{['E_' gates{k}], 'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', {}, ...
        {'L1', ['src_' gates{k}], 'R1', signal, 'R2', ['in_' references.(gates{k})]}}
        T.resistor(['Rg_' gates{k}], ['src_' gates{k}], ['in_' gates{k}], 100)}]; %#ok<AGROW>
  end
end
model = T.model('k312o_', mode, @(name) struct('blocks', {[blocks; power]}, 'stop_s', 20e-3, 'steps', 2000), 1);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogToSDI', 'off', 'SimscapeLogLimitData', 'off', ...
    'RelTol', '1e-9', 'AbsTol', '1e-11');
result = sim(model, 'TimeOut', 300);
log = result.nuri_log;
time_s = log.Ra.v.series.time;
data = [time_s, log.Ra.v.series.values, log.Rb.v.series.values, log.Rc.v.series.values, -log.Vp.i.series.values];
columns = {'t_s', 'v_a_V', 'v_b_V', 'v_c_V', 'i_plus_A'};
for name = switches(log.Converter)
  data = [data, log.Converter.(name{1}).G.series.values]; %#ok<AGROW>
  columns = [columns, {['gate_' name{1} '_V']}]; %#ok<AGROW>
end
times = (0:2000)'*1e-5;
rows = arrayfun(@(t) find(abs(time_s - t) < 1e-10, 1, 'last'), times);
write_csv(output_folder, ['six_pulse_' mode], columns, data(rows, :));
data = data(rows, :);
end

% 0/10 V 구형파. 시작 시각 delay부터 반 주기 동안 10 V, 주기 20 ms.
function blocks = pulse_blocks(name, signal, delay_s, period_s)
start = mod(delay_s, period_s);
finish = start + period_s/2;
step = 'fl_lib/Physical Signals/Sources/PS Step';
add = 'fl_lib/Physical Signals/Functions/PS Add';
initial = 0;
first = {start, 10};
second = {finish, -10};
if finish > period_s, initial = 10; first = {finish - period_s, -10}; second = {start, 10}; end
blocks = {{['U_' name], step, {'step_time', num2str(first{1}, 17), 'initial_value', num2str(initial), 'final_value', num2str(initial + first{2})}, {'R1', ['u_' name]}}
          {['W_' name], step, {'step_time', num2str(second{1}, 17), 'initial_value', '0', 'final_value', num2str(second{2})}, {'R1', ['w_' name]}}
          {['Sum_' name], add, {}, {'L1', ['u_' name], 'L2', ['w_' name], 'R1', signal}}};
end
