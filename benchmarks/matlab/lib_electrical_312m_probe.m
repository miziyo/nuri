function records = lib_electrical_312m_probe(output_folder, selected, tolerance_factor)
% 작업 312m: AC Cable (Three-Phase)을 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312m_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312m_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312m_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9, AbsTol 1e-11. Simscape 국소 풀이기는 쓰지 않는다. 모델은 simscape_record_tools.m으로 만든다.
% 블록: 확장 3상 포트, 기본값. 포트 순서: L = [sa1, a1, sb1, b1, sc1, c1, g1], R = [sa2, a2, sb2, b2, sc2, c2, g2].
% 결과 설명: docs/problems/312m-pc-probe.md
%
% 사례 (전류의 양수는 모두 케이블로 들어가는 방향)
%   step_<a|b|c|sa|sb|sc|g>: 끝 1의 그 단자에만 1 V. 1 ms부터 0.1 ms 동안 직선으로 올린다 (이상 계단이면 용량 전류가 무한대다).
%                          나머지 열세 단자는 접지. 50 ms.
%   step_a_distance, step_a_flat: step_a에서 매개변수를 distance, flat처럼 바꿈.
%   load:     3상 원천 (선간 11 kV 실효값, 60 Hz, 상마다 1 Ω + 10 mH) → a1, b1, c1. a2, b2, c2에 100 Ω (Y, 중성점 접지).
%             시스와 g1, g2는 접지. 0.1 s. 원천 = min(t/5 ms, 1) · 진폭 · sin(2π60t − 120°(k − 1)).
%             바로 켜면 블록이 b, c상 용량의 처음 전압을 0이 아닌 값으로 정한다. 그래서 0에서 올린다 (모든 처음 상태가 0).
%   flat:     load에서 선로 형성을 일렬 (formation = 2)로 바꿈.
%   distance: load에서 귀환 매개변수화를 거리와 저항 (prm = 2, 1 km, 0.1 Ω/km)으로 바꿈.
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
T = simscape_record_tools();
cases = {};
for phase = {'a', 'b', 'c', 'sa', 'sb', 'sc', 'g'}, cases{end+1} = step_case(T, ['step_' phase{1}], phase{1}, {}); end %#ok<AGROW>
cases = [cases, {step_case(T, 'step_a_distance', 'a', {'prm', '2'}), step_case(T, 'step_a_flat', 'a', {'formation', '2'})}];
cases = [cases, {load_case(T, 'load', {}), load_case(T, 'flat', {'formation', '2'}), load_case(T, 'distance', {'prm', '2'})}];
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
end

function names = terminals()
names = {'sa1', 'a1', 'sb1', 'b1', 'sc1', 'c1', 'g1', 'sa2', 'a2', 'sb2', 'b2', 'sc2', 'c2', 'g2'};
end

% 케이블과 단자마다 전류계 하나. outside(k)는 k번 단자의 바깥 절점이다. 전류계의 출력은 y1~y14다.
function blocks = cable_blocks(T, parameters, outside)
names = terminals();
ports = {};
blocks = {};
for k = 1:14
  side = 'L';
  if k > 7, side = 'R'; end
  ports = [ports, {sprintf('%s%d', side, mod(k - 1, 7) + 1), ['in_' names{k}]}]; %#ok<AGROW>
  blocks{end+1, 1} = T.current_sensor(['I_' names{k}], outside{k}, ['in_' names{k}], sprintf('y%d', k)); %#ok<AGROW>
end
% SourceFile은 확장 포트를 고른다. 다른 매개변수보다 먼저 정한다.
cable = {'Cable', 'ee_lib/Passive/Lines/AC Cable~(Three-Phase)', [{'SourceFile', 'ee.passive.lines.cable_ac.Xabc'}, parameters], ports};
blocks = [{cable}; blocks];
end

function spec = step_case(T, name, phase, parameters)
names = terminals();
outside = repmat({'ground'}, 1, 14);
outside{strcmp(names, [phase '1'])} = 'driven';
% 전압 = 1e4 (t − 1 ms) − 1e4 (t − 1.1 ms) (각각 그 시각부터). 두 전압원을 직렬로 잇는다.
controlled = 'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source';
ramp = 'fl_lib/Physical Signals/Sources/PS Ramp';
source = {{'Rise', ramp, {'slope', '1e4', 'start_time', '1e-3'}, {'R1', 'up'}}
          {'Hold', ramp, {'slope', '-1e4', 'start_time', '1.1e-3'}, {'R1', 'down'}}
          {'Source1', controlled, {}, {'L1', 'driven', 'R1', 'up', 'R2', 'middle'}}
          {'Source2', controlled, {}, {'L1', 'middle', 'R1', 'down', 'R2', 'ground'}}};
columns = [strcat('i_', names, '_A')];
spec = struct('name', name, 'blocks', {[cable_blocks(T, parameters, outside); source]}, 'stop_s', 50e-3, 'steps', 5000, 'columns', {columns});
end

function spec = load_case(T, name, parameters)
names = terminals();
outside = repmat({'ground'}, 1, 14);
blocks = {{'Ramp', 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', '200'}, {'R1', 'ramp'}}
          {'Limit', 'fl_lib/Physical Signals/Nonlinear Operators/PS Saturation', {'upper_limit', '1', 'lower_limit', '0'}, {'L1', 'ramp', 'R1', 'envelope'}}};
voltages = {};
for k = 1:3
  phase = char('a' + k - 1);
  outside{strcmp(names, [phase '1'])} = [phase '1'];
  outside{strcmp(names, [phase '2'])} = [phase '2'];
  blocks = [blocks; {T.sine_signal(['Sine' phase], ['sine' phase], 11e3*sqrt(2/3), 0, 60, -2*pi/3*(k - 1))
      {['Product' phase], 'fl_lib/Physical Signals/Functions/PS Product', {}, {'L1', ['sine' phase], 'L2', 'envelope', 'R1', ['u' phase]}}
      T.voltage_source(['V' phase], ['u' phase], ['e' phase])
      T.resistor(['R' phase], ['e' phase], ['m' phase], 1); T.inductor(['L' phase], ['m' phase], [phase '1'], 10e-3, 0)
      T.resistor(['Load' phase], [phase '2'], 'ground', 100)
      T.voltage_sensor(['U' phase '1'], [phase '1'], sprintf('y%d', 14 + k)); T.voltage_sensor(['U' phase '2'], [phase '2'], sprintf('y%d', 17 + k))}]; %#ok<AGROW>
end
for finish = '12', for phase = 'abc', voltages{end+1} = ['v_' phase finish '_V']; end, end %#ok<AGROW>
columns = [strcat('i_', names, '_A'), voltages];
spec = struct('name', name, 'blocks', {[cable_blocks(T, parameters, outside); blocks]}, 'stop_s', 0.1, 'steps', 5000, 'columns', {columns});
end

function data = record(T, spec, output_folder, factor)
model = T.model('k312m_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, 'RelTol', num2str(1e-9*factor, 17), 'AbsTol', num2str(1e-11*factor, 17));
result = sim(model, 'TimeOut', 300);
data = [result.tout(:), result.yout];
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312m_' spec.name '.csv']), 'w');
fprintf(file, 't_s,%s\n', strjoin(spec.columns, ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
