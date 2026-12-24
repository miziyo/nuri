function records = lib_electrical_312n_probe(output_folder, selected, tolerance_factor)
% 작업 312n: Frequency-Dependent Overhead Line (Three-Phase)을 Simscape Electrical (R2026a)로 잰다.
%   lib_electrical_312n_probe()                        -> 모든 사례를 benchmarks/data/에 쓴다
%   lib_electrical_312n_probe(output_folder, selected) -> 고른 사례만 쓴다 (이름의 cell)
%   tolerance_factor는 허용 오차에 곱하는 수다 (기록 변화를 잴 때 10을 준다).
% 파일 이름: simscape_lib_electrical_312n_<사례>.csv. 첫 열은 t_s이고, 나머지 열의 이름은 첫 줄에 있다.
% 풀이기: ode15s, RelTol 1e-9, AbsTol 1e-11. Simscape 국소 풀이기는 쓰지 않는다. 모델은 simscape_record_tools.m으로 만든다.
% 블록: 확장 3상 포트, 접지 단자 숨김, 기본값. 포트 순서: L = [a1, b1, c1], R = [a2, b2, c2].
% 결과 설명: docs/problems/312n-pc-probe.md
%
% 사례 (전류의 양수는 모두 선로로 들어가는 방향)
%   step_<a|b|c>:      150 km (기본). 끝 1의 그 상에만 0.1 ms부터 0.1 ms 동안 직선으로 1 V까지. 나머지 다섯 단자는 접지. 10 ms.
%   step_<a|b|c>_half: 75 km. 나머지는 같다.
%   load:              3상 원천 (선간 230 kV 실효값, 60 Hz, 상마다 1 Ω + 10 mH) → 끝 1. 끝 2 상마다 300 Ω (Y, 중성점 접지). 0.05 s (0.1 s는 8분 넘게 걸린다).
%                      원천 = min(t/5 ms, 1) · 진폭 · sin(2π60t − 120°(k − 1)).
if nargin < 1 || isempty(output_folder), output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data'); end
if nargin < 2, selected = {}; end
if nargin < 3, tolerance_factor = 1; end
warning('off', 'all');
T = simscape_record_tools();
cases = {};
for phase = 'abc'
  cases = [cases, {step_case(T, ['step_' phase], phase, 150), step_case(T, ['step_' phase '_half'], phase, 75)}]; %#ok<AGROW>
end
cases{end+1} = load_case(T);
records = struct();
for k = 1:numel(cases)
  spec = cases{k};
  if ~isempty(selected) && ~any(strcmp(selected, spec.name)), continue; end
  records.(spec.name) = record(T, spec, output_folder, tolerance_factor);
end
end

function names = terminals(), names = {'a1', 'b1', 'c1', 'a2', 'b2', 'c2'}; end

% 선로와 단자마다 전류계 (출력 y1~y6)와 전압계 (y7~y12).
function blocks = line_blocks(T, length_km, outside)
names = terminals();
ports = {'L1', 'in_a1', 'L2', 'in_b1', 'L3', 'in_c1', 'R1', 'in_a2', 'R2', 'in_b2', 'R3', 'in_c2'};
blocks = {{'Line', 'ee_lib/Passive/Lines/Frequency-Dependent~Overhead Line~(Three-Phase)', ...
           {'SourceFile', 'ee.passive.lines.overhead_line_fd.Xabc', 'len', num2str(length_km*1e3)}, ports}};
for k = 1:6
  blocks = [blocks; {T.current_sensor(['I_' names{k}], outside{k}, ['in_' names{k}], sprintf('y%d', k))
                     T.voltage_sensor(['V_' names{k}], ['in_' names{k}], sprintf('y%d', 6 + k))}]; %#ok<AGROW>
end
end

function columns = column_names()
columns = [strcat('i_', terminals(), '_A'), strcat('v_', terminals(), '_V')];
end

function spec = step_case(T, name, phase, length_km)
outside = repmat({'ground'}, 1, 6);
outside{phase - 'a' + 1} = 'driven';
controlled = 'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source';
ramp = 'fl_lib/Physical Signals/Sources/PS Ramp';
source = {{'Rise', ramp, {'slope', '1e4', 'start_time', '1e-4'}, {'R1', 'up'}}
          {'Hold', ramp, {'slope', '-1e4', 'start_time', '2e-4'}, {'R1', 'down'}}
          {'Source1', controlled, {}, {'L1', 'driven', 'R1', 'up', 'R2', 'middle'}}
          {'Source2', controlled, {}, {'L1', 'middle', 'R1', 'down', 'R2', 'ground'}}};
spec = struct('name', name, 'blocks', {[line_blocks(T, length_km, outside); source]}, 'stop_s', 10e-3, 'steps', 5000);
end

function spec = load_case(T)
blocks = {{'Ramp', 'fl_lib/Physical Signals/Sources/PS Ramp', {'slope', '200'}, {'R1', 'ramp'}}
          {'Limit', 'fl_lib/Physical Signals/Nonlinear Operators/PS Saturation', {'upper_limit', '1', 'lower_limit', '0'}, {'L1', 'ramp', 'R1', 'envelope'}}};
for k = 1:3
  phase = char('a' + k - 1);
  blocks = [blocks; {T.sine_signal(['Sine' phase], ['sine' phase], 230e3*sqrt(2/3), 0, 60, -2*pi/3*(k - 1))
      {['Product' phase], 'fl_lib/Physical Signals/Functions/PS Product', {}, {'L1', ['sine' phase], 'L2', 'envelope', 'R1', ['u' phase]}}
      T.voltage_source(['E' phase], ['u' phase], ['e' phase])
      T.resistor(['R' phase], ['e' phase], ['m' phase], 1); T.inductor(['L' phase], ['m' phase], [phase '1'], 10e-3, 0)
      T.resistor(['Load' phase], [phase '2'], 'ground', 300)}]; %#ok<AGROW>
end
spec = struct('name', 'load', 'blocks', {[line_blocks(T, 150, terminals()); blocks]}, 'stop_s', 0.05, 'steps', 2500);
end

function data = record(T, spec, output_folder, factor)
model = T.model('k312n_', spec.name, @(name) spec, factor);
cleanup = onCleanup(@() close_system(model, 0));
% 선로가 지연 연산을 쓰면 지연 기록의 메모리 한도 [kB]가 필요하다.
set_param([model '/Solver'], 'DelaysMemoryBudget', '1000000');
set_param(model, 'RelTol', num2str(1e-9*factor, 17), 'AbsTol', num2str(1e-11*factor, 17));
result = sim(model, 'TimeOut', 1500);
if numel(result.tout) ~= spec.steps + 1, error('%s: 제한 시간 안에 끝나지 않았다 (%d점).', spec.name, numel(result.tout)); end
data = [result.tout(:), result.yout];
file = fopen(fullfile(output_folder, ['simscape_lib_electrical_312n_' spec.name '.csv']), 'w');
fprintf(file, 't_s,%s\n', strjoin(column_names(), ','));
fprintf(file, [strjoin(repmat({'%.12g'}, 1, size(data, 2)), ',') '\n'], data');
fclose(file);
fprintf('%s: %d점, %d열\n', spec.name, size(data, 1), size(data, 2));
end
