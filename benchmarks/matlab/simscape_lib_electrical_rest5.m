function result = simscape_lib_electrical_rest5(output_folder, selected, tolerance_factor)
% 작업 178 (정확도 감사 8차): 3상 가지의 병렬 구조와 스테핑 전동기의 철손을 Simscape Electrical로 푼다.
% 사용법, 파일 이름, 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
% 비교는 benchmarks/compare/simscape_electrical_rest5.jl이 한다.
%
% three_phase_parallel: 306b T2와 같은 원천 (선간 400 V, 50 Hz, 5차 0.1, 7차 0.05, 직렬 RL 0.5 Ohm, 2 mH) → 전류계 → 가지. 0.05 s.
%   병렬 RC는 20 Ohm과 100 uF, 병렬 LC는 50 mH와 100 uF이고 기생 직렬 저항은 0.1 Ohm이다. 출력은 상 전류다.
%   W1, W2: Wye-Connected Load (병렬 RC, 병렬 LC), 중성점 접지. R1, R2: RLC (Three-Phase) → Grounded Neutral. D2: Delta-Connected Load (병렬 LC).
% stepper_core_loss: 310d와 같은 구동 (3 V 사인, 부하 감쇠 1e-3)에서 자화 저항 Rm 20 Ohm, 10 Hz. 0.5 s. 출력 [i_A, i_B, w].
%   B1: Stepper Motor. U1: Unipolar Stepper Motor (중간 탭 접지, 출력 전류는 A+, B+).
%
% 포트: Stepper Motor L = [A+, A-, B+, B-], R = [R, C]. Unipolar L = [A+, A0, A-, B+, B0, B-], R = [R, C].

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'three_phase_parallel_W1', 'three_phase_parallel_W2', 'three_phase_parallel_R1', 'three_phase_parallel_R2', ...
    'three_phase_parallel_D2', 'stepper_core_loss_B1', 'stepper_core_loss_U1'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(key) build_case(T, key);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, key)
name = key(find(key == '_', 1, 'last') + 1:end);
if startsWith(key, 'three')
    case_data = struct('blocks', {parallel_blocks(T, name)}, 'stop_s', 0.05, 'steps', 500);
else
    case_data = struct('blocks', {stepper_blocks(T, name)}, 'stop_s', 0.5, 'steps', 500);
end
end

function blocks = parallel_blocks(T, name)
C = 'ee_lib/Connectors &~References/';
P = 'ee_lib/Passive/RLC Assemblies/';
source = {'vline_rms', '400', 'freq', '50', 'impedance_option', '4', 'R', '0.5', 'L', '2e-3', 'harmonic_option', '1', ...
    'harmonic_orders', '[5, 7]', 'harmonic_ratios', '[0.1, 0.05]'};
branch = {'component_structure', 'ee.enum.rlc.structure.ParallelRC', 'R', '20', 'C', '1e-4', 'R_parasitic', '0.1'};
if name(2) == '2'
    branch = {'component_structure', 'ee.enum.rlc.structure.ParallelLC', 'L', '0.05', 'C', '1e-4', 'R_parasitic', '0.1'};
end
direct = {'parameterization', 'ee.enum.rlc.parameterization.direct'};
blocks = {{'Source', 'ee_lib/Sources/Voltage~Source~(Three-Phase)', source, {'L1', 'ground', 'R1', 'abc'}}
    {'SplitFrom', [C 'Phase Splitter'], {}, {'L1', 'abc', 'R1', 'fa', 'R2', 'fb', 'R3', 'fc'}}
    {'SplitTo', [C 'Phase Splitter'], {}, {'L1', 'l', 'R1', 'ta', 'R2', 'tb', 'R3', 'tc'}}
    T.current_sensor('CurrentA', 'fa', 'ta', 'y1'); T.current_sensor('CurrentB', 'fb', 'tb', 'y2'); T.current_sensor('CurrentC', 'fc', 'tc', 'y3')};
switch name(1)
    case 'W'
        blocks{end + 1, 1} = {'Load', [P 'Wye-Connected Load'], [direct, branch], {'L1', 'l', 'R1', 'ground'}};
    case 'D'
        blocks = [blocks; {{'Load', [P 'Delta-Connected Load'], [direct, branch], {'L1', 'l'}}
            {'Reference', [C 'Delta Reference~(Three-Phase)'], {}, {'L1', 'l'}}}];
    case 'R'
        blocks = [blocks; {{'RLC', [P 'RLC (Three-Phase)'], branch, {'L1', 'l', 'R1', 'n'}}
            {'Neutral', [C 'Grounded Neutral~(Three-Phase)'], {}, {'L1', 'n'}}}];
end
end

function blocks = stepper_blocks(T, name)
M = 'fl_lib/Mechanical/';
blocks = {T.sine_signal('SignalA', 'ua', 3, 0, 10, pi / 2); T.sine_signal('SignalB', 'ub', 3, 0, 10, 0)
    T.voltage_source('SourceA', 'ua', 'sa'); T.voltage_source('SourceB', 'ub', 'sb')
    T.current_sensor('CurrentA', 'sa', 'a', 'y1'); T.current_sensor('CurrentB', 'sb', 'b', 'y2')
    {'Load', [M 'Rotational Elements/Rotational Damper'], {'D', '1e-3'}, {'L1', 'r', 'R1', 'rground'}}
    {'Speed', [M 'Mechanical Sensors/Ideal Rotational Motion Sensor'], {}, {'L1', 'r', 'R1', 'rground', 'R2', 'y3@rad/s'}}
    {'Reference', [M 'Rotational Elements/Mechanical Rotational Reference'], {}, {'L1', 'rground'}}};
library = 'ee_lib/Electromechanical/Reluctance & Stepper/';
if strcmp(name, 'B1')
    blocks{end + 1, 1} = {'Machine', [library 'Stepper Motor'], {'Rm', '20'}, ...
        {'L1', 'a', 'L2', 'ground', 'L3', 'b', 'L4', 'ground', 'R1', 'r', 'R2', 'rground'}};
else
    blocks = [blocks; {T.sine_signal('SignalAm', 'uam', -3, 0, 10, pi / 2); T.sine_signal('SignalBm', 'ubm', -3, 0, 10, 0)
        T.voltage_source('SourceAm', 'uam', 'am'); T.voltage_source('SourceBm', 'ubm', 'bm')
        {'Machine', [library 'Unipolar Stepper~Motor'], {'Rm', '20'}, {'L1', 'a', 'L2', 'ground', 'L3', 'am', 'L4', 'b', ...
        'L5', 'ground', 'L6', 'bm', 'R1', 'r', 'R2', 'rground'}}}];
end
end
