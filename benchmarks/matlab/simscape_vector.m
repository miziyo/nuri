function model = simscape_vector(output_folder, build_name)
% 작업 028: Simscape Foundation 물리 신호의 벡터 블록과 다입출력 State-Space 시험 모델 V1을 풀어 CSV로 쓴다.
% 사용: simscape_vector()              -> benchmarks/data/simscape_vector_V1.csv
%       simscape_vector(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_vector([], 'V1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/028-vector/vector_prototype.jl의 build_v1과 같은 블록, 같은 매개변수):
%   V1 (2 s): a = sin(2 pi t) + 0.5, b = 0.7 sin(2 pi 1.7 t + 0.3), c = 0.4 sin(2 pi 0.6 t + 1) - 0.2,
%      w = [1 -2 0.5] (상수 3개를 가로 연결), v = Concatenate(a, Concatenate(b, c)) (가로, 1x3: Three-Element Demux는
%      행 벡터를 받는다), M = Concatenate(Selector(v, [3 1]), [b c]) (세로, 2x2 = [c a; b c]), State-Space 입력 [a; b] (세로).
%      출력 14개: Three-Element Demux(v) 3, Selector(v; [3 1]) 2, Vector Norm(v), Dot Product(v, w),
%      Sum of Elements(v), Sum of Elements(M) 2 (열 합), Sum of Elements(M; 모두),
%      State-Space (A [0 1; -4 -0.8], B [0 0; 1 0.5], C [1 0; 0 1; 1 1], D [0 0; 0 0; 0.2 0], x0 [0.1; -0.2])([a; b]) 3.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
model = build_case('V1');
set_param(model, 'StopTime', '2', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 2, 101)');
out = sim(model);
data = [out.tout(:), out.yout];
file_id = fopen(fullfile(output_folder, 'simscape_vector_V1.csv'), 'w');
fprintf(file_id, '%s\n', 't_s,d1,d2,d3,sel1,sel2,norm,dot,sum,colsum1,colsum2,allsum,ss1,ss2,ss3');
fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
fclose(file_id);
close_system(model, 0);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function add_ps(model, library_path, name, varargin)
add_block(['fl_lib/Physical Signals/' library_path], [model '/' name], varargin{:});
end

function link(model, from_port, to_port)
add_line(model, from_port, to_port, 'autorouting', 'on');
end

function wire(model, from, to, port)
link(model, ports(model, from).RConn(1), ports(model, to).LConn(port));
end

function add_outputs(model, source_ports)
for k = 1:numel(source_ports)
    converter = ['out' num2str(k) '_ps'];
    add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
    add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
    % 행 벡터 출력(1x2)은 배열 형식으로 저장할 수 없어서 1차원 배열로 바꾼다.
    flat = ['out' num2str(k) '_flat'];
    add_block('simulink/Math Operations/Reshape', [model '/' flat], 'OutputDimensionality', '1-D array');
    link(model, source_ports{k}, ports(model, converter).LConn(1));
    link(model, ports(model, converter).Outport(1), ports(model, flat).Inport(1));
    link(model, ports(model, flat).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
end

function model = build_case(name)
if ~strcmp(name, 'V1')
    error('unknown vector case %s', name);
end
model = 'vector_V1';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('simulink');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_ps(model, 'Sources/PS Sine Wave', 'a', 'amplitude', '1', 'bias', '0.5', 'frequency_SI', '1');
add_ps(model, 'Sources/PS Sine Wave', 'b', 'amplitude', '0.7', 'frequency_SI', '1.7', 'phase', '0.3');
add_ps(model, 'Sources/PS Sine Wave', 'c', 'amplitude', '0.4', 'bias', '-0.2', 'frequency_SI', '0.6', 'phase', '1');
add_ps(model, 'Sources/PS Constant', 'w1', 'constant', '1');
add_ps(model, 'Sources/PS Constant', 'w2', 'constant', '-2');
add_ps(model, 'Sources/PS Constant', 'w3', 'constant', '0.5');
add_ps(model, 'Functions/PS Concatenate', 'bc', 'catColumns', 'true');
add_ps(model, 'Functions/PS Concatenate', 'v', 'catColumns', 'true');
add_ps(model, 'Functions/PS Concatenate', 'w23', 'catColumns', 'true');
add_ps(model, 'Functions/PS Concatenate', 'w', 'catColumns', 'true');
add_ps(model, 'Nonlinear Operators/PS Three-Element Demux', 'demux');
add_ps(model, 'Nonlinear Operators/PS Selector', 'sel', 'ix', '[3 1]');
add_ps(model, 'Nonlinear Operators/PS Vector Norm', 'norm');
add_ps(model, 'Functions/PS Dot Product', 'dot');
add_ps(model, 'Functions/PS Sum of Elements', 'sum');
add_ps(model, 'Functions/PS Concatenate', 'M');
add_ps(model, 'Functions/PS Sum of Elements', 'colsum');
add_ps(model, 'Functions/PS Sum of Elements', 'allsum', 'sumAll', 'true');
add_ps(model, 'Functions/PS Concatenate', 'ab');
add_ps(model, 'Linear Operators/PS State-Space', 'ss', 'A', '[0 1; -4 -0.8]', 'B', '[0 0; 1 0.5]', ...
    'C', '[1 0; 0 1; 1 1]', 'D', '[0 0; 0 0; 0.2 0]', 'E', 'eye(2)', 'x0', '[0.1; -0.2]');
wires = {'b', 'bc', 1; 'c', 'bc', 2; 'a', 'v', 1; 'bc', 'v', 2; 'w2', 'w23', 1; 'w3', 'w23', 2; ...
    'w1', 'w', 1; 'w23', 'w', 2; 'v', 'demux', 1; 'v', 'sel', 1; 'v', 'norm', 1; 'v', 'dot', 1; 'w', 'dot', 2; ...
    'v', 'sum', 1; 'sel', 'M', 1; 'bc', 'M', 2; 'M', 'colsum', 1; 'M', 'allsum', 1; 'a', 'ab', 1; 'b', 'ab', 2; ...
    'ab', 'ss', 1};
for k = 1:size(wires, 1)
    wire(model, wires{k, 1}, wires{k, 2}, wires{k, 3});
end
link(model, ports(model, 'Solver').RConn(1), ports(model, 'a').RConn(1));
dm = ports(model, 'demux');
add_outputs(model, {dm.RConn(1), dm.RConn(2), dm.RConn(3), ports(model, 'sel').RConn(1), ports(model, 'norm').RConn(1), ...
    ports(model, 'dot').RConn(1), ports(model, 'sum').RConn(1), ports(model, 'colsum').RConn(1), ...
    ports(model, 'allsum').RConn(1), ports(model, 'ss').RConn(1)});
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
    'ExplicitSolverDiagnosticOptions', 'none', 'MaxConsecutiveMinStep', '100000');
end
