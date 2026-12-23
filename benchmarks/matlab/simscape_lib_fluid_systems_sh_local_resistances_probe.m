function simscape_lib_fluid_systems_sh_local_resistances_probe(output_folder)
% 작업 505h (lib_fluid_systems): Hydraulics (SH) Local Hydraulic Resistances 블록 6개의 압력 차-유량 곡선을 기록한다.
% 사용: simscape_lib_fluid_systems_sh_local_resistances_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_sh_*.csv (블록마다 파일 하나)
% 회로: 압력 원천 세 개가 절점 A, B, A1의 계기 압력을 강제한다. 같은 블록의 변형들을 A와 B 사이에 나란히 단다.
%   유체는 Custom Hydraulic Fluid 기본값이다 (밀도 850 kg/m^3, 동점성 계수 18e-6 m^2/s, 섞인 공기 0.005).
%   시각 t (정수 초)마다 압력 한 조를 준다. 상태가 없으므로 줄마다 정상 해다.
% 열: p_A_Pa, p_B_Pa (T-junction은 p_A1_Pa도), 변형마다 A에서 B로 흐르는 부피 유량 [m^3/s].
%   Pipe Bend는 변형마다 곧은 관과 굽힘 손실 사이의 압력도 쓴다. T-junction은 변형마다 q_AB, q_AA1, q_A1B를 쓴다.
% 표 방식 (손실 계수-Re 표)은 압력 차 하나에 해가 여러 개라서, 변형들을 직렬로 이어 유량을 강제하고 압력 차를 쓴다
%   (파일 이름 끝 _table, 열: q_m3_s와 변형마다 dp [Pa]).
% 압축성을 켠 Pipe Bend는 A에 시간에 따라 바뀌는 유량을 넣는다 (파일 이름 끝 _compressible, B는 계기 압력 0).
% 변형의 매개변수는 variants 함수에 있다. 열 이름의 번호가 그 순서다 (1부터).
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
warning('off', 'all');
steps = [logspace(-1, 7, 65)];
drop = [-fliplr(steps), 0, steps]';
two = [drop, 0 * drop, 0 * drop; drop + 2e6, 0 * drop + 2e6, 0 * drop];   % [p_A p_B p_A1]
base = 1e5 * [0 0 0; 1 0 0; 0 1 0; 0 0 1; 1 1 0; 1 0 1; 0 1 1; 3 1 2; 1 3 2; 2 1 3; 1 2 3; 3 2 1; 2 3 1];
three = [];
for scale = [1e-4 1e-3 1e-2 0.1 1 10]
    three = [three; scale * base]; %#ok<AGROW>
end
blocks = {'Elbow', 'elbow', two; 'Gradual Area Change', 'gradual_area_change', two; 'Local Resistance', 'local_resistance', two; ...
    'Pipe Bend', 'pipe_bend', two; 'Sudden Area Change', 'sudden_area_change', two; 'T-junction', 't_junction', three};
for n = 1:size(blocks, 1)
    [record, header] = run_block(blocks{n, 1}, variants(blocks{n, 2}), blocks{n, 3});
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_sh_' blocks{n, 2} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 변형 %d개\n', blocks{n, 1}, size(record, 1), numel(variants(blocks{n, 2})));
end
flow = logspace(-8, -2.3, 60);
flow = [-fliplr(flow), 0, flow]';
for n = [2 3 5]
    [record, header] = run_table(blocks{n, 1}, table_variants(3), flow);
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_sh_' blocks{n, 2} '_table.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s 표: %d줄\n', blocks{n, 1}, size(record, 1));
end
run_compressible_bend(fullfile(output_folder, 'simscape_lib_fluid_systems_sh_pipe_bend_compressible.csv'));
end

function list = variants(block)
% 변형마다 {매개변수 이름, 값, ...}. 길이 단위는 m, 각은 deg다.
re = {'lam_spec', '2'};
switch block
    case 'elbow'
        list = {{}, [re, {'Re_cr', '80'}], {'B_lam', '0.9'}};
        for diameter = [5 7.5 10 15 20 25 32 40 50 65 80 100]
            list{end + 1} = {'elbow_diam', num2str(diameter / 1000)}; %#ok<AGROW>
        end
        for angle = [5 15 30 45 60 75]
            list{end + 1} = {'elbow_angle', num2str(angle)}; %#ok<AGROW>
        end
        for angle = [5 15 22.5 30 37.5 45 60 75 90]
            list{end + 1} = {'elbow_type', '2', 'elbow_angle', num2str(angle)}; %#ok<AGROW>
        end
        list{end + 1} = {'elbow_type', '2', 'elbow_diam', '0.05'};
        list{end + 1} = {'elbow_type', '2', 'elbow_diam', '0.05', 'elbow_angle', '45'};
        for diameter = [6 9 12 18 22 28 36 45 55 60 70 75 90]
            list{end + 1} = {'elbow_diam', num2str(diameter / 1000)}; %#ok<AGROW>
        end
    case 'gradual_area_change'
        list = {{}, re, {'kp_c', '1.7'}, {'large_diam', '0.04'}, {'small_diam', '0.015', 'large_diam', '0.018'}};
        for angle = [5 10 20 44 45 46 60 90 120 150 179]
            list{end + 1} = {'angle', num2str(angle)}; %#ok<AGROW>
        end
        list{end + 1} = {'angle', '60', 'large_diam', '0.04', 'kp_c', '1.7'};
    case 'local_resistance'
        list = {{}, re, {'kp_d', '1.5', 'kp_r', '6'}, {'kp_d', '1.5', 'kp_r', '6', 'lam_spec', '2'}, ...
            {'area', '5e-4', 'kp_d', '0.3', 'B_lam', '0.9'}};
    case 'pipe_bend'
        list = {{}, {'pipe_diam', '0.02'}, {'pipe_diam', '0.05', 'bend_rad', '0.2'}, {'roughness', '2e-4'}, {'Re_cr', '700'}};
        for ratio = [1 1.5 2 3 5 6 8 10 12 14 16 20]
            list{end + 1} = {'bend_rad', num2str(ratio / 100)}; %#ok<AGROW>
        end
        for angle = [10 30 45 60 120 180]
            list{end + 1} = {'bend_angle', num2str(angle)}; %#ok<AGROW>
        end
        for diameter = [1 2 3 4 110 125 140 150 175 200 225 250 300 350 400 450 500 600 800]
            list{end + 1} = {'pipe_diam', num2str(diameter / 1000), 'bend_rad', num2str(4 * diameter / 1000)}; %#ok<AGROW>
        end
        for ratio = [1.2 1.75 2.5 3.5 7 9 11 13 15 18]
            list{end + 1} = {'bend_rad', num2str(ratio / 100)}; %#ok<AGROW>
        end
    case 'sudden_area_change'
        list = {{}, re, {'kp_c', '1.7'}, {'large_diam', '0.04'}, {'small_diam', '0.015', 'large_diam', '0.018'}};
    case 't_junction'
        kp = {'kp_ab', '1.1', 'kp_ba', '1.2', 'kp_aa1', '1.3', 'kp_a1a', '1.4', 'kp_a1b', '1.5', 'kp_ba1', '1.6'};
        list = {{}, kp, [kp, {'branch_diam', '0.006'}], [kp, {'branch_diam', '0.006'}, re], [kp, {'main_diam', '0.02'}]};
end
end

function list = table_variants(count)
% 표 방식 (mdl_type 2): 보간 (1, 2, 3)과 외삽 (1, 2)의 조합.
list = {};
for interpolation = 1:count
    for extrapolation = 1:2
        list{end + 1} = {'mdl_type', '2', 'interp_method', num2str(interpolation), ...
            'extrap_method', num2str(extrapolation)}; %#ok<AGROW>
    end
end
end

function [record, header] = run_block(block_name, list, pressures)
model = 'lib_fluid_systems_sh_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
add_block('fl_lib/Hydraulic/Hydraulic Elements/Hydraulic Reference', at('ground'));
ground = ports('ground');
ground = ground.LConn(1);
add_block(library_block('fl_lib', 'Custom Hydraulic Fluid'), at('fluid'));
fluid = ports('fluid');
add_line(model, fluid.RConn(1), ground);
add_block('nesl_utility/Solver Configuration', at('solver'));
solver = ports('solver');
add_line(model, solver.RConn(1), ground);
time = (0:size(pressures, 1) - 1)';
nodes = zeros(1, 3);
workspace = get_param(model, 'ModelWorkspace');
for k = 1:3
    signal = sprintf('p%d', k);
    assignin(workspace, signal, [time, pressures(:, k)]);
    add_block('simulink/Sources/From Workspace', at(signal), 'VariableName', signal, 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([signal '_ps']), 'Unit', 'Pa');
    add_block(library_block('fl_lib', 'Hydraulic Pressure Source'), at(['drive' num2str(k)]));
    w = ports(signal); c = ports([signal '_ps']); d = ports(['drive' num2str(k)]);
    add_line(model, w.Outport(1), c.Inport(1));
    add_line(model, c.RConn(1), d.RConn(1));    % 압력 원천 포트: LConn [P], RConn [S T]
    add_line(model, d.RConn(2), ground);
    nodes(k) = d.LConn(1);
end
junction = strcmp(block_name, 'T-junction');
for n = 1:numel(list)
    name = sprintf('v%d', n);
    add_block(library_block('sh_lib', block_name), at(name));
    for k = 1:2:numel(list{n})
        set_param(at(name), list{n}{k}, list{n}{k + 1});
    end
    p = ports(name);
    add_line(model, nodes(1), p.LConn(1));
    add_line(model, nodes(2), p.RConn(1));
    if junction
        add_line(model, nodes(3), p.LConn(2));   % T-junction 포트: LConn [A A1], RConn [B]
    end
end
set_param(model, 'StopTime', num2str(time(end)), 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-12', 'MaxStep', '1', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(time), 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
header = {'p_A_Pa', 'p_B_Pa'};
record = pressures(:, 1:2);
if junction
    header{end + 1} = 'p_A1_Pa';
    record = pressures;
end
for n = 1:numel(list)
    log = out.simlog.(sprintf('v%d', n));
    names = log.childIds;
    parts = names(startsWith(names, 'local_resistance'));
    if isempty(parts)
        record = [record, log.flow_rate.series.values('m^3/s')]; %#ok<AGROW>
        header{end + 1} = sprintf('q%d_m3_s', n); %#ok<AGROW>
        continue
    end
    if junction
        parts = {'local_resistance_AB', 'local_resistance_AA1', 'local_resistance_A1B'};
    end
    for k = 1:numel(parts)
        record = [record, log.(parts{k}).flow_rate.series.values('m^3/s')]; %#ok<AGROW>
        header{end + 1} = sprintf('q%d%s_m3_s', n, strrep(parts{k}, 'local_resistance', '')); %#ok<AGROW>
    end
    if strcmp(block_name, 'Pipe Bend')
        record = [record, log.local_resistance.A.p.series.values('Pa')]; %#ok<AGROW>
        header{end + 1} = sprintf('p_mid%d_Pa', n); %#ok<AGROW>
    end
end
end

function [record, header] = run_table(block_name, list, flow)
% 유량 원천 하나에 표 방식 변형들을 직렬로 잇는다. 줄마다 유량 [m^3/s]과 변형마다의 압력 차 p_A - p_B [Pa]를 돌려준다.
model = 'lib_fluid_systems_sh_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
add_block('fl_lib/Hydraulic/Hydraulic Elements/Hydraulic Reference', at('ground'));
add_block(library_block('fl_lib', 'Custom Hydraulic Fluid'), at('fluid'));
add_block('nesl_utility/Solver Configuration', at('solver'));
add_block(library_block('fl_lib', 'Hydraulic Flow Rate Source'), at('drive'));
add_block('simulink/Sources/From Workspace', at('q'), 'VariableName', 'q', 'SampleTime', '0', 'Interpolate', 'on', ...
    'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', at('q_ps'), 'Unit', 'm^3/s');
time = (0:numel(flow) - 1)';
assignin(get_param(model, 'ModelWorkspace'), 'q', [time, flow]);
ground = ports('ground'); ground = ground.LConn(1);
fluid = ports('fluid'); solver = ports('solver'); drive = ports('drive'); w = ports('q'); c = ports('q_ps');
add_line(model, fluid.RConn(1), ground);
add_line(model, solver.RConn(1), ground);
add_line(model, w.Outport(1), c.Inport(1));
add_line(model, c.RConn(1), drive.RConn(1));     % 유량 원천 포트: LConn [P], RConn [S T]. 블록에는 신호의 반대 부호가 흐른다
add_line(model, drive.LConn(1), ground);
node = drive.RConn(2);
for n = 1:numel(list)
    name = sprintf('v%d', n);
    add_block(library_block('sh_lib', block_name), at(name));
    for k = 1:2:numel(list{n})
        set_param(at(name), list{n}{k}, list{n}{k + 1});
    end
    p = ports(name);
    add_line(model, node, p.LConn(1));
    node = p.RConn(1);
end
add_line(model, node, ground);
set_param(model, 'StopTime', num2str(time(end)), 'Solver', 'ode15s', 'MaxStep', '1', 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', mat2str(time), 'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
header = {'q_m3_s'};
record = [];
for n = 1:numel(list)
    log = out.simlog.(sprintf('v%d', n));
    if ismember('local_resistance', log.childIds)
        log = log.local_resistance;
    end
    if n == 1
        record = log.flow_rate.series.values('m^3/s');
    end
    record = [record, log.pressure_drop.series.values('Pa')]; %#ok<AGROW>
    header{end + 1} = sprintf('dp%d_Pa', n); %#ok<AGROW>
end
end

function run_compressible_bend(path)
% 압축성을 켠 Pipe Bend (시작 압력 2e5 Pa). 0.01 s 동안 A로 들어가는 유량이 0, -1e-3, 5e-4, 0 m^3/s로 바뀐다 (신호의 반대 부호).
model = 'lib_fluid_systems_sh_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
add_block('fl_lib/Hydraulic/Hydraulic Elements/Hydraulic Reference', at('ground'));
add_block(library_block('fl_lib', 'Custom Hydraulic Fluid'), at('fluid'));
add_block('nesl_utility/Solver Configuration', at('solver'));
add_block(library_block('fl_lib', 'Hydraulic Flow Rate Source'), at('drive'));
add_block(library_block('sh_lib', 'Pipe Bend'), at('bend'));
set_param(at('bend'), 'compressibility', '1', 'p0', '2e5');
add_block('simulink/Sources/From Workspace', at('q'), 'VariableName', '[0 0; 1e-4 0; 2e-3 1e-3; 4e-3 1e-3; 8e-3 -5e-4; 1e-2 0]', ...
    'SampleTime', '0', 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', at('q_ps'), 'Unit', 'm^3/s');
ground = ports('ground'); ground = ground.LConn(1);
fluid = ports('fluid'); solver = ports('solver'); drive = ports('drive'); bend = ports('bend'); w = ports('q'); c = ports('q_ps');
add_line(model, fluid.RConn(1), ground);
add_line(model, solver.RConn(1), ground);
add_line(model, w.Outport(1), c.Inport(1));
add_line(model, c.RConn(1), drive.RConn(1));
add_line(model, drive.LConn(1), ground);
add_line(model, drive.RConn(2), bend.LConn(1));
add_line(model, bend.RConn(1), ground);
set_param(model, 'StopTime', '0.01', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-10', 'MaxStep', '2e-5', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', '(0:5e-5:1e-2)', 'ReturnWorkspaceOutputs', 'on', ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
log = out.simlog.bend;
pipe = log.hydraulic_pipe;
record = [log.A.p.series.time, log.local_resistance_A.flow_rate.series.values('m^3/s'), log.A.p.series.values('Pa'), ...
    pipe.A.p.series.values('Pa'), pipe.chamber.pressure.series.values('Pa'), pipe.B.p.series.values('Pa'), ...
    log.local_resistance_B.flow_rate.series.values('m^3/s'), pipe.chamber.bulk_inst.series.values('Pa')];
file_id = fopen(path, 'w');
fprintf(file_id, 't_s,q_A_m3_s,p_A_Pa,p_tube_A_Pa,p_chamber_Pa,p_tube_B_Pa,q_B_m3_s,bulk_modulus_Pa\n');
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
fclose(file_id);
fprintf('Pipe Bend 압축성: %d줄\n', size(record, 1));
end

function path = library_block(library, name)
% 블록 이름의 줄바꿈을 무시하고 라이브러리에서 경로를 찾는다.
load_system(library);
paths = find_system(library, 'LookUnderMasks', 'all', 'FollowLinks', 'off');
plain = strrep(paths, newline, ' ');
match = find(endsWith(plain, ['/' name]));
if isempty(match)
    error('%s에서 %s를 찾지 못했다.', library, name);
end
path = paths{match(1)};
end
