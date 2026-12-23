function probe_510_two_phase_turbomachines(steps, output_folder)
% 작업 510c: Compressor (2P), Turbine (2P), Positive-Displacement Compressor (2P) 블랙박스 탐침. 원본이 .sscp라서 밖에서 잰다.
% 사용: probe_510_two_phase_turbomachines()        -> 단계 1–4
%       probe_510_two_phase_turbomachines([1 4])   -> 고른 단계만
% 출력: benchmarks/data/probe_510_*.csv (열 이름에 단위), probe_510_dialogs.txt (대화 상자 매개변수 이름과 기본값, 포트 수).
% 물성: two_phase_basic_models('P1')의 Two-Phase Fluid Properties (2P) (Nuri 물 표).
% 회로 (centrifugal_pump_probe와 같은 꼴): 저장조 (p_A, T_A) -> 기계 A, 기계 B -> 질량 유량 원천 (2P) -> 저장조 (p_A).
%   축 R은 이상 각속도 원천이 강제하고 C는 바닥이다. ω와 ṁ을 1 s마다 계단으로 바꾸고 계단 가운데 (t = k + 0.5 s)를 읽는다.
%   CSV 열은 강제한 ω, ṁ과 기계의 simlog 변수 전부, 그리고 포트 A, B의 p, T, u (센서)다.
% 포트 (추정, 틀리면 dialogs 파일의 포트 수로 고친다): 기계 LConn [A B], RConn [R C] (TL 펌프와 같은 꼴).
%   질량 유량 원천 (2P): LConn [A 신호], RConn [B] (TL과 같다고 추정).
% 단계 1: 압축기 기본값 (해석 지도, 효율 상수 0.8). 입구 0.101325 MPa, 400 K 증기. N/N_D 0.6–1.1, ṁ/ṁ_D 0.3–1.2.
% 단계 2: 압축기 입구 0.2 MPa, 450 K (보정 유량·속도의 기준 상태 꼴을 가른다). 효율 해석 방식 (efficiency_spec 2)도 한 줄.
% 단계 3: 터빈 기본값. 입구 1 MPa, 500 K 증기. 속도와 유량 격자는 기본값 대화 상자에서 정한다 (설계점 비 0.5–1.1).
% 단계 4: 용적형 압축기 기본값. 입구 0.101325 MPa, 400 K. 속도 0.3–1.2 × 공칭, 유량은 출구 압력이 남도록 원천 대신
%   출구 저장조 압력을 바꾼다 (원천을 쓰지 않는다: ṁ은 블록이 정한다).

if nargin < 1 || isempty(steps)
    steps = 1:4;
end
if nargin < 2 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
dialogs = fopen(fullfile(output_folder, 'probe_510_dialogs.txt'), 'w');
for name = {'Compressor (2P)', 'Turbine (2P)', 'Positive-Displacement Compressor (2P)', 'Mass Flow Rate Source (2P)'}
    write_dialog(dialogs, name{1});
end
fclose(dialogs);
rpm = pi / 30;
if any(steps == 1)
    [w, m] = grid([0.6 0.8 0.9 1 1.1] * 25000 * rpm, [-0.05 0 0.02 0.3 0.6 0.9 1 1.1 1.2] * 0.2);
    run_case(output_folder, 'probe_510_compressor_default', 'Compressor (2P)', {}, 101325, 400, w, m, false);
end
if any(steps == 2)
    [w, m] = grid([0.8 1] * 25000 * rpm, [0.3 0.6 0.9 1 1.1] * 0.2 * 2);
    run_case(output_folder, 'probe_510_compressor_hot', 'Compressor (2P)', {}, 2e5, 450, w, m, false);
    run_case(output_folder, 'probe_510_compressor_efficiency', 'Compressor (2P)', {'efficiency_spec', '2'}, 101325, ...
        400, w / 2 * 1, m / 2, false);
end
if any(steps == 3)
    [w, m] = grid([0.5 0.8 1 1.1], [0.3 0.6 0.9 1 1.1]);
    % 터빈 설계점 (속도, 유량)은 dialogs 파일을 보고 고친다. 기본값을 모르므로 비 그대로 두고 run_case가 대화 상자 값을 곱한다.
    run_case(output_folder, 'probe_510_turbine_default', 'Turbine (2P)', {}, 1e6, 500, w, m, true);
end
if any(steps == 4)
    [w, p] = grid([0.3 0.6 1 1.2], [1.5 2 3 4] * 101325);
    run_case(output_folder, 'probe_510_pd_compressor_default', 'Positive-Displacement Compressor (2P)', {}, 101325, 400, ...
        w, p, false, true);
end
end

function [first, second] = grid(firsts, seconds)
[second_grid, first_grid] = ndgrid(seconds, firsts);
first = first_grid(:);
second = second_grid(:);
end

function path = library_block(block_name)
found = find_system('SimscapeFluids_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', block_name);
if isempty(found)
    found = find_system('fl_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', block_name);
end
if isempty(found)
    error('%s 블록이 없다.', block_name);
end
path = found{1};
end

function write_dialog(file_id, block_name)
model = 'probe_510_dialog';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
add_block(library_block(block_name), [model '/b']);
ports = get_param([model '/b'], 'PortHandles');
fprintf(file_id, '## %s (LConn %d, RConn %d)\n', block_name, numel(ports.LConn), numel(ports.RConn));
names = fieldnames(get_param([model '/b'], 'DialogParameters'));
for k = 1:numel(names)
    fprintf(file_id, '%s = %s\n', names{k}, get_param([model '/b'], names{k}));
end
close_system(model, 0);
end

function value = dialog_number(block, name)
value = str2double(get_param(block, name));
end

function run_case(output_folder, file_name, block_name, params, inlet_Pa, inlet_K, omega, second, scaled, pressure_sweep)
% second는 질량 유량 [kg/s] (pressure_sweep이면 출구 저장조 압력 [Pa])이다.
% scaled이면 omega와 second는 설계점 비이고 대화 상자의 설계 속도·유량을 곱한다.
if nargin < 10
    pressure_sweep = false;
end
model = 'probe_510_turbomachine';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
E = 'fl_lib/Two-Phase Fluid/Elements/';
N = 'fl_lib/Two-Phase Fluid/Sensors/';
add = @(path, name, varargin) add_block(path, [model '/' name], varargin{:});
ports = @(name) get_param([model '/' name], 'PortHandles');
link = @(from, to) add_line(model, from, to);
num = @(value) num2str(value, 17);
reservoir = @(p, T) {'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Specified', 'pressure_atmospheric', ...
    'false', 'reservoir_pressure', num(p), 'reservoir_pressure_unit', 'Pa', 'energy_spec', ...
    'foundation.enum.ReservoirEnergySpec2P.Temperature', 'reservoir_temperature', num(T), 'reservoir_temperature_unit', 'K'};
add(library_block(block_name), 'machine', params{:});
if scaled
    block = [model '/machine'];
    omega = omega * dialog_number(block, 'omega_design') * pi / 30;
    second = second * dialog_number(block, 'mdot_design');
end
properties = two_phase_basic_models('P1');
add('fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)', 'fluid', properties.blocks{1}.params{:});
inlet_params = reservoir(inlet_Pa, inlet_K);
add([E 'Reservoir (2P)'], 'inlet', inlet_params{:});
add('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', 'speed');
add('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', 'ground');
add('nesl_utility/Solver Configuration', 'solver');
add([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], 'sensor_a', 'temperature', 'true', 'internal_energy', 'true');
add([N 'Pressure, Temperature & Internal Energy Sensor (2P)'], 'sensor_b', 'temperature', 'true', 'internal_energy', 'true');
machine = ports('machine');
[port_a, port_b, port_r, port_c] = deal(machine.LConn(1), machine.LConn(2), machine.RConn(1), machine.RConn(2));
point_count = numel(omega);
add_step_input(model, 'w', 'rad/s', omega);
inlet = ports('inlet');
link(inlet.LConn(1), port_a);
if pressure_sweep
    add([E 'Reservoir (2P)'], 'outlet', 'pressure_spec', 'foundation.enum.ReservoirPressureSpec2P.Input', ...
        'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.Temperature', 'reservoir_temperature', num(inlet_K), ...
        'reservoir_temperature_unit', 'K');
    add_step_input(model, 'p', 'Pa', second);
    outlet = ports('outlet');
    pressure_input = ports('p_ps');
    link(port_b, outlet.LConn(1));
    link(pressure_input.RConn(1), outlet.RConn(1));
else
    add([E 'Reservoir (2P)'], 'outlet', inlet_params{:});
    add(library_block('Mass Flow Rate Source (2P)'), 'flow');
    add_step_input(model, 'm', 'kg/s', second);
    flow = ports('flow');
    outlet = ports('outlet');
    flow_input = ports('m_ps');
    link(port_b, flow.LConn(1));
    link(flow.RConn(1), outlet.LConn(1));
    link(flow_input.RConn(1), flow.LConn(2));
end
speed = ports('speed');
ground = ports('ground');
solver = ports('solver');
fluid = ports('fluid');
speed_input = ports('w_ps');
sensor_a = ports('sensor_a');
sensor_b = ports('sensor_b');
link(speed_input.RConn(1), speed.RConn(1));
link(speed.LConn(1), port_r);
link(speed.RConn(2), ground.LConn(1));
link(port_c, ground.LConn(1));
link(solver.RConn(1), port_a);
link(fluid.RConn(1), port_a);
link(sensor_a.LConn(1), port_a);
link(sensor_b.LConn(1), port_b);
names = {'omega_set_rad_s', 'second_set'};
for k = 1:3
    add_block('simulink/Sinks/To Workspace', sprintf('%s/a%d', model, k), 'VariableName', sprintf('a%d', k), ...
        'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', sprintf('%s/b%d', model, k), 'VariableName', sprintf('b%d', k), ...
        'SaveFormat', 'Timeseries');
end
units = {'Pa', 'K', 'J/kg'};
quantities = {'p', 'T', 'u'};
for k = 1:3
    for side = 'ab'
        converter = sprintf('%s/%s%d_ps', model, side, k);
        add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', units{k});
        c = get_param(converter, 'PortHandles');
        sink = get_param(sprintf('%s/%s%d', model, side, k), 'PortHandles');
        sensor = ports(['sensor_' side]);
        link(sensor.RConn(k), c.LConn(1));
        link(c.Outport(1), sink.Inport(1));
    end
end
sample_times = sprintf('(0:%d) + 0.5', point_count - 1);
set_param(model, 'StopTime', num2str(point_count), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
    'MaxStep', '0.25', 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', sample_times, ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
out = sim(model, 'TimeOut', 1800);
values = [omega(:), second(:)];
sides = {'A', 'B'};
for k = 1:3
    for s = 1:2
        series = out.(sprintf('%s%d', lower(sides{s}), k));
        names{end + 1} = sprintf('sensor_%s_%s_[%s]', sides{s}, quantities{k}, units{k}); %#ok<AGROW>
        values(:, end + 1) = pick(series.Time, series.Data, point_count); %#ok<AGROW>
    end
end
root = out.simlog.machine;
children = root.childIds;
for k = 1:numel(children)
    child = root.child(children{k});
    if child.numChildren > 0
        inner = child.childIds;
        for j = 1:numel(inner)
            [names, values] = read_series(names, values, [children{k} '_' inner{j}], child.child(inner{j}).series, ...
                point_count);
        end
    else
        [names, values] = read_series(names, values, children{k}, child.series, point_count);
    end
end
close_system(model, 0);
file_id = fopen(fullfile(output_folder, [file_name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(names, ','));
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(values, 2)), ',') '\n'], values');
fclose(file_id);
end

function picked = pick(times, samples, point_count)
picked = zeros(point_count, 1);
for k = 1:point_count
    [~, index] = min(abs(times - (k - 0.5)));
    picked(k) = samples(index);
end
end

function [names, values] = read_series(names, values, name, series, point_count)
% 압력은 Pa, 일률은 W로 바꾼다. 나머지는 기록한 단위 그대로다.
unit = char(series.unit);
if any(strcmp(unit, {'MPa', 'bar'}))
    unit = 'Pa';
elseif strcmp(unit, 'kW')
    unit = 'W';
end
samples = series.values(unit);
if size(samples, 2) ~= 1
    return
end
names{end + 1} = [name '_[' unit ']'];
values(:, end + 1) = pick(series.time, samples, point_count);
end

function add_step_input(model, name, unit, points)
samples = [(0:numel(points))', [points(:); points(end)]];
add_block('simulink/Sources/From Workspace', [model '/' name], 'VariableName', mat2str(samples, 17), 'SampleTime', '1', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', unit);
source = get_param([model '/' name], 'PortHandles');
converter = get_param([model '/' name '_ps'], 'PortHandles');
add_line(model, source.Outport(1), converter.Inport(1));
end
