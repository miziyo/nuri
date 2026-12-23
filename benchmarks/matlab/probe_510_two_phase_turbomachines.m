function probe_510_two_phase_turbomachines(steps, output_folder)
% 작업 510c: Compressor (2P), Turbine (2P), Positive-Displacement Compressor (2P) 블랙박스 탐침. 원본이 .sscp라서 밖에서 잰다.
% 사용: probe_510_two_phase_turbomachines()        -> 단계 1–4
%       probe_510_two_phase_turbomachines([1 4])   -> 고른 단계만
% 출력: benchmarks/data/probe_510_*.csv (열 이름에 단위), probe_510_dialogs.txt (대화 상자 매개변수 이름과 기본값, 포트 수).
% 물성: two_phase_basic_models('P1')의 Two-Phase Fluid Properties (2P) (Nuri 물 표).
% 저장조 온도 지정은 VaporTemperature다. 기본값 (LiquidTemperature)은 증기 온도를 포화 액체로 자른다.
% 회로: 저장조 (p_A, T_A) -> 기계 -> 출구 저장조 (압력 입력).
%   축 R은 이상 각속도 원천이 강제하고 C는 바닥이다. 터빈과 용적형 압축기는 ω와 출구 압력을 1 s마다 계단으로 바꾸고 계단 가운데
%   (t = k + 0.5 s)를 읽는다. 압축기는 출구 압력을 낮은 압력비에서 천천히 올린다 (run_ramps). 계단과 유량 강제는 초기화가 실패한다.
%   CSV 열은 강제한 ω, 출구 압력 (second_set)과 기계의 simlog 변수 전부, 그리고 포트 A, B의 p, T, u (센서)다.
% 포트 (R2026a에서 도메인 연결 시험과 simlog의 machine.R.w로 확인): 터빈 LConn [A R], RConn [B C].
%   압축기와 용적형 압축기 LConn [A C], RConn [B R]. 유량 원천은 Flow Rate Source (2P)이고 LConn [A 신호], RConn [B]다 (기본값: 질량 유량, 제어).
% 단계 1: 압축기 기본값 (해석 지도, 해석 효율 efficiencyType Analytical). 입구 0.101325 MPa, 400 K 증기. N/N_D 0.6–1.1, 압력비 1.02부터 2.9까지.
%   서지 압력비를 넘으면 ṁ이 0 근처로 떨어진다. 그 점들 (ṁ < 0.02 kg/s)은 지도 식을 맞출 때 쓰지 않는다.
% 단계 2: 압축기 입구 0.2 MPa, 450 K (보정 유량·속도의 기준 상태 꼴을 가른다). 효율 상수 방식 (efficiencyType Constant)도 잰다.
% 단계 3: 터빈 기본값. 입구 1 MPa, 500 K와 0.2 MPa, 450 K 증기. 속도 12500, 25000 rpm, 압력비 1.02–5 (출구 저장조 압력을 바꾼다).
% 단계 4: 용적형 압축기 기본값. 입구 0.101325 MPa, 400 K. 속도 0.3–1.2 × 공칭 (1000 rpm), 유량은 출구 압력이 남도록 원천 대신
%   출구 저장조 압력을 바꾼다 (원천을 쓰지 않는다: ṁ은 블록이 정한다). 용량 100배, 입구 1 MPa, 520 K인 큰 유량 경우도 잰다.

if nargin < 1 || isempty(steps)
    steps = 1:4;
end
if nargin < 2 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
FLOW_SOURCE = sprintf('Flow Rate Source\n(2P)');
dialogs = fopen(fullfile(output_folder, 'probe_510_dialogs.txt'), 'w');
for name = {'Compressor (2P)', 'Turbine (2P)', 'Positive-Displacement Compressor (2P)', FLOW_SOURCE}
    write_dialog(dialogs, name{1});
end
fclose(dialogs);
rpm = pi / 30;
if any(steps == 1)
    run_ramps(output_folder, 'probe_510_compressor_default', {}, 101325, 400, [0.6 0.8 0.9 1 1.1] * 25000 * rpm, 1.02:0.04:2.9);
end
if any(steps == 2)
    run_ramps(output_folder, 'probe_510_compressor_hot', {}, 2e5, 450, [0.8 1] * 25000 * rpm, 1.02:0.04:2.9);
    run_ramps(output_folder, 'probe_510_compressor_efficiency', {'efficiencyType', ...
        'fluids.two_phase_fluid.fluid_machines.enum.EfficiencyType.Constant'}, 101325, 400, [0.8 1] * 25000 * rpm, 1.02:0.04:2.9);
end
if any(steps == 3)
    % 대화 상자에는 설계 속도가 없다 (공칭 압력비 pr_nom = 2, 공칭 유량 mdot_nom = 0.48 kg/s). 그래서 출구 압력을 바꾼다.
    [w, p] = grid([12500 25000] * rpm, 1e6 ./ [1.02 1.3 1.6 2 3 5]);
    run_case(output_folder, 'probe_510_turbine_default', 'Turbine (2P)', {}, 1e6, 500, w, p, true);
    run_case(output_folder, 'probe_510_turbine_low', 'Turbine (2P)', {}, 2e5, 450, w, p / 5, true);
end
if any(steps == 4)
    [w, p] = grid([0.3 0.6 1 1.2] * 1000 * rpm, [1.5 2 3 4 5] * 101325);
    run_case(output_folder, 'probe_510_pd_compressor_default', 'Positive-Displacement Compressor (2P)', {}, 101325, 400, ...
        w, p, true);
    % 기본 유량 (약 1e-3 kg/s)은 포트 역류 매끈화 영역 안이라 식을 가를 수 없다. 용량 100배, 입구 1 MPa, 520 K로 유량을 키운다.
    run_case(output_folder, 'probe_510_pd_compressor_high_flow', 'Positive-Displacement Compressor (2P)', ...
        {'v_disp', '13000'}, 1e6, 520, w, p / 101325 * 1e6, true);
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
fprintf(file_id, '## %s (LConn %d, RConn %d)\n', strrep(block_name, newline, ' '), numel(ports.LConn), numel(ports.RConn));
names = fieldnames(get_param([model '/b'], 'DialogParameters'));
for k = 1:numel(names)
    value = get_param([model '/b'], names{k});
    if endsWith(names{k}, {'_specify', '_priority', '_conf'})
        continue
    end
    if contains(names{k}, 'TLU') && ~endsWith(names{k}, '_unit')
        % 기본 표 값은 MathWorks 자료라서 크기만 적는다 (공개 저장소).
        value = sprintf('(표 %s, 값 생략)', mat2str(size(eval(value))));
    end
    fprintf(file_id, '%s = %s\n', names{k}, value);
end
close_system(model, 0);
end

function run_ramps(output_folder, file_name, params, inlet_Pa, inlet_K, speeds, ratios)
% 압축기 (2P): 속도마다 출구 압력을 낮은 압력비에서 시작해 1 s에 한 칸씩 직선으로 올린다. 정지 상태의 초기화는 압력비가
% 1에 가까울 때만 수렴하기 때문이다. 해가 끊기면 (서지 쪽 끝) 그 앞까지 기록한다.
names = {};
values = [];
for speed = speeds
    [names, rows] = run_case('', file_name, 'Compressor (2P)', params, inlet_Pa, inlet_K, speed * ones(size(ratios)), ...
        ratios * inlet_Pa, true, true);
    fprintf('%s: ω = %g rad/s, %d점, 압력비 %.2f까지\n', file_name, speed, size(rows, 1), rows(end, 2) / inlet_Pa);
    values = [values; rows]; %#ok<AGROW>
end
write_table(output_folder, file_name, names, values);
end

function [names, values] = run_case(output_folder, file_name, block_name, params, inlet_Pa, inlet_K, omega, second, pressure_sweep, ramp)
% output_folder가 비어 있으면 파일을 쓰지 않는다. ramp이면 계단 대신 점 사이를 직선으로 잇고 t = k − 1 s에서 읽는다.
if nargin < 10
    ramp = false;
end
% second는 질량 유량 [kg/s] (pressure_sweep이면 출구 저장조 압력 [Pa])이다.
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
    'foundation.enum.ReservoirEnergySpec2P.Temperature', ...
    'temperature_spec', 'foundation.enum.ReservoirTemperatureSpec2P.VaporTemperature', 'reservoir_temperature', num(T), 'reservoir_temperature_unit', 'K'};
add(library_block(block_name), 'machine', params{:});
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
[port_a, port_b, port_r, port_c] = deal(machine.LConn(1), machine.RConn(1), machine.LConn(2), machine.RConn(2));
if ~startsWith(block_name, 'Turbine')
    [port_r, port_c] = deal(machine.RConn(2), machine.LConn(2));
end
point_count = numel(omega);
add_step_input(model, 'w', 'rad/s', omega, ramp);
inlet = ports('inlet');
link(inlet.LConn(1), port_a);
if pressure_sweep
    add([E 'Reservoir (2P)'], 'outlet', 'pressure_spec_input', 'true', ...
        'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.Temperature', 'temperature_spec', 'foundation.enum.ReservoirTemperatureSpec2P.VaporTemperature', ...
        'reservoir_temperature', num(inlet_K), ...
        'reservoir_temperature_unit', 'K');
    add_step_input(model, 'p', 'Pa', second, ramp);
    outlet = ports('outlet');
    pressure_input = ports('p_ps');
    link(port_b, outlet.LConn(1));
    link(pressure_input.RConn(1), outlet.RConn(1));
else
    add([E 'Reservoir (2P)'], 'outlet', inlet_params{:});
    add(library_block(sprintf('Flow Rate Source\n(2P)')), 'flow');
    add_step_input(model, 'm', 'kg/s', second, ramp);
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
sample_offset = 0.5;
if ramp
    sample_offset = 0;
end
sample_times = sprintf('(0:%d) + %g', point_count - 1, sample_offset);
set_param(model, 'StopTime', num2str(point_count - 1 + 2 * sample_offset), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
    'MaxStep', '0.25', 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', sample_times, ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
out = sim(model, 'TimeOut', 240, 'CaptureErrors', 'on');
if ramp
    % 해가 끊긴 시각 앞의 점만 쓴다.
    speed_series = out.simlog.machine.R.w.series;
    log_times = speed_series.time;
    margin = 1e-9;
    if ~isempty(out.ErrorMessage)
        margin = -1e-3;
    end
    point_count = floor(log_times(end) + margin) + 1;
    omega = omega(1:point_count);
    second = second(1:point_count);
elseif ~isempty(out.ErrorMessage)
    error('%s', out.ErrorMessage);
elseif out.tout(end) < point_count - 0.5
    error('%s: %.3f s에서 멈췄다 (제한 시간 초과).', file_name, out.tout(end));
end
values = [omega(:), second(:)];
sides = {'A', 'B'};
for k = 1:3
    for s = 1:2
        series = out.(sprintf('%s%d', lower(sides{s}), k));
        names{end + 1} = sprintf('sensor_%s_%s_[%s]', sides{s}, quantities{k}, units{k}); %#ok<AGROW>
        values(:, end + 1) = pick(series.Time, series.Data, point_count, sample_offset); %#ok<AGROW>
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
                point_count, sample_offset);
        end
    else
        [names, values] = read_series(names, values, children{k}, child.series, point_count, sample_offset);
    end
end
close_system(model, 0);
if ~isempty(output_folder)
    write_table(output_folder, file_name, names, values);
end
end

function write_table(output_folder, file_name, names, values)
file_id = fopen(fullfile(output_folder, [file_name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(names, ','));
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(values, 2)), ',') '\n'], values');
fclose(file_id);
end

function picked = pick(times, samples, point_count, sample_offset)
picked = zeros(point_count, 1);
for k = 1:point_count
    [~, index] = min(abs(times - (k - 1 + sample_offset)));
    picked(k) = samples(index);
end
end

function [names, values] = read_series(names, values, name, series, point_count, sample_offset)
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
values(:, end + 1) = pick(series.time, samples, point_count, sample_offset);
end

function add_step_input(model, name, unit, points, ramp)
% 계단 (1 s마다 값 하나) 또는 ramp이면 t = k − 1에서 값 k를 지나는 꺾은선.
if ramp
    samples = [(0:numel(points) - 1)', points(:)];
    options = {'SampleTime', '0', 'Interpolate', 'on'};
else
    samples = [(0:numel(points))', [points(:); points(end)]];
    options = {'SampleTime', '1', 'Interpolate', 'off'};
end
add_block('simulink/Sources/From Workspace', [model '/' name], 'VariableName', mat2str(samples, 17), options{:}, ...
    'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', unit);
source = get_param([model '/' name], 'PortHandles');
converter = get_param([model '/' name '_ps'], 'PortHandles');
add_line(model, source.Outport(1), converter.Inport(1));
end
