function simscape_lib_fluid_systems_partially_filled_pipe_tl_probe(output_folder, names)
% 작업 501m (lib_fluid_systems): Partially Filled Pipe (TL)의 식을 밖에서 찾기 위한 탐침 기록이다.
% 사용: simscape_lib_fluid_systems_partially_filled_pipe_tl_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_tl_probe_*.csv
% 회로: 압력과 온도를 신호로 주는 저장조 (TL)를 포트 A와 B에 하나씩 붙이고 (면적 0.02 m^2), 신호 원천이 액위 AL을 강제한다.
%   (압력, 온도, AL은 시각-값 표를 직선으로 잇는다.) 물성은 Nuri 물 표, 섞인 공기 0. 관의 내부 기록 (simlog)을 그대로 쓴다.
% 포트 (PC에서 확인): 관 LConn [AL A], RConn [L B].
% 풀이기: 흐름이 뒤집히지 않는 S2, S3, O1은 ode15s (RelTol 1e-10), 나머지는 Simscape 국소 풀이기 (후진 오일러, 걸음 = 기록 간격 0.01 s).
%   흐름이 뒤집히면 포트 온도가 뛰어 ode15s가 멈춘다. 국소 풀이기 기록은 이웃한 두 줄이 후진 오일러 차분식을 만족한다.
% 열 이름은 기록한 내부 변수 이름과 단위다. 경우는 probe_case의 주석에 적었다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    names = {'S1', 'S2', 'S3', 'E1', 'E2', 'O1', 'N1', 'R1', 'G1', 'G2', 'G3', 'G4'};
end
for n = 1:numel(names)
    try
        [record, header] = run_case(probe_case(names{n}));
    catch failure
        fprintf('%s 실패: %s\n', names{n}, getReport(failure, 'extended', 'hyperlinks', 'off'));
        continue
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_partially_filled_pipe_tl_probe_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 끝 시각 %g s\n', names{n}, size(record, 1), record(end, 1));
end
end

function c = probe_case(name)
default = {'length', 5, 'area', 0.01, 'Dh', 0.1128, 'elevation_drop', 5, 'g', 9.81, 'length_add', 1, ...
    'roughness', 15e-6, 'Re_lam', 2000, 'Re_tur', 4000, 'shape_factor', 64, 'T0', 303.15};
other = {'length', 7, 'area', 0.02, 'Dh', 0.1, 'elevation_drop', 3, 'g', 9, 'length_add', 2, ...
    'roughness', 5e-5, 'Re_lam', 1500, 'Re_tur', 5000, 'shape_factor', 60, 'T0', 320};
t = linspace(0, 4, 401)';
one = ones(size(t));
atm = 101325;
% ta, tb는 저장조 온도 [K], pa, pb는 절대 압력 [Pa].
c = struct('pipe', {default}, 'level', 5, 't', t, 'pa', atm * one, 'pb', atm * one, 'ta', 313.15 * one, 'tb', 288.15 * one, ...
    'al', one, 'check', 'error', 'local', true);
switch name
    case 'S1'   % 잠김, 기본값. 정수압 근처의 작은 압력 차 (층류-난류 전환, 두 방향, 느린 흐름의 포트 대류).
        c.pb = atm + 1000 * 9.81 * 5 + 120 * (t / 2 - 1) - 250;
    case 'S2'   % 잠김, 다른 매개변수, 큰 압력 변화 (밀도와 점성의 기준 온도·압력).
        c.pipe = other; c.level = 3;
        c.local = false;
        c.pa = 5e6 + 3e6 * sin(pi * t / 2);
        c.pb = c.pa - 1e6 - 5e5 * cos(pi * t);
    case 'S3'   % 잠김, 흐름이 한 방향으로 계속 (관 온도가 입구 온도로 가는 과정).
        c.local = false;
        c.pb = (atm + 45000) * one;
    case 'E1'   % 드러남, 기본값, p_B 사인 (채움과 비움).
        c.level = 2.5; c.al = -one;
        c.pb = atm + 30000 + 15000 * sin(pi * t);
    case 'E2'   % 드러남, 다른 매개변수, 두 포트 압력이 함께 크게 변함, B 온도도 변함.
        c.pipe = other; c.level = 1.5; c.al = -one;
        c.pa = 5e6 + 3e6 * sin(pi * t);
        c.pb = c.pa + 14000 + 5000 * sin(2 * pi * t + 1);
        c.tb = 300 + 15 * sin(pi * t);
    case 'O1'   % 드러남, 넘침.
        c.level = 4; c.al = -one;
        c.local = false;
        c.pb = (atm + 60000) * one;
    case 'G1'   % 잠김, 중력 거의 없음, 관 온도가 280 K에서 360 K로 (에너지 저장 항).
        c.local = false;
        c.pipe = [default, {'g', 1e-6, 'T0', 280}];
        c.pa = (atm + 30000) * one; c.pb = atm * one; c.ta = 360 * one; c.tb = 360 * one;
    case 'G2'   % 잠김, 중력 거의 없음, 온도는 모두 330 K, 압력만 크게 변함 (압력 항).
        c.local = false;
        c.pipe = [default, {'g', 1e-6, 'T0', 330}];
        c.pa = 5e6 + 4e6 * sin(pi * t / 2); c.pb = c.pa - 30000;
        c.ta = 330 * one; c.tb = 330 * one;
    case 'G3'   % 드러남, 중력 거의 없음, B에서 340 K 물로 채움 (질량 항). 관은 290 K.
        c.local = false;
        c.pipe = [default, {'g', 1e-6, 'T0', 290}];
        c.level = 1; c.al = -one; c.tb = 340 * one;
        c.t = linspace(0, 0.6, 401)';
        c.pb = (atm + 5000) * one;
    case 'G4'   % 드러남, 기본 중력, B에서 340 K 물로 채움.
        c.local = false;
        c.pipe = [default, {'T0', 290}];
        c.level = 1; c.al = -one; c.tb = 340 * one;
        c.t = linspace(0, 0.5, 401)';
        c.pb = (atm + 40000) * one;
    case 'N1'   % 드러남, 빈 관이 됨 (수위 검사 끔). 다시 채우는 순간 (0.125 s)에는 Simscape가 풀지 못해 0.12 s에서 끝낸다.
        c.local = false;
        c.level = 0.5; c.al = -one; c.check = 'none'; c.tb = 320 * one;
        c.t = linspace(0, 0.12, 401)';
        c.pb = atm - 500 + 4000 * c.t;
    case 'R1'   % 잠김 -> 드러남 -> 잠김 -> 드러남.
        c.al = 1 - 2 * (mod(floor(t), 2) == 1);
        c.pb = atm + 30000 + 15000 * sin(pi * t);
end
end

function [record, header] = run_case(c)
TL = 'fl_lib/Thermal Liquid/';
num = @(value) num2str(value, 17);
model = 'lib_fluid_systems_partially_filled_pipe_tl_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
add_block([TL 'Utilities/Thermal Liquid Settings (TL)'], at('fluid'));
settings = water_settings(0);
for k = 1:2:numel(settings)
    set_param(at('fluid'), settings{k}, settings{k + 1});
end
for side = {'tank_a', 'tank_b'}
    add_block([TL 'Elements/Reservoir (TL)'], at(side{1}));
    set_param(at(side{1}), 'pressure_input', 'true');
    set_param(at(side{1}), 'temperature_input', 'true');
    set_param(at(side{1}), 'area', '0.02', 'area_unit', 'm^2');
end
add_block('SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Partially Filled Pipe (TL)', at('pipe'));
for k = 1:2:numel(c.pipe)
    set_param(at('pipe'), c.pipe{k}, num(c.pipe{k + 1}));
end
set_param(at('pipe'), 'level_init', num(c.level), 'level_check', ['simscape.enum.assert.action.' c.check]);
add_block('nesl_utility/Solver Configuration', at('solver'));
if c.local
    set_param(at('solver'), 'UseLocalSolver', 'on', 'LocalSolverSampleTime', num(c.t(2) - c.t(1)), 'ResidualTolerance', '1e-12');
end
ports = @(name) get_param(at(name), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');
fluid = ports('fluid'); solver = ports('solver'); pipe = ports('pipe');
[node_a, pressure_a, temperature_a] = reservoir_ports(model, 'tank_a');
[node_b, pressure_b, temperature_b] = reservoir_ports(model, 'tank_b');
wire(fluid.RConn(1), node_a);
wire(solver.RConn(1), node_a);
wire(node_a, pipe.LConn(2));
wire(node_b, pipe.RConn(2));
signals = {'pa', 'Pa', pressure_a; 'pb', 'Pa', pressure_b; 'ta', 'K', temperature_a; 'tb', 'K', temperature_b; ...
    'al', 'm', pipe.LConn(1)};
workspace = get_param(model, 'ModelWorkspace');
for k = 1:size(signals, 1)
    name = signals{k, 1};
    assignin(workspace, name, [c.t, c.(name)]);
    add_block('simulink/Sources/From Workspace', at(name), 'VariableName', name, 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([name '_ps']), 'Unit', signals{k, 2});
    source = ports(name); converter = ports([name '_ps']);
    wire(source.Outport(1), converter.Inport(1));
    wire(converter.RConn(1), signals{k, 3});
end
set_param(model, 'StopTime', num(c.t(end)), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(c.t, 17), 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', ...
    'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
[record, header] = collect(out.simlog.pipe, '', [], {});
record = [out.simlog.pipe.level.series.time, record];
header = [{'t_s'}, header];
end

function [record, header] = collect(node, prefix, record, header)
% 기록 나무의 모든 변수를 SI 단위 열로 모은다.
units = {'MPa', 'Pa'; 'kW', 'W'; 'kJ/kg', 'J/kg'; 'kJ', 'J'};
ids = node.childIds;
for k = 1:numel(ids)
    child = node.(ids{k});
    if ~isempty(child.childIds)
        [record, header] = collect(child, [prefix ids{k} '.'], record, header);
        continue
    end
    if any(strcmp(ids{k}, {'L', 'q_A', 'q_B'}))   % 다른 열에서 바로 나오는 값
        continue
    end
    unit = child.series.unit;
    match = find(strcmp(units(:, 1), unit));
    if ~isempty(match)
        unit = units{match, 2};
    end
    values = child.series.values(unit);
    if isempty(values)
        continue
    end
    record = [record, values(:, 1)]; %#ok<AGROW>
    header{end + 1} = [prefix ids{k} '[' unit ']']; %#ok<AGROW>
end
end

function [node, pressure, temperature] = reservoir_ports(model, name)
% 저장조 포트 (PC에서 확인): LConn [A], RConn [T P].
ports = get_param([model '/' name], 'PortHandles');
handles = [ports.LConn ports.RConn];
node = handles(1);
temperature = handles(2);
pressure = handles(3);
end
function params = water_settings(air_fraction)
% 기본 물 물성표 (행: 온도, 열: 압력). thermal_liquid_basic_models.m의 water_fluid()와 같다.
data = readmatrix(fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'thermal_liquid_water_iapws.csv'));
T = unique(data(:, 1))';
p = unique(data(:, 2))';
shape = @(column) reshape(data(:, column), numel(p), numel(T))';
m = @(value) mat2str(value, 17);
params = {'T_TLU', m(T), 'T_TLU_unit', 'K', 'p_TLU', m(p), 'p_TLU_unit', 'Pa', ...
    'T_min', m(T(1)), 'T_min_unit', 'K', 'T_max', m(T(end)), 'T_max_unit', 'K', ...
    'p_min', m(p(1)), 'p_min_unit', 'Pa', 'p_max', m(p(end)), 'p_max_unit', 'Pa', ...
    'T_atm', m(293.15), 'T_atm_unit', 'K', 'p_atm', m(101325), 'p_atm_unit', 'Pa', ...
    'rho_TLU', m(shape(3)), 'rho_TLU_unit', 'kg/m^3', 'beta_TLU', m(shape(4)), 'beta_TLU_unit', 'Pa', ...
    'alpha_TLU', m(shape(5)), 'alpha_TLU_unit', '1/K', 'u_TLU', m(shape(6)), 'u_TLU_unit', 'J/kg', ...
    'cp_TLU', m(shape(7)), 'cp_TLU_unit', 'J/(kg*K)', 'nu_TLU', m(shape(8)), 'nu_TLU_unit', 'm^2/s', ...
    'k_TLU', m(shape(9)), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', m(air_fraction), ...
    'R_air', m(287), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', 'false', 'p_crit', m(3e6), 'p_crit_unit', 'Pa'};
end
