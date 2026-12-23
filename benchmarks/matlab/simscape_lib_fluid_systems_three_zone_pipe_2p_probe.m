function varargout = simscape_lib_fluid_systems_three_zone_pipe_2p_probe(output_folder, names)
% 작업 501n (lib_fluid_systems): 3-Zone Pipe (2P)의 식을 밖에서 찾기 위한 탐침 기록이다.
% 사용: simscape_lib_fluid_systems_three_zone_pipe_2p_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_three_zone_pipe_2p_probe_*.csv
%       [기록, 열 이름] = simscape_lib_fluid_systems_three_zone_pipe_2p_probe('case', c) -> 경우 구조체 c 하나만 푼다.
% 회로: 저장조 (2P, 0.5 MPa, 내부 에너지 uA) -> 질량 유량 원천 (입력 신호, 더해지는 일률 없음) -> A,
%   B -> 저장조 (101325 Pa, 내부 에너지 uB), H에 온도 원천 (입력 신호). 물성은 Nuri 2P 기본 물 표.
% 포트 (PC에서 확인): LConn [A H], RConn [B Z]. Z는 [액체, 혼합, 증기] 길이 분율 신호다.
% 열 이름은 기록한 내부 변수 이름과 단위다. 경우는 probe_case의 주석에 적었다.
if nargin >= 1 && ischar(output_folder) && strcmp(output_folder, 'case')
    [varargout{1}, varargout{2}] = run_case(names);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    names = {'S0', 'K1', 'K4', 'E1', 'E2', 'C1', 'R1', 'N1', 'W1', 'G1', 'G2'};
end
for n = 1:numel(names)
    try
        if strcmp(names{n}, 'S0')
            [record, header] = static_sweep();
        else
            [record, header] = run_case(probe_case(names{n}));
        end
    catch failure
        fprintf('%s 실패: %s\n', names{n}, getReport(failure, 'extended', 'hyperlinks', 'off'));
        continue
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_three_zone_pipe_2p_probe_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 끝 시각 %g s\n', names{n}, size(record, 1), record(end, 1));
end
end

function c = probe_case(name)
% 기본: 길이 5 m, 안지름 0.02 m, 외부 열전달 계수 2000, 벽 두께 0, 시작 101325 Pa와 293.15 K.
%   물 0.02 kg/s가 A로 들어온다. 환경 온도 700 K.
base = {'length', '5', 'area', num2str(pi / 4 * 4e-4, 17), 'Dh', '0.02', 'hc_ext', '2000'};
c = struct('t', linspace(0, 60, 601)', 'm', 0.02, 'uA', 3e5, 'uB', 2.7e6, 'TH', 700, 'p_B', 101325, 'params', {base});
fixed = [base, {'heat_coeff_spec', 'fluids.two_phase_fluid.pipes_fittings.enum.HeatCoeffSpec.Colburn', ...
    'colburn_coeff_liq', '[1e9 1e-12 1e-12]', 'colburn_coeff_mix', '[1e9 1e-12 1e-12]', ...
    'colburn_coeff_vap', '[1e9 1e-12 1e-12]'}];
other = {'length', '3', 'area', '2e-4', 'Dh', '0.012', 'hc_ext', '800', 'wall_thickness', '0.001', 'k_wall', '50', ...
    'c_wall', '460', 'rho_wall', '7800', 'fin_ratio_ext', '2', 'eta_fin_ext', '0.7', 'fin_ratio_int', '0.6', ...
    'eta_fin_int', '0.8', 'elevation_gain', '2', 'length_add', '0.7', 'roughness', '5e-5', 'Nu_lam', '4', ...
    'shape_factor', '60', 'Re_lam', '2300', 'Re_tur', '5000'};
flow = @(t) 0.02 + 0.008 * sin(t / 7) + 0.005 * sin(t / 2.3 + 1);
switch name
    case 'K1'   % 총괄 열전달 계수가 2000으로 일정 (안쪽 계수가 아주 큼), 환경 500 K.
        c.params = fixed; c.TH = 500;
    case 'K4'   % K1에서 유량이 바뀜.
        c.params = fixed; c.TH = 500; c.m = flow(c.t);
    case 'E1'   % 증발: 과냉 액체 -> 과열 증기, 실제 상관식.
    case 'E2'   % E1에서 유량과 환경 온도가 바뀜.
        c.m = flow(c.t); c.TH = 700 + 60 * sin(c.t / 11);
    case 'C1'   % 응축: 과열 증기 -> 두 상, 환경 300 K.
        c.t = linspace(0, 20, 401)'; c.uA = 2.75e6; c.uB = 3e5; c.TH = 300; c.params = [base, {'T_init', '450'}];
    case 'R1'   % 역류: 유량 0.02 cos(t/25).
        c.t = linspace(0, 110, 1101)'; c.m = 0.02 * cos(c.t / 25); c.params = [base, {'T_init', '300'}];
    case 'N1'   % 흐름 없음, 환경 500 K.
        c.t = linspace(0, 100, 101)'; c.m = 0; c.TH = 500;
    case 'W1'   % E1에 벽 두께 2 mm.
        c.params = [base, {'wall_thickness', '0.002'}];
    case 'G1'   % 다른 매개변수 전부 (벽, 핀, 높이 차, 마찰), 증발.
        c.params = other; c.TH = 600; c.uA = 3.5e5;
    case 'G2'   % 다른 매개변수 전부, 응축.
        c.t = linspace(0, 30, 601)'; c.params = [other, {'T_init', '450'}]; c.TH = 310; c.uA = 2.7e6; c.uB = 3e5;
    otherwise
        error('경우 %s가 없다.', name);
end
end

function [record, header] = static_sweep()
% 시작 상태 (압력, 입구와 출구의 내부 에너지)를 직접 주고 t = 0의 값만 쓴다. 총괄 열전달 계수는 2000으로 일정하다.
% 앞의 여섯 열: 길이 [m], 유량 [kg/s], 환경 온도 [K], 압력 [MPa], u_in, u_out [kJ/kg].
base = [5 0.02 500 0.11 300 1000];
rows = base;
sweep = {6, [200 400 430 450 500 700 1500 2000 2400 2500 2600 2800 3000]; 2, [0.005 0.05 0.001 0 -0.02]; ...
    3, [380 420 1000 300]; 1, [2 20]; 5, [100 400 430 600 1200 2700]};
for k = 1:size(sweep, 1)
    for value = sweep{k, 2}
        row = base;
        row(sweep{k, 1}) = value;
        rows = [rows; row]; %#ok<AGROW>
    end
end
rows = [rows; 5 0.02 300 0.11 2800 600; 5 0.02 300 0.11 2800 300; 5 0.02 300 0.11 2800 2600; 5 0.02 300 0.11 2600 1000];
c = probe_case('K1');
c.t = [0; 1e-4];
fixed = c.params(3:end);
record = [];
for n = 1:size(rows, 1)
    row = rows(n, :);
    c.m = row(2);
    c.TH = row(3);
    c.p_B = row(4) * 1e6;
    c.params = [{'length', num2str(row(1), 17)}, fixed, {'energy_spec', 'foundation.enum.energy_spec.internal_energy', ...
        'p_init', num2str(row(4), 17), 'u_init', sprintf('[%.17g %.17g]', row(5), row(6))}];
    [values, names] = run_case(c);
    record = [record; row, values(1, 2:end)]; %#ok<AGROW>
end
header = [{'length[m]', 'flow[kg/s]', 'environment[K]', 'p_init[MPa]', 'u_in_init[kJ/kg]', 'u_out_init[kJ/kg]'}, names(2:end)];
end

function [record, header] = run_case(c)
% c.t 시각, c.m A로 들어가는 질량 유량 [kg/s] (상수 또는 열), c.TH 환경 온도 [K] (상수 또는 열),
% c.uA, c.uB 저장조 내부 에너지 [J/kg], c.p_B 저장조 B 압력 [Pa], c.params 블록 매개변수 (이름, 값, ...).
F = 'fl_lib/Two-Phase Fluid/';
num = @(value) num2str(value, 17);
model = 'lib_fluid_systems_three_zone_pipe_2p_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
warning('off', 'all');
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');
add_block('SimscapeFluids_lib/Two-Phase Fluid/Pipes & Fittings/3-Zone Pipe (2P)', at('pipe'));
set_all(at('pipe'), c.params);
add_block([F 'Utilities/Two-Phase Fluid Properties (2P)'], at('fluid'));
basic = two_phase_basic_models('P1');
set_all(at('fluid'), basic.blocks{1}.params);
add_block('nesl_utility/Solver Configuration', at('solver'));
pressures = [5e5, c.p_B];
energies = [c.uA, c.uB];
for k = 1:2
    name = ['tank' num2str(k)];
    add_block([F 'Elements/Reservoir (2P)'], at(name), 'pressure_atmospheric', 'false', 'reservoir_pressure', ...
        num(pressures(k)), 'reservoir_pressure_unit', 'Pa', 'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.InternalEnergy');
    set_param(at(name), 'reservoir_internal_energy', num(energies(k)), 'reservoir_internal_energy_unit', 'J/kg');
end
add_block([F 'Sources/Flow Rate Source (2P)'], at('source'), 'power_spec', 'foundation.enum.power_spec.none');
set_param(at('source'), 'source_type', 'foundation.enum.constant_controlled.controlled');
add_block('fl_lib/Thermal/Thermal Sources/Controlled Temperature Source', at('environment'));
add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', at('zero'));
signals = {'flow', c.m, 'kg/s'; 'temperature', c.TH, 'K'};
workspace = get_param(model, 'ModelWorkspace');
for k = 1:2
    values = signals{k, 2};
    if isscalar(values)
        values = values * ones(numel(c.t), 1);
    end
    assignin(workspace, signals{k, 1}, [c.t(:), values(:)]);
    add_block('simulink/Sources/From Workspace', at(signals{k, 1}), 'VariableName', signals{k, 1}, 'SampleTime', '0', ...
        'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([signals{k, 1} '_ps']), 'Unit', signals{k, 3});
    from = ports(signals{k, 1});
    to = ports([signals{k, 1} '_ps']);
    wire(from.Outport(1), to.Inport(1));
end
pipe = ports('pipe'); tank1 = ports('tank1'); tank2 = ports('tank2'); source = ports('source');
environment = ports('environment'); zero = ports('zero'); fluid = ports('fluid'); solver = ports('solver');
flow = ports('flow_ps'); temperature = ports('temperature_ps');
wire(fluid.RConn(1), pipe.RConn(1));
wire(solver.RConn(1), pipe.RConn(1));
wire(tank2.LConn(1), pipe.RConn(1));
wire(tank1.LConn(1), source.LConn(1));
wire(flow.RConn(1), source.LConn(2));
wire(source.RConn(1), pipe.LConn(1));
wire(temperature.RConn(1), environment.RConn(1));
wire(environment.RConn(2), zero.LConn(1));
wire(environment.LConn(1), pipe.LConn(2));
set_param(model, 'StopTime', num(c.t(end)), 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-9', 'MaxStep', ...
    num(c.t(end) / 200), 'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(c.t(:), 17), 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', ...
    'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 300);
[record, header] = collect(out.simlog.pipe, '', [], {});
record = [out.tout, record];
header = [{'t_s'}, header];
end

function set_all(block, params)
for k = 1:2:numel(params)
    set_param(block, params{k}, params{k + 1});
end
end

function [record, header] = collect(node, prefix, record, header)
% 기록 나무의 변수를 SI 단위 열로 모은다. 다른 열에서 나오는 값은 뺀다.
skip = {'Z', 'T_sat_liq', 'T_sat_vap', 'h_sat_liq', 'h_sat_vap', 'x_in', 'x_out', 'mass_liq', 'mass_mix', 'mass_vap'};
units = {'MPa', 'Pa'; 'kW', 'W'; 'kJ/kg', 'J/kg'; 'kJ', 'J'};
ids = node.childIds;
for k = 1:numel(ids)
    child = node.(ids{k});
    if ~isempty(child.childIds)
        [record, header] = collect(child, [prefix ids{k} '.'], record, header);
        continue
    end
    if any(strcmp(ids{k}, skip))
        continue
    end
    unit = child.series.unit;
    match = find(strcmp(units(:, 1), unit));
    if ~isempty(match)
        unit = units{match, 2};
    end
    record = [record, child.series.values(unit)]; %#ok<AGROW>
    header{end + 1} = [prefix ids{k} '[' unit ']']; %#ok<AGROW>
end
end