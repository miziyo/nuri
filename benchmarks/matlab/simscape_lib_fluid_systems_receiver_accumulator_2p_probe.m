function varargout = simscape_lib_fluid_systems_receiver_accumulator_2p_probe(output_folder, names)
% 작업 504d (lib_fluid_systems): Receiver Accumulator (2P)의 식을 밖에서 찾기 위한 탐침 기록이다.
% 사용: simscape_lib_fluid_systems_receiver_accumulator_2p_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_receiver_accumulator_2p_probe_*.csv
%       [기록, 열 이름] = simscape_lib_fluid_systems_receiver_accumulator_2p_probe('case', c) -> 경우 구조체 c 하나만 푼다.
% 회로: 포트 AV, BV, AL, BL마다 저장조 (2P, 1 MPa, 내부 에너지 지정) -> 질량 유량 원천 (입력 신호, 더해지는 일률 없음) -> 포트.
%   유량이 처음부터 끝까지 0인 포트는 연결하지 않는다. 벽 H에는 온도 원천을 단다. 물성은 Nuri 2P 기본 물 표.
% 포트 (PC에서 확인): LConn [AV AL H], RConn [BV BL L].
% 열 이름은 기록한 내부 변수 이름과 단위다. 모든 시각에 0인 열은 없다. 경우는 probe_case의 주석에 적었다.
if nargin >= 1 && ischar(output_folder) && strcmp(output_folder, 'case')
    [varargout{1}, varargout{2}] = run_case(names);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    names = {'A1', 'H1', 'H2', 'M1', 'M2', 'M3', 'O1', 'P1', 'D1', 'D2', 'D3', 'D4', 'I1', 'I2', 'I3', 'I4'};
end
for n = 1:numel(names)
    try
        [record, header] = run_case(probe_case(names{n}));
    catch failure
        fprintf('%s 실패: %s\n', names{n}, getReport(failure, 'extended', 'hyperlinks', 'off'));
        continue
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_receiver_accumulator_2p_probe_' names{n} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(record, 2)), ',') '\n'], record');
    fclose(file_id);
    fprintf('%s: %d줄, 끝 시각 %g s\n', names{n}, size(record, 1), record(end, 1));
end
end

function c = probe_case(name)
% 기본: 부피 1, 단면적 0.5, 시작 101325 Pa 포화, 액체 부피 분율 0.5, 벽 400 K, 국소 풀이기.
t = linspace(0, 10, 201)';
one = ones(size(t));
c = struct('t', t, 'm', zeros(201, 4), 'u', [2.7e6 2.7e6 3e5 3e5], 'TH', 400, 'params', {{}}, 'local', true, 'open', [], 'p_open', 101325);
no_heat = {'hc_vap', '1e-9', 'hc_liq', '1e-9'};
other = {'volume', '0.3', 'tank_area', '0.2', 'area_AV', '0.002', 'area_BV', '0.003', 'area_AL', '0.004', 'area_BL', '0.005', ...
    'hc_vap', '50', 'hc_liq', '300', 'tau_vap_cond', '0.5', 'V_frac_smooth', '0.1', 'p_init', '0.5'};
switch name
    case 'A1'   % 액체를 AL에, 증기를 AV에 넣음 (벽 400 K).
        c.m(:, 1) = 0.01; c.m(:, 3) = 0.5;
    case 'H1'   % 흐름 없음, 벽 500 K (증발).
        c.TH = 500;
    case 'H2'   % 흐름 없음, 벽 300 K (응축).
        c.TH = 300;
    case 'M1'   % 증기를 AL에 넣음, 열 없음.
        c.params = no_heat; c.m(:, 3) = 0.02; c.u(3) = 2.7e6;
    case 'M2'   % 액체를 AV에 넣음, 열 없음.
        c.params = no_heat; c.m(:, 1) = 0.5; c.u(1) = 3e5;
    case 'M3'   % 섞인 상태를 AL과 BV에 넣음, 열 없음.
        c.params = no_heat; c.m(:, 3) = 0.05; c.m(:, 2) = 0.03; c.u = [1.5e6 1.5e6 1.0e6 1.0e6];
    case 'O1'   % AV에서 증기를, BL에서 액체를 빼냄 (벽 400 K).
        c.m(:, 1) = -0.02; c.m(:, 4) = -1;
    case 'P1'   % 다른 매개변수, 네 포트 모두 흐름 (들어왔다 나갔다).
        c.params = other; c.TH = 450; c.u = [2.8e6 2.0e6 4e5 9e5];
        c.m = [0.02 * sin(t), 0.02 * cos(1.3 * t), 0.5 * sin(0.9 * t + 1), 0.4 * cos(0.7 * t)];
    case 'D1'   % AV를 저장조 (증기, 101325 Pa)에 열고 AL로 액체를 거의 다 빼냄 (액체 소멸).
        c.t = 3 * t; c.params = {'V_frac_liq_init', '0.12'};
        c.open = 1; c.u(1) = 2.6e6; c.m(:, 3) = -24 * exp(-c.t / 5);
    case 'D2'   % 증기 부피 0.12에서 시작해 AL로 액체를 넣고 AV로 유체를 빼냄, 벽 350 K (증기 소멸 쪽, 응축).
        c.t = 3 * t; c.params = {'V_frac_liq_init', '0.88'}; c.TH = 350;
        c.m(:, 3) = 12 * exp(-c.t / 5); c.m(:, 1) = -0.3 * exp(-c.t / 5);
    case 'D4'   % 증기 부피 0.03에서 시작 (문턱 아래), 벽 380 K, AV와 BL에서 빼냄.
        c.params = {'V_frac_liq_init', '0.97'}; c.TH = 380; c.m(:, 1) = -0.2; c.m(:, 4) = -0.5;
    case 'I1'   % 시작값: 질량 분율 0.6, 과냉 5 K, 과열 5 K (포화 아님).
        c.params = {'fraction_spec', 'fluids.two_phase_fluid.tanks_accumulators.enum.LiquidFractionSpec.Mass', ...
            'M_frac_liq_init', '0.6', 'saturated_init', 'false'};
    case 'I2'   % 시작값: 부피 분율 0.4, 온도 지정 (360 K, 400 K).
        c.params = {'V_frac_liq_init', '0.4', 'saturated_init', 'false', ...
            'energy_spec', 'fluids.two_phase_fluid.tanks_accumulators.enum.EnergySpec.Temperature', 'T_liq_init', '360', ...
            'T_vap_init', '400'};
    case 'D3'   % 거의 빈 액체, 벽 600 K로 모두 증발.
        c.t = 10 * t; c.params = {'V_frac_liq_init', '0.02', 'hc_liq', '2000'}; c.TH = 600;
    case 'I3'   % 시작값: 액체 부피 분율 1 (과냉 5 K), AL 유입과 AV 유출.
        c.params = {'V_frac_liq_init', '1', 'saturated_init', 'false'}; c.local = false;
        c.t = t / 10; c.m(:, 3) = 0.1; c.m(:, 1) = -0.1;
    case 'I4'   % 시작값: 액체 부피 분율 0 (과열 5 K), AV 유입과 AL 유출.
        c.params = {'V_frac_liq_init', '0', 'saturated_init', 'false'}; c.m(:, 1) = 0.02; c.m(:, 3) = -0.01;
    otherwise
        error('경우 %s가 없다.', name);
end
end
function [record, header] = run_case(c)
% c.t 시각, c.m (행: 시각, 열: AV BV AL BL) 포트로 들어가는 질량 유량 [kg/s], c.u 저장조 내부 에너지 [J/kg] 네 개,
% c.open, c.p_open 원천 없이 압력 p_open [Pa]의 저장조에 바로 여는 포트 번호,
% c.TH 벽 온도 [K], c.params 블록 매개변수 (이름, 값, ...), c.local 국소 풀이기 (걸음 = 기록 간격).
F = 'fl_lib/Two-Phase Fluid/';
num = @(value) num2str(value, 17);
model = 'lib_fluid_systems_receiver_accumulator_2p_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');
add_block('SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P)', at('tank'));
set_all(at('tank'), c.params);
add_block([F 'Utilities/Two-Phase Fluid Properties (2P)'], at('fluid'));
basic = two_phase_basic_models('P1');
set_all(at('fluid'), basic.blocks{1}.params);
add_block('nesl_utility/Solver Configuration', at('solver'));
if c.local
    set_param(at('solver'), 'UseLocalSolver', 'on', 'LocalSolverSampleTime', num(c.t(2) - c.t(1)), 'ResidualTolerance', '1e-12');
end
add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', at('wall'), 'temperature', num(c.TH), 'temperature_unit', 'K');
tank = ports('tank');
wall = ports('wall');
liquid_ports = [tank.LConn(1), tank.RConn(1), tank.LConn(2), tank.RConn(2)];
wire(wall.LConn(1), tank.LConn(3));
fluid = ports('fluid');
solver = ports('solver');
names = {'AV', 'BV', 'AL', 'BL'};
wire(fluid.RConn(1), liquid_ports(1));
wire(solver.RConn(1), liquid_ports(1));
workspace = get_param(model, 'ModelWorkspace');
for k = c.open
    reservoir = ['open_' names{k}];
    add_block([F 'Elements/Reservoir (2P)'], at(reservoir), 'pressure_atmospheric', 'false', 'reservoir_pressure', num(c.p_open), ...
        'reservoir_pressure_unit', 'Pa', 'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.InternalEnergy');
    set_param(at(reservoir), 'reservoir_internal_energy', num(c.u(k)), 'reservoir_internal_energy_unit', 'J/kg');
    r = ports(reservoir);
    wire(r.LConn(1), liquid_ports(k));
end
for k = 1:4
    if ~any(c.m(:, k))
        continue
    end
    reservoir = ['tank_' names{k}];
    source = ['flow_' names{k}];
    signal = ['m_' names{k}];
    add_block([F 'Elements/Reservoir (2P)'], at(reservoir), 'pressure_atmospheric', 'false', 'reservoir_pressure', '1e6', ...
        'reservoir_pressure_unit', 'Pa', 'energy_spec', 'foundation.enum.ReservoirEnergySpec2P.InternalEnergy');
    set_param(at(reservoir), 'reservoir_internal_energy', num(c.u(k)), 'reservoir_internal_energy_unit', 'J/kg');
    add_block([F 'Sources/Flow Rate Source (2P)'], at(source), 'power_spec', 'foundation.enum.power_spec.none');
    set_param(at(source), 'source_type', 'foundation.enum.constant_controlled.controlled');
    assignin(workspace, signal, [c.t, c.m(:, k)]);
    add_block('simulink/Sources/From Workspace', at(signal), 'VariableName', signal, 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([signal '_ps']), 'Unit', 'kg/s');
    r = ports(reservoir); f = ports(source); w = ports(signal); p = ports([signal '_ps']);
    wire(w.Outport(1), p.Inport(1));
    wire(p.RConn(1), f.LConn(2));
    wire(r.LConn(1), f.LConn(1));
    wire(f.RConn(1), liquid_ports(k));
end
set_param(model, 'StopTime', num(c.t(end)), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-10', 'MaxStep', num(c.t(end) / 400), ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(c.t, 17), 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', ...
    'SimscapeLogLimitData', 'off');
cleanup = onCleanup(@() close_system(model, 0));
out = sim(model, 'TimeOut', 120);
log = out.simlog.tank;
[record, header] = collect(log, '', [], {});
record = [out.tout, record];
header = [{'t_s'}, header];
end

function set_all(block, params)
for k = 1:2:numel(params)
    set_param(block, params{k}, params{k + 1});
end
end

function [record, header] = collect(node, prefix, record, header)
% 기록 나무의 모든 변수를 SI 단위 열로 모은다.
skip = {'L', 'h_liq', 'h_vap', 'h_sat_liq', 'h_sat_vap', 'T_sat_liq', 'T_sat_vap', 'mass', 'M_frac_liq'};   % 다른 열에서 나오는 값
units = {'MPa', 'Pa'; 'kW', 'W'; 'kJ/kg', 'J/kg'; 'kJ', 'J'};
ids = node.childIds;
for k = 1:numel(ids)
    child = node.(ids{k});
    if ~isempty(child.childIds)
        [record, header] = collect(child, [prefix ids{k} '.'], record, header);
        continue
    end
    if any(strcmp(ids{k}, skip)) || (~isempty(prefix) && strcmp(ids{k}, 'p'))
        continue
    end
    unit = child.series.unit;
    match = find(strcmp(units(:, 1), unit));
    if ~isempty(match)
        unit = units{match, 2};
    end
    values = child.series.values(unit);
    if isempty(values) || ~any(values(:))   % 0인 열은 쓰지 않는다 (연결하지 않은 포트).
        continue
    end
    for column = 1:size(values, 2)
        name = [prefix ids{k}];
        if size(values, 2) > 1
            name = sprintf('%s_%d', name, column);
        end
        record = [record, values(:, column)]; %#ok<AGROW>
        header{end + 1} = [name '[' unit ']']; %#ok<AGROW>
    end
end
end
