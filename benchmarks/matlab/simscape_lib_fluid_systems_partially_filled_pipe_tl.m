function model = simscape_lib_fluid_systems_partially_filled_pipe_tl(output_folder, name)
% 작업 501m (lib_fluid_systems): Partially Filled Pipe (TL) 시험 모델 TPF1, TPF2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_partially_filled_pipe_tl()          -> benchmarks/data/simscape_lib_fluid_systems_partially_filled_pipe_tl_*.csv
%       model = simscape_lib_fluid_systems_partially_filled_pipe_tl([], name) -> 모델만 만든다.
%   물성: Nuri 물 표, 섞인 공기 0.5 %. 저장조 면적은 모두 0.01 m^2.
%   A 쪽: 대기 저장조 (313.15 K) n0 ← 유량 센서 (a → n0) ← a = 관 A.
%   B 쪽: 저장조 nb (압력 입력 101325 + 34500 + 17250 sin(πt) Pa, 288.15 K) → 유량 센서 (nb → b) → b = 관 B.
%   관: 기본값 (길이 5, 면적 0.01, D_h 0.1128, 높이 차 5, L_add 1, 거칠기 15e-6), 시작 수위 5 m, 시작 온도 303.15 K.
%   액위 신호 AL: TPF1 = 1 m (잠김), TPF2 = 0.5 sin(πt/2 + π/4) m (잠김 → 드러남 (1.5 s) → 잠김 (3.5 s), 2.48~2.70 s에 넘침).
%   TPF2는 3.5 s에 부분 충전인 채 다시 잠겨 수위 검사 경고가 난다 (시뮬레이션은 계속된다).
%   출력: ṁ_A (a → n0), ṁ_B (nb → b) [kg/s], 관 수위 L [m], b 절점 온도 [K].
%   압력은 IL판 PF2의 1.15배다 (물이 기름보다 무거워 같은 압력이면 넘치지 않는다).
% 포트 (PC에서 확인): 관 LConn [AL A], RConn [L B]. 저장조 LConn [A], RConn [P] (압력 입력만 켤 때).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-6, MaxStep 0.001 s. 출력 시각은 linspace(0, 4, 201).
%   흐름이 뒤집히면 b 온도가 뛴다. AbsTol이 1e-13이면 그 순간에 풀이가 멈춘다.
% 식은 docs/reports/501m-partially-filled-pipe-tl-probe.md에 있다.

names = {'TPF1', 'TPF2'};
if nargin >= 2 && ~isempty(name)
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for n = 1:numel(names)
    model = build_model(names{n});
    out = sim(model, 'TimeOut', 600);
    if numel(out.tout) ~= 201
        error('기록이 %d줄이다. 201줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_partially_filled_pipe_tl_' names{n} '.csv']), 'w');
    fprintf(file_id, 't_s,y1,y2,y3,y4\n');
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
TL = 'fl_lib/Thermal Liquid/';
num = @(value) num2str(value, 17);
model = ['lib_fluid_systems_partially_filled_pipe_tl_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
at = @(block) [model '/' block];
ports = @(block) get_param(at(block), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');

add_block([TL 'Utilities/Thermal Liquid Settings (TL)'], at('fluid'));
settings = water_settings(0.005);
for k = 1:2:numel(settings)
    set_param(at('fluid'), settings{k}, settings{k + 1});
end
add_block([TL 'Elements/Reservoir (TL)'], at('tank_a'), 'reservoir_temperature', num(313.15), ...
    'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2');
add_block([TL 'Elements/Reservoir (TL)'], at('tank_b'), 'reservoir_temperature', num(288.15), ...
    'reservoir_temperature_unit', 'K', 'area', num(0.01), 'area_unit', 'm^2');
set_param(at('tank_b'), 'pressure_input', 'true');
add_block([TL 'Sensors/Flow Rate Sensor (TL)'], at('flow_a'), 'energy_flow_measure', 'false');
add_block([TL 'Sensors/Flow Rate Sensor (TL)'], at('flow_b'), 'energy_flow_measure', 'false');
add_block([TL 'Sensors/Pressure & Temperature Sensor (TL)'], at('state_b'), 'temperature', 'true');
add_block('SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Partially Filled Pipe (TL)', at('pipe'), ...
    'level_init', num(5), 'level_init_unit', 'm', 'T0', num(303.15), 'T0_unit', 'K');
add_block('nesl_utility/Solver Configuration', at('solver'));
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', at('u1'), 'amplitude', num(17250), 'bias', num(101325 + 34500), ...
    'amplitude_unit', 'Pa', 'bias_unit', 'Pa', 'frequency_SI', '0.5', 'frequency_SI_unit', 'Hz', 'phase', '0');
if strcmp(name, 'TPF1')
    add_block('fl_lib/Physical Signals/Sources/PS Constant', at('u2'), 'constant', num(1), 'constant_unit', 'm');
else
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', at('u2'), 'amplitude', num(0.5), 'bias', '0', ...
        'amplitude_unit', 'm', 'bias_unit', 'm', 'frequency_SI', '0.25', 'frequency_SI_unit', 'Hz', 'phase', num(pi / 4));
end

fluid = ports('fluid'); solver = ports('solver'); tank_a = ports('tank_a'); tank_b = ports('tank_b'); pipe = ports('pipe');
flow_a = ports('flow_a'); flow_b = ports('flow_b'); state_b = ports('state_b'); u1 = ports('u1'); u2 = ports('u2');
expect(at('tank_b'), tank_b, 1, 1);
expect(at('flow_a'), flow_a, 1, 2);
wire(fluid.RConn(1), tank_a.LConn(1));
wire(solver.RConn(1), tank_a.LConn(1));
[flow_a_out, flow_a_signal] = sensor_ports(model, flow_a, tank_a.LConn(1));
wire(flow_a.LConn(1), pipe.LConn(2));
wire(flow_a_out, tank_a.LConn(1));
[flow_b_out, flow_b_signal] = sensor_ports(model, flow_b, tank_a.LConn(1));
wire(tank_b.LConn(1), flow_b.LConn(1));
wire(flow_b_out, pipe.RConn(2));
wire(state_b.LConn(1), pipe.RConn(2));
wire(u1.RConn(1), tank_b.RConn(1));
wire(u2.RConn(1), pipe.LConn(1));
add_output(model, flow_a_signal, 1, 'kg/s');
add_output(model, flow_b_signal, 2, 'kg/s');
add_output(model, pipe.RConn(1), 3, 'm');
add_output(model, state_b.RConn(end), 4, 'K');
set_param(model, 'StopTime', '4', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-6', 'MaxStep', '0.001', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 4, 201)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function expect(block, ports, left, right)
if numel(ports.LConn) ~= left || numel(ports.RConn) ~= right
    error('%s: 포트가 LConn %d, RConn %d개다. %d, %d개를 예상했다.', block, numel(ports.LConn), numel(ports.RConn), left, right);
end
end

function [conserving, signal] = sensor_ports(model, ports, liquid)
% 유량 센서의 RConn에서 액체 포트와 신호 포트를 연결 시험으로 가른다.
conserving = [];
signal = [];
for handle = ports.RConn
    try
        line = add_line(model, handle, liquid);
        delete_line(line);
        conserving = handle;
    catch
        signal = handle;
    end
end
end

function add_output(model, handle, index, unit)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter, 'Unit', unit);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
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
