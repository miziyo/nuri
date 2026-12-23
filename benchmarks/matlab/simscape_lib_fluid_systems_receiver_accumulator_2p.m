function model = simscape_lib_fluid_systems_receiver_accumulator_2p(output_folder, name)
% 작업 504d (lib_fluid_systems): Receiver Accumulator (2P) 시험 모델 RA1, RA2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_receiver_accumulator_2p()          -> benchmarks/data/simscape_lib_fluid_systems_receiver_accumulator_2p_*.csv
%       model = simscape_lib_fluid_systems_receiver_accumulator_2p([], name) -> 모델만 만든다.
%   물성: Nuri 2P 기본 물 표 (two_phase_basic_models.m). 저장조, 원천, 조임의 포트 면적은 모두 0.01 m^2다.
%   탱크: 부피 0.1 m^3, 단면적 0.05 m^2, 시작 0.2 MPa 포화. 나머지는 기본값이다.
%   RA1 (액체 유입, 가열): 저장조 (1 MPa, 350 K) → 질량 유량 원천 0.05 + 0.03 sin(2π 0.2 t) kg/s → AL.
%     AV → 유량 센서 → 고정 국부 조임 (면적 2e-5 m^2) → 저장조 (101325 Pa, 과열 5 K). 벽 450 K, 시작 액체 부피 분율 0.5.
%   RA2 (증기 유입, 냉각, 액체가 문턱 아래로 줄어듦): 저장조 (1 MPa, 과열 20 K) → 질량 유량 원천 0.02 + 0.01 sin(2π 0.2 t) kg/s → AV.
%     BL → 유량 센서 → 고정 국부 조임 (면적 4e-5 m^2) → 저장조 (101325 Pa, 과열 5 K). 벽 380 K, 시작 액체 부피 분율 0.08.
%     열전달 계수 액체 300, 증기 50 W/(m^2 K), 상변화 시간 상수 0.5 s.
%   출력: 조임 쪽 포트의 압력 [Pa]과 온도 [K], 액체 부피 분율 L, 조임 유량 (탱크 → 저장조) [kg/s].
% 포트 (PC에서 확인): 탱크 LConn [AV AL H], RConn [BV BL L]. 유량 원천 (제어) LConn [A M], RConn [B].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-10, MaxStep 0.01 s. 출력 시각은 linspace(0, 20, 201).
% 식은 docs/reports/504d-receiver-accumulator-2p-probe.md에 있다.

names = {'RA1', 'RA2'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_receiver_accumulator_2p_' names{n} '.csv']), 'w');
    fprintf(file_id, 't_s,y1,y2,y3,y4\n');
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
F = 'fl_lib/Two-Phase Fluid/';
num = @(value) num2str(value, 17);
model = ['lib_fluid_systems_receiver_accumulator_2p_' name];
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
spec = @(kind) ['foundation.enum.ReservoirEnergySpec2P.' kind];

tank = {'volume', '0.1', 'tank_area', '0.05', 'p_init', num(2e5), 'p_init_unit', 'Pa'};
if strcmp(name, 'RA1')
    tank = [tank, {'V_frac_liq_init', '0.5'}];
    wall_temperature = 450;
    flow = [0.03 0.05];
    source_energy = {'energy_spec', spec('Temperature'), 'reservoir_temperature', '350', 'reservoir_temperature_unit', 'K'};
    restriction_area = 2e-5;
else
    tank = [tank, {'V_frac_liq_init', '0.08', 'hc_liq', '300', 'hc_vap', '50', 'tau_vap_cond', '0.5'}];
    wall_temperature = 380;
    flow = [0.01 0.02];
    source_energy = {'energy_spec', spec('Superheating'), 'reservoir_superheating', '20', 'reservoir_superheating_unit', 'deltaK'};
    restriction_area = 4e-5;
end
add_block('SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P)', at('tank'));
set_all(at('tank'), tank);
add_block([F 'Utilities/Two-Phase Fluid Properties (2P)'], at('fluid'));
basic = two_phase_basic_models('P1');
set_all(at('fluid'), basic.blocks{1}.params);
add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', at('wall'), 'temperature', num(wall_temperature), ...
    'temperature_unit', 'K');
add_block([F 'Elements/Reservoir (2P)'], at('supply'));
set_all(at('supply'), [{'pressure_atmospheric', 'false', 'reservoir_pressure', '1e6', 'reservoir_pressure_unit', 'Pa'}, source_energy]);
add_block([F 'Sources/Flow Rate Source (2P)'], at('source'));
set_all(at('source'), {'power_spec', 'foundation.enum.power_spec.none', 'source_type', 'foundation.enum.constant_controlled.controlled'});
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', at('u1'), 'amplitude', num(flow(1)), 'bias', num(flow(2)), ...
    'amplitude_unit', 'kg/s', 'bias_unit', 'kg/s', 'frequency_SI', '0.2', 'frequency_SI_unit', 'Hz', 'phase', '0');
add_block([F 'Sensors/Flow Rate Sensor (2P)'], at('flow'));
add_block([F 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'], at('state'), 'pressure', 'true', ...
    'temperature', 'true', 'internal_energy', 'false');
add_block([F 'Elements/Local Restriction (2P)'], at('restriction'));
set_all(at('restriction'), {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', ...
    num(restriction_area), 'restriction_area_unit', 'm^2'});
add_block([F 'Elements/Reservoir (2P)'], at('outlet'));
set_all(at('outlet'), {'pressure_atmospheric', 'true', 'energy_spec', spec('Superheating'), 'reservoir_superheating', '5', ...
    'reservoir_superheating_unit', 'deltaK'});
add_block('nesl_utility/Solver Configuration', at('solver'));

t = ports('tank'); fluid = ports('fluid'); wall = ports('wall'); supply = ports('supply'); source = ports('source');
u1 = ports('u1'); flow_sensor = ports('flow'); state = ports('state'); restriction = ports('restriction');
outlet = ports('outlet'); solver = ports('solver');
if strcmp(name, 'RA1')
    inlet_port = t.LConn(2);     % AL
    outlet_port = t.LConn(1);    % AV
else
    inlet_port = t.LConn(1);     % AV
    outlet_port = t.RConn(2);    % BL
end
wire(wall.LConn(1), t.LConn(3));
wire(fluid.RConn(1), supply.LConn(1));
wire(solver.RConn(1), supply.LConn(1));
wire(supply.LConn(1), source.LConn(1));
wire(u1.RConn(1), source.LConn(2));
wire(source.RConn(1), inlet_port);
wire(flow_sensor.LConn(1), outlet_port);
wire(state.LConn(1), outlet_port);
wire(flow_sensor.RConn(1), restriction.LConn(1));
wire(restriction.RConn(1), outlet.LConn(1));
add_output(model, state.RConn(1), 1, 'Pa');
add_output(model, state.RConn(2), 2, 'K');
add_output(model, t.RConn(3), 3, '1');
add_output(model, flow_sensor.RConn(2), 4, 'kg/s');
set_param(model, 'StopTime', '20', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-10', 'MaxStep', '0.01', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 20, 201)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function set_all(block, params)
for k = 1:2:numel(params)
    set_param(block, params{k}, params{k + 1});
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
