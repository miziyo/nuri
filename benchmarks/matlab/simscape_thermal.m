function model = simscape_thermal(output_folder, build_name)
% 작업 023: Simscape Foundation 열 블록 15개의 작은 모델을 Simscape로 풀어 CSV로 쓴다 (교차 확인용 기준).
% 사용: simscape_thermal()              -> benchmarks/data/simscape_thermal_<이름>.csv
%       simscape_thermal(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_thermal([], 'H1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (온도 [K], 열유량 [W]). "질량"은 Thermal Mass, "주변"은 Temperature Source 절점이다.
%   H1 질량 2 kg, 비열 500 (T0 400) - 대류 (면적 0.5, h 20) - 주변 300 K. 열유량 원천 500 W (A = 기준, B = 질량).
%   H2 질량1 1 kg x 900 (T0 350) - 평판 전도 (k 200, 면적 1e-3, 두께 0.02) - 질량2 3 kg x 400 (T0 300)
%      - 열저항 0.2 K/W - 주변 290 K. 제어 열유량 원천 (입력 100 W, A = 기준, B = 질량1).
%      무한 열저항 (질량1 - 질량2), 완전 단열 (질량2). 보조 출력 = 질량2 온도.
%   H3 제어 온도 원천 (A = 기준, B = 원천 절점, 입력 300 + 0.5 t) - 원통 전도 (안 지름 0.05, 바깥 0.1, 길이 1, k 0.5)
%      - 질량 0.5 kg x 1000 (T0 300). 열유량 센서는 전도 B와 질량 사이 (A = 전도 쪽).
%   H4 질량 1 kg x 500 (T0 800) - 복사 (면적 0.1, 계수 4.536e-8) - 주변 300 K.
%   H5 질량 1 kg x 1000 (T0 500) - 합류 절점 j - 세 갈래 - 주변 300 K: 가변 열저항 R = 0.5 + 0.01 t (R_min 0),
%      가변 대류 (면적 0.2, h = 10 + 0.1 t, h_min 1e-3), 가변 평판 전도 (면적 0.01, 두께 0.05, k = 50 + 0.5 t, k_min 10).
%   H6 질량 1 kg x 200 (T0 1100) - 표 전도 (평판, 면적 0.01, 두께 0.05, Simscape 기본 표) - 주변 300 K.
% 열유량 센서는 따로 적지 않으면 질량(A)과 질량 쪽 소자 사이에 있다. 보조 출력은 따로 적지 않으면
% 온도 센서 차이 모드 (A = 질량, B = 주변 또는 원천 절점).
% 입력 신호: 상수는 Constant, 경사는 Constant -> Integrator (처음 값). Simulink-PS 변환기는 기본값 (필터 없음).
% 출력: 열 1 = t [s], 열 2 = 질량 온도 (절대 온도 센서), 열 3 = 열유량 센서, 열 4 = 보조. 기록 시각 101개.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-10.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = thermal_cases();
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-10', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_thermal_' name '.csv']), 'w');
    fprintf(file_id, 't_s,temperature,heat_flow,aux\n');
    fprintf(file_id, '%.17e,%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function cases = thermal_cases()
cases = {'H1', 300; 'H2', 600; 'H3', 300; 'H4', 600; 'H5', 200; 'H6', 10};
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function connect_ports(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

% 새 모델: 기준, 풀이기 설정, 출력 세 개 (PS-Simulink 변환기 + Out).
function model = new_model(name)
model = ['thermal_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', [model '/Ref']);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
labels = {'temperature', 'heat_flow', 'aux'};
for k = 1:3
    add_block('nesl_utility/PS-Simulink Converter', [model '/out' num2str(k) '_ps']);
    add_block('simulink/Sinks/Out1', [model '/' labels{k}], 'Port', num2str(k));
    connect_ports(model, ports(model, ['out' num2str(k) '_ps']).Outport(1), ports(model, labels{k}).Inport(1));
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function reference = ref(model)
reference = ports(model, 'Ref').LConn(1);
end

% 질량: 한 포트 LConn(1). 처음 온도는 높은 우선순위로 지정한다.
function port = add_mass(model, name, mass_kg, specific_heat, initial_K)
add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', [model '/' name], 'mass', num2str(mass_kg, 17), ...
    'sp_heat', num2str(specific_heat, 17), 'T', num2str(initial_K, 17), 'T_priority', 'High', 'T_specify', 'on');
port = ports(model, name).LConn(1);
end

function port = add_temperature_source(model, name, temperature_K)
add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', [model '/' name], 'temperature', num2str(temperature_K, 17));
port = ports(model, name).LConn(1);
end

% 두 단자 소자와 센서: LConn(1) = A, RConn(1) = B (Simscape 기록으로 확인).
function add_two_port(model, path, name, parameters, a_port, b_port)
add_block(path, [model '/' name], parameters{:});
h = ports(model, name);
connect_ports(model, h.LConn(1), a_port);
connect_ports(model, h.RConn(1), b_port);
end

% 가변 소자: LConn(1) = A, LConn(2) = 신호, RConn(1) = B.
function add_variable_two_port(model, path, name, parameters, a_port, b_port, signal_port)
add_block(path, [model '/' name], parameters{:});
h = ports(model, name);
connect_ports(model, h.LConn(1), a_port);
connect_ports(model, h.LConn(2), signal_port);
connect_ports(model, h.RConn(1), b_port);
end

% 신호 원천: 상수 또는 경사 (처음 값 + 기울기 t). 물리 신호 포트를 돌려준다.
function port = add_signal(model, name, initial_value, slope)
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps']);
if slope == 0
    add_block('simulink/Sources/Constant', [model '/' name], 'Value', num2str(initial_value, 17));
    connect_ports(model, ports(model, name).Outport(1), ports(model, [name '_ps']).Inport(1));
else
    add_block('simulink/Sources/Constant', [model '/' name '_slope'], 'Value', num2str(slope, 17));
    add_block('simulink/Continuous/Integrator', [model '/' name], 'InitialCondition', num2str(initial_value, 17));
    connect_ports(model, ports(model, [name '_slope']).Outport(1), ports(model, name).Inport(1));
    connect_ports(model, ports(model, name).Outport(1), ports(model, [name '_ps']).Inport(1));
end
port = ports(model, [name '_ps']).RConn(1);
end

% 원천 세 개(열유량, 제어 열유량, 제어 온도)는 LConn(1) = B, 다른 열 포트 = A다 (Simscape 기록의 A.T로 확인, 2026-11-29).
% 열유량 원천의 양의 값은 A에서 원천을 지나 B로 흐른다 (B 절점이 열을 받는다). 제어 온도 원천은 T_B − T_A = 신호.
% 제어 원천: LConn(1) = B, RConn(1) = 신호, RConn(2) = A.
% 온도 센서 차이 모드: LConn(1) = A, RConn(1) = B, RConn(2) = 신호. 절대 모드: LConn(1) = A, RConn(1) = 신호.
function add_controlled_source(model, path, name, a_port, b_port, signal_port)
add_block(path, [model '/' name]);
h = ports(model, name);
connect_ports(model, h.LConn(1), b_port);
connect_ports(model, h.RConn(1), signal_port);
connect_ports(model, h.RConn(2), a_port);
end

% 열유량 센서: LConn(1) = A, RConn(1) = 신호, RConn(2) = B (add_line 영역 검사로 확인, 2026-11-29).
function add_heat_flow_sensor(model, a_port, b_port)
add_block('fl_lib/Thermal/Thermal Sensors/Heat Flow Rate Sensor', [model '/HeatFlowSensor']);
h = ports(model, 'HeatFlowSensor');
connect_ports(model, h.LConn(1), a_port);
connect_ports(model, h.RConn(1), ports(model, 'out2_ps').LConn(1));
connect_ports(model, h.RConn(2), b_port);
end

function add_absolute_temperature_sensor(model, name, a_port, output_number)
add_block('fl_lib/Thermal/Thermal Sensors/Temperature Sensor', [model '/' name], ...
    'temperature_measure', 'foundation.enum.MeasurementReference.absolute');
h = ports(model, name);
connect_ports(model, h.LConn(1), a_port);
connect_ports(model, h.RConn(1), ports(model, ['out' num2str(output_number) '_ps']).LConn(1));
end

function add_difference_temperature_sensor(model, a_port, b_port)
add_block('fl_lib/Thermal/Thermal Sensors/Temperature Sensor', [model '/DiffSensor']);
h = ports(model, 'DiffSensor');
connect_ports(model, h.LConn(1), a_port);
connect_ports(model, h.RConn(1), b_port);
connect_ports(model, h.RConn(2), ports(model, 'out3_ps').LConn(1));
end

function model = build_case(name)
E = 'fl_lib/Thermal/Thermal Elements/';
S = 'fl_lib/Thermal/Thermal Sources/';
model = new_model(name);
switch name
    case 'H1'
        mass = add_mass(model, 'M', 2, 500, 400);
        ambient = add_temperature_source(model, 'Amb', 300);
        add_block([S 'Heat Flow Rate Source'], [model '/Heater'], 'heat_flow', '500');
        connect_ports(model, ports(model, 'Heater').LConn(1), mass);
        connect_ports(model, ports(model, 'Heater').RConn(1), ref(model));
        add_block([E 'Convective Heat Transfer'], [model '/Conv'], 'area', '0.5', 'heat_tr_coeff', '20');
        add_heat_flow_sensor(model, mass, ports(model, 'Conv').LConn(1));
        connect_ports(model, ports(model, 'Conv').RConn(1), ambient);
        add_absolute_temperature_sensor(model, 'TempSensor', mass, 1);
        add_difference_temperature_sensor(model, mass, ambient);
    case 'H2'
        mass1 = add_mass(model, 'M1', 1, 900, 350);
        mass2 = add_mass(model, 'M2', 3, 400, 300);
        ambient = add_temperature_source(model, 'Amb', 290);
        add_block([E 'Conductive Heat Transfer'], [model '/Cond'], 'th_cond', '200', 'area', '1e-3', 'thickness', '0.02');
        add_heat_flow_sensor(model, mass1, ports(model, 'Cond').LConn(1));
        connect_ports(model, ports(model, 'Cond').RConn(1), mass2);
        add_two_port(model, [E 'Thermal Resistance'], 'Res', {'resistance', '0.2'}, mass2, ambient);
        add_two_port(model, [E 'Infinite Thermal Resistance'], 'Inf', {}, mass1, mass2);
        add_block([E 'Perfect Insulator'], [model '/Ins']);
        connect_ports(model, ports(model, 'Ins').LConn(1), mass2);
        heater = add_signal(model, 'Q_in', 100, 0);
        add_controlled_source(model, [S 'Controlled Heat Flow Rate Source'], 'Heater', ref(model), mass1, heater);
        add_absolute_temperature_sensor(model, 'TempSensor', mass1, 1);
        add_absolute_temperature_sensor(model, 'TempSensor2', mass2, 3);
    case 'H3'
        mass = add_mass(model, 'M', 0.5, 1000, 300);
        source_signal = add_signal(model, 'T_in', 300, 0.5);
        add_block([S 'Controlled Temperature Source'], [model '/Src']);
        h = ports(model, 'Src');
        connect_ports(model, h.RConn(2), ref(model));
        connect_ports(model, h.RConn(1), source_signal);
        source_node = h.LConn(1);
        add_block([E 'Conductive Heat Transfer'], [model '/Cond'], 'wall_geometry', ...
            'foundation.enum.ConductionWallGeometry.Cylindrical', 'd_in', '0.05', 'd_out', '0.1', 'L', '1', 'th_cond', '0.5');
        connect_ports(model, ports(model, 'Cond').LConn(1), source_node);
        add_heat_flow_sensor(model, ports(model, 'Cond').RConn(1), mass);
        add_absolute_temperature_sensor(model, 'TempSensor', mass, 1);
        add_difference_temperature_sensor(model, source_node, mass);
    case 'H4'
        mass = add_mass(model, 'M', 1, 500, 800);
        ambient = add_temperature_source(model, 'Amb', 300);
        add_block([E 'Radiative Heat Transfer'], [model '/Rad'], 'area', '0.1', 'rad_tr_coeff', '4.536e-8');
        add_heat_flow_sensor(model, mass, ports(model, 'Rad').LConn(1));
        connect_ports(model, ports(model, 'Rad').RConn(1), ambient);
        add_absolute_temperature_sensor(model, 'TempSensor', mass, 1);
        add_difference_temperature_sensor(model, mass, ambient);
    case 'H5'
        mass = add_mass(model, 'M', 1, 1000, 500);
        ambient = add_temperature_source(model, 'Amb', 300);
        add_block([E 'Thermal Resistance'], [model '/Join'], 'resistance', '0');
        add_heat_flow_sensor(model, mass, ports(model, 'Join').LConn(1));
        junction = ports(model, 'Join').RConn(1);
        resistance_signal = add_signal(model, 'R_in', 0.5, 0.01);
        add_variable_two_port(model, [E 'Variable Thermal Resistance'], 'VarRes', {'R_min', '0'}, ...
            junction, ambient, resistance_signal);
        coefficient_signal = add_signal(model, 'h_in', 10, 0.1);
        add_variable_two_port(model, [E 'Convective Heat Transfer'], 'VarConv', {'thermal_type', ...
            'foundation.enum.constant_variable.variable', 'area', '0.2', 'min_heat_tr_coeff', '1e-3'}, ...
            junction, ambient, coefficient_signal);
        conductivity_signal = add_signal(model, 'k_in', 50, 0.5);
        add_variable_two_port(model, [E 'Conductive Heat Transfer'], 'VarCond', {'thermal_type', ...
            'foundation.enum.ConstantVariableTabulated.Variable', 'area', '0.01', 'thickness', '0.05', ...
            'th_cond_min', '10'}, junction, ambient, conductivity_signal);
        add_absolute_temperature_sensor(model, 'TempSensor', mass, 1);
        add_difference_temperature_sensor(model, mass, ambient);
    case 'H6'
        mass = add_mass(model, 'M', 1, 200, 1100);
        ambient = add_temperature_source(model, 'Amb', 300);
        add_block([E 'Conductive Heat Transfer'], [model '/Cond'], 'thermal_type', ...
            'foundation.enum.ConstantVariableTabulated.Tabulated', 'area', '0.01', 'thickness', '0.05');
        add_heat_flow_sensor(model, mass, ports(model, 'Cond').LConn(1));
        connect_ports(model, ports(model, 'Cond').RConn(1), ambient);
        add_absolute_temperature_sensor(model, 'TempSensor', mass, 1);
        add_difference_temperature_sensor(model, mass, ambient);
    otherwise
        error('unknown thermal case %s', name);
end
% 풀이기 설정은 질량 절점에 잇는다 (H4~H6에는 기준 블록에 이어진 소자가 없다).
connect_ports(model, ports(model, 'Solver').RConn(1), ports(model, first_mass(name)).LConn(1));
end

function name = first_mass(case_name)
if strcmp(case_name, 'H2')
    name = 'M1';
else
    name = 'M';
end
end
