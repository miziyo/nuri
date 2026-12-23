function results = simscape_lib_fluid_systems_centrifugal_pump_probe(output_folder, case_names)
% 작업 503e (lib_fluid_systems): Centrifugal Pump (IL), (TL)의 정상 특성을 격자 점에서 잰다 (블랙박스 탐침).
% 회로: 저장조 — 펌프 A, 펌프 B — 질량 유량 원천 — 같은 압력의 저장조. 축 R은 이상 각속도 원천이 강제하고 C와 케이스는 바닥이다.
% 각속도 [rad/s]와 질량 유량 [kg/s]을 1 s마다 계단으로 바꾸고 각 계단의 가운데 (t = k + 0.5 s)에서 기록한다.
% 사용: simscape_lib_fluid_systems_centrifugal_pump_probe()                 -> benchmarks/data/에 경우마다 CSV를 쓴다.
%       results = simscape_lib_fluid_systems_centrifugal_pump_probe([], names) -> 고른 경우만 풀고 CSV를 쓰지 않는다.
% 포트 (R2026a에서 확인): IL 펌프 LConn [B], RConn [R C A]. TL 펌프 LConn [A B], RConn [R C].
% CSV 열은 강제한 각속도, 질량 유량과 펌프의 simlog 변수 전부다. 머리글의 []가 단위다.
% 맞춘 식 (R2026a 기록과 상대 차이 1e-13 미만, 회전 방향 양). q = mdot/rho_A, r = 지름 비율, w_r = 기준 각속도, g = 9.81 m/s^2.
%   Analytical, 1-D 표: w_s = (w + sqrt(w^2 + (f w_r)^2))/2, f = 문턱 비율. Q = q/r^3 * w_r/w_s.
%     dp = rho_A g H(Q) r^2 (w_s/w_r)^2, tau = P(Q)/w_r * r^5 * w sqrt(w^2 + (0.1 f w_r)^2)/w_r^2 (1-D 표는 rho_A/rho_ref를 곱한다).
%   2-D 표: Q = q/r^3, k = min(w/w_min, 1). dp = rho_A g H(Q, max(w, w_min)) max(k, 0) r^2,
%     tau = [표 P/w](Q, max(w, w_min)) k r^5 rho_A/rho_ref. 문턱 비율은 쓰지 않는다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = probe_cases();
if nargin >= 2 && ~isempty(case_names)
    cases = cases(ismember({cases.name}, case_names));
end
results = struct();
for n = 1:numel(cases)
    results.(cases(n).name) = run_case(cases(n));
    if nargin < 2
        write_csv(fullfile(output_folder, ['simscape_lib_fluid_systems_centrifugal_pump_probe_' cases(n).name '.csv']), ...
            results.(cases(n).name));
    end
end
end

function cases = probe_cases()
rpm = pi / 30;
lpm = 1e-3 / 60;
speed_ratios = [-0.5 0 0.005 0.01 0.02 0.5 1 1.2];
flow_ratios = [-0.2 0 0.3 0.6 1 1.3];
analytic = struct('spec', 1, 'omega_ref', 1770 * rpm, 'q_max', 80 * lpm);
table_1d = struct('spec', 2, 'omega_ref', 3500 * rpm, 'q_max', 83.33 * lpm);
table_2d = struct('spec', 3, 'omega_ref', 3500 * rpm, 'q_max', 60 * lpm);
cases = struct('name', {}, 'medium', {}, 'pump', {}, 'params', {}, 'fluid', {}, 'pressure', {}, 'omega', {}, 'mdot', {});
grid_of = @(set) deal_grid(speed_ratios * set.omega_ref, flow_ratios * set.q_max);
water = {};
oil = {'rho_L_atm', '870', 'beta_L_atm', '1.5e9', 'beta_L_atm_unit', 'Pa', 'nu_atm', '2e-5', 'nu_atm_unit', 'm^2/s', 'air_fraction', '0'};
ratio = {'diameter_ratio', '1.1'};
[w, q] = grid_of(analytic);
cases(end + 1) = make_case('IL_nominal_water', 'IL', analytic, {}, water, 2e6, w, q);
cases(end + 1) = make_case('IL_nominal_oil', 'IL', analytic, {}, oil, 2e6, w, q);
cases(end + 1) = make_case('IL_nominal_ratio', 'IL', analytic, ratio, oil, 2e6, w, q);
[w, q] = grid_of(table_1d);
cases(end + 1) = make_case('IL_table1D_water', 'IL', table_1d, {}, water, 2e6, w, q);
cases(end + 1) = make_case('IL_table1D_oil', 'IL', table_1d, {}, oil, 2e6, w, q);
[w, q] = grid_of(table_2d);
cases(end + 1) = make_case('IL_table2D_water', 'IL', table_2d, {}, water, 2e6, w, q);
cases(end + 1) = make_case('IL_table2D_oil', 'IL', table_2d, {}, oil, 2e6, w, q);
% 조밀한 유량 줄: 물, 2 MPa, 각속도 비율마다 유량 비율 −0.2 ~ 1.5 (0.025 간격).
fine = (-0.2:0.025:1.5)';
[w, q] = deal_grid([0.3 1] * analytic.omega_ref, fine * analytic.q_max);
cases(end + 1) = make_case('IL_nominal_scan', 'IL', analytic, {}, water, 2e6, w, q);
% 기본값이 아닌 정격점: 형상 계수의 정의를 가른다.
other = {'capacity_ref_nominal', '30', 'head_ref_nominal', '45', 'power_ref_nominal', '0.6', 'head_ref_max', '55', ...
    'capacity_ref_max', '90', 'omega_threshold_factor', '0.05'};
[w, q] = deal_grid([0.05 1] * analytic.omega_ref, fine * 90 * lpm);
cases(end + 1) = make_case('IL_nominal_other', 'IL', analytic, other, oil, 2e6, w, q);
[w, q] = deal_grid([0.3 1] * table_1d.omega_ref, fine * table_1d.q_max);
cases(end + 1) = make_case('IL_table1D_scan', 'IL', table_1d, {}, water, 2e6, w, q);
[w, q] = deal_grid([0.01 0.3 0.6 0.75 1 1.4] * table_2d.omega_ref, fine * table_2d.q_max);
cases(end + 1) = make_case('IL_table2D_scan', 'IL', table_2d, {}, water, 2e6, w, q);
% 각속도 줄: 유량 비율 0.4에서 0 근처와 표 밖 (−0.05 ~ 1.4).
speeds = [-1 -0.5 -0.1 -0.05 -0.02 -0.01 -0.005 0 0.002 0.005 0.01 0.02 0.05 0.1 0.2 0.4 0.6 0.7 0.8 0.95 1 1.2 1.4];
[w, q] = deal_grid(speeds * table_2d.omega_ref, 0.4 * table_2d.q_max);
cases(end + 1) = make_case('IL_table2D_speed', 'IL', table_2d, {}, water, 2e6, w, q);
[w, q] = deal_grid([-1 0.5 1] * table_2d.omega_ref, [-0.2 0.3 1] * table_2d.q_max);
cases(end + 1) = make_case('IL_table2D_ratio', 'IL', table_2d, ratio, water, 2e6, w, q);
cases(end + 1) = make_case('IL_table2D_negative', 'IL', table_2d, {'mech_orientation', '-1'}, water, 2e6, w, q);
[w, q] = deal_grid([-1 0.5 1] * table_1d.omega_ref, [-0.2 0.3 1] * table_1d.q_max);
cases(end + 1) = make_case('IL_table1D_ratio', 'IL', table_1d, ratio, water, 2e6, w, q);
% 간격이 다른 각속도 표: 유량 외삽 기울기의 평균 가중치를 가른다.
uneven = {'omega_2D_TLU', '[2450, 2600, 3150, 3500]'};
[w, q] = deal_grid([0.35 0.72 0.8 1 1.2] * table_2d.omega_ref, [-0.2 0.1 0.5 1.3] * table_2d.q_max);
cases(end + 1) = make_case('IL_table2D_uneven', 'IL', table_2d, uneven, water, 2e6, w, q);
% 열액체: A 쪽 저장조 293.15 K, B 쪽 저장조 313.15 K.
[w, q] = deal_grid([-0.5 0.01 0.5 1] * analytic.omega_ref, [-0.2 0 0.3 0.6 1.2] * analytic.q_max);
cases(end + 1) = make_case('TL_nominal', 'TL', analytic, {}, water, 2e6, w, q);
[w, q] = deal_grid([-0.5 0.5 1] * table_1d.omega_ref, [-0.2 0 0.3 0.6 1.2] * table_1d.q_max);
cases(end + 1) = make_case('TL_table1D', 'TL', table_1d, {}, water, 2e6, w, q);
[w, q] = deal_grid([-0.5 0.5 0.8 1] * table_2d.omega_ref, [-0.2 0 0.3 0.6 1.2] * table_2d.q_max);
cases(end + 1) = make_case('TL_table2D', 'TL', table_2d, {}, water, 2e6, w, q);
end

function item = make_case(name, medium, pump, params, fluid, pressure, omega, q)
density = 998.21;
if ~isempty(fluid)
    density = str2double(fluid{2});
end
item = struct('name', name, 'medium', medium, 'pump', pump, 'params', {params}, 'fluid', {fluid}, 'pressure', pressure, ...
    'omega', omega, 'mdot', density * q);
end

function [omega, q] = deal_grid(speeds, flows)
[flow_grid, speed_grid] = ndgrid(flows, speeds);
omega = speed_grid(:);
q = flow_grid(:);
end

function data = run_case(item)
% 계단 입력으로 한 번 풀고 계단 가운데 값을 읽는다. data.names와 data.values (행 = 격자 점)를 준다.
model = 'lib_fluid_systems_centrifugal_pump_probe';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
is_liquid_thermal = strcmp(item.medium, 'TL');
add = @(path, name, varargin) add_block(path, [model '/' name], varargin{:});
ports = @(name) get_param([model '/' name], 'PortHandles');
link = @(from, to) add_line(model, from, to);
pressure = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num2str(item.pressure, 17), ...
    'reservoir_pressure_unit', 'Pa'};
if is_liquid_thermal
    library = 'fl_lib/Thermal Liquid/';
    suffix = ' (TL)';
    pump_path = sprintf('SimscapeFluids_lib/Thermal Liquid/Pumps & Motors/Centrifugal Pump\n(TL)');
    temperature = @(value) {'reservoir_temperature', num2str(value, 17), 'reservoir_temperature_unit', 'K'};
    inlet = [pressure, temperature(293.15)];
    outlet = [pressure, temperature(313.15)];
else
    library = 'fl_lib/Isothermal Liquid/';
    suffix = ' (IL)';
    pump_path = sprintf('SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Centrifugal Pump\n(IL)');
    inlet = pressure;
    outlet = pressure;
    add([library 'Utilities/Isothermal Liquid Properties (IL)'], 'fluid', item.fluid{:});
end
add(pump_path, 'pump', 'pump_parameterization', num2str(item.pump.spec), item.params{:});
add([library 'Elements/Reservoir' suffix], 'low', inlet{:});
add([library 'Elements/Reservoir' suffix], 'high', outlet{:});
add([library 'Sources/Flow Rate Source' newline strtrim(suffix)], 'flow');
add('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', 'speed');
add('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', 'ground');
add('nesl_utility/Solver Configuration', 'solver');
pump = ports('pump');
if is_liquid_thermal
    [port_a, port_b, port_r, port_c] = deal(pump.LConn(1), pump.LConn(2), pump.RConn(1), pump.RConn(2));
else
    [port_a, port_b, port_r, port_c] = deal(pump.RConn(3), pump.LConn(1), pump.RConn(1), pump.RConn(2));
end
point_count = numel(item.omega);
add_step_input(model, 'w', 'rad/s', item.omega);
add_step_input(model, 'm', 'kg/s', item.mdot);
flow = ports('flow');
speed = ports('speed');
ground = ports('ground');
low = ports('low');
high = ports('high');
solver = ports('solver');
speed_input = ports('w_ps');
flow_input = ports('m_ps');
link(low.LConn(1), port_a);
link(port_b, flow.LConn(1));       % 질량 유량 원천: LConn [A 신호], RConn [B].
link(flow.RConn(1), high.LConn(1));
link(flow_input.RConn(1), flow.LConn(2));
link(speed_input.RConn(1), speed.RConn(1));
link(speed.LConn(1), port_r);
link(speed.RConn(2), ground.LConn(1));
link(port_c, ground.LConn(1));
link(solver.RConn(1), ground.LConn(1));
if ~is_liquid_thermal
    fluid = ports('fluid');
    link(fluid.RConn(1), port_a);
end
sample_times = sprintf('(0:%d) + 0.5', point_count - 1);
set_param(model, 'StopTime', num2str(point_count), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', ...
    'MaxStep', '0.25', 'OutputOption', 'AdditionalOutputTimes', 'OutputTimes', sample_times, ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
out = sim(model, 'TimeOut', 600);
root = out.simlog.pump;
names = {};
values = zeros(point_count, 0);
children = root.childIds;
for k = 1:numel(children)
    child = root.child(children{k});
    if child.numChildren > 0
        inner = child.childIds;
        for j = 1:numel(inner)
            [names, values] = read_series(names, values, [children{k} '_' inner{j}], child.child(inner{j}).series, point_count);
        end
    else
        [names, values] = read_series(names, values, children{k}, child.series, point_count);
    end
end
close_system(model, 0);
data = struct('names', {[{'omega_set_rad_s', 'mdot_set_kg_s'}, names]}, 'values', [item.omega, item.mdot, values]);
end

function [names, values] = read_series(names, values, name, series, point_count)
% 압력은 Pa, 일률은 W로 바꾼다. 나머지는 기록한 단위 그대로다. 머리글에 단위를 붙인다.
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
times = series.time;
picked = zeros(point_count, 1);
for k = 1:point_count
    [~, index] = min(abs(times - (k - 0.5)));
    picked(k) = samples(index);
end
names{end + 1} = [name '_[' unit ']'];
values(:, end + 1) = picked;
end

function add_step_input(model, name, unit, points)
% 1 s 간격의 계단 신호 (보간 없음)를 만들어 물리 신호로 바꾼다.
samples = [(0:numel(points))', [points(:); points(end)]];
add_block('simulink/Sources/From Workspace', [model '/' name], 'VariableName', mat2str(samples, 17), 'SampleTime', '1', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/' name '_ps'], 'Unit', unit);
source = get_param([model '/' name], 'PortHandles');
converter = get_param([model '/' name '_ps'], 'PortHandles');
add_line(model, source.Outport(1), converter.Inport(1));
end

function write_csv(path, data)
file_id = fopen(path, 'w');
fprintf(file_id, '%s\n', strjoin(data.names, ','));
fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data.values, 2)), ',') '\n'], data.values');
fclose(file_id);
end
