function simscape_lib_fluid_systems_tl_pipe_501k_probe(varargin)
% 작업 501k (lib_fluid_systems): Simscape Fluids Pipe (TL)의 남은 선택지 (열전달, 유연한 벽, 압축성 없음, 관성)의 탐침.
% 사용: simscape_lib_fluid_systems_tl_pipe_501k_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_tl_pipe_501k_probe_*.csv
%       simscape_lib_fluid_systems_tl_pipe_501k_probe('save', 폴더, 이름, 매개변수, signals, time, options)
%         -> 회로를 풀고 관의 기록을 csv로 쓴다 (동적 시험 스크립트가 쓴다)
% 회로: 저장조 A (압력, 온도) - Pipe (TL) - 저장조 B, 열 포트에 온도 원천. 압력은 절대 압력이다.
% 물성은 Nuri 물 표 (thermal_liquid_water_iapws.csv), 섞인 공기 0이다. 저장조 포트 넓이는 1e-4 m^2이다.
% 열 이름은 관의 내부 변수 이름과 SI 단위다. 분할이 여럿이면 segment1., segment2., ...이다.
if nargin > 0 && strcmp(varargin{1}, 'save')
    save_case(varargin{2:end});
    return
end
folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if nargin > 0
    folder = varargin{1};
end
warning('off', 'all');
probe_heat(folder);
probe_wall(folder);
probe_inertia(folder);
probe_incompressible(folder);
probe_shapes(folder);
end

function value = choice(kind, name)
value = ['fluids.thermal_liquid.pipes_fittings.enum.' kind '.' name];
end

function parameters = base_pipe()
% 길이 4 m, 단면적 1e-4 m^2, 수력 지름 0.0113 m. 거칠기는 기본값 (CommercialPipe).
parameters = {'pipe_length', '4', 'cross_section_geometry', choice('CrossSectionGeometry', 'Custom'), 'area', '1e-4', ...
    'Dh', '0.0113', 'p0_vec', '0.25', 'T0_vec', '320'};
end

function probe_heat(folder)
% 유량을 층류에서 난류까지 올리고 벽 온도를 액체 온도 위에서 아래로 내린다.
time = (0:0.01:2)';
s = struct('pa', 2.5e5 + 10.^interp1([0 2], [2.5 6], time), 'pb', 2.5e5, 'ta', 330, 'tb', 330, 'th', interp1([0 1 2], [350 350 300], time));
heat = @(name) {'heat_transfer_spec', choice('HeatTransferSpec', name)};
friction = @(name) {'pressure_loss_spec', choice('PressureLossSpec', name)};
custom = {'roughness_spec', choice('RoughnessSpec', 'Custom'), 'roughness', '5e-5'};
nominal = {'mdot_nominal', '[0.05 0.3]', 'p_diff_nominal', '[0.004 0.05]', 'T_in_nominal', '[300 320]', 'T_out_nominal', '[318 330]', ...
    'T_wall_nominal', '[320 360]'};
save_case(folder, 'probe_heat_dittus_boelter1', [base_pipe(), heat('DittusBoelter'), custom], s, time);
save_case(folder, 'probe_heat_dittus_boelter2', [base_pipe(), heat('DittusBoelter'), {'a_coeff', '0.03', 'b_Re_power', '0.75', ...
    'c_Pr_power', '0.3', 'Nu_lam', '4.4', 'Re_lam', '1500', 'Re_tur', '6000', 'shape_factor', '50'}], s, time);
save_case(folder, 'probe_heat_colburn1', [base_pipe(), heat('TabulatedColburn')], s, time);
save_case(folder, 'probe_heat_colburn2', [base_pipe(), heat('TabulatedColburn'), {'Re_Colburn_TLU', '[200 1000 5000 20000]', ...
    'Colburn_factor_TLU', '[.03 .01 .006 .003]'}], s, time);
save_case(folder, 'probe_heat_nusselt1', [base_pipe(), heat('TabulatedNusselt')], s, time);
save_case(folder, 'probe_heat_nusselt2', [base_pipe(), heat('TabulatedNusselt'), {'Re_Nu_TLU', '[100 1000 20000]', 'Pr_Nu_TLU', ...
    '[2.5 3.0 3.4]', 'Nu_TLU', '[4 5 6; 8 10 13; 100 130 150]'}], s, time);
save_case(folder, 'probe_heat_nominal1', [base_pipe(), heat('Nominal')], s, time);
save_case(folder, 'probe_heat_nominal2', [base_pipe(), heat('Nominal'), nominal, custom], s, time);
save_case(folder, 'probe_heat_gnielinski1', [base_pipe(), heat('Gnielinski'), custom], s, time);
% 공칭 마찰은 시작 유량이 0이면 풀이가 멈춘다. 시작 압력을 두 저장조 압력 사이에 둔다.
s.pa = 2.5e5 + 10.^interp1([0 2], [4 6], time);
save_case(folder, 'probe_heat_nominal3', [base_pipe(), heat('Nominal'), friction('Nominal'), nominal, {'p0_vec', '0.255'}], s, time);
% 마찰 방식이 공칭, 표이면 Gnielinski의 거칠기가 바뀐다.
save_case(folder, 'probe_heat_gnielinski2', [base_pipe(), heat('Gnielinski'), friction('Nominal'), nominal, custom, {'p0_vec', '0.255'}], s, time);
save_case(folder, 'probe_heat_gnielinski3', [base_pipe(), heat('Gnielinski'), friction('Tabulated'), custom], s, time);
end

function probe_wall(folder)
time = (0:0.005:1)';
ramp = @(t, v) interp1(t, v, time);
s = struct('pa', ramp([0 0.5 1], [2.6e5 8e6 3e5]), 'pb', ramp([0 0.5 1], [2.5e5 6e6 2.2e5]), 'ta', 330, 'tb', 310, 'th', ramp([0 1], [350 300]));
low = s;
low.pa = ramp([0 1], [2.6e5 1.3e5]);
low.pb = ramp([0 1], [2.5e5 5e4]);
flexible = [base_pipe(), {'wall_spec', choice('wall_spec', 'flexible')}];
wall = @(name) {'vol_expansion_spec', choice('VolumeExpansionSpec', name)};
thermal = {'thermal_expansion', 'true', 'alpha_L_wall', '2000', 'wall_time_constant', '0.05'};
soft = {'wall_thickness', '0.001', 'elastic_modulus', '0.5'};
multilinear = [soft, {'material_behavior_spec', choice('PipeMaterialBehavior', 'Multilinear'), 'stress_TLU', '[5 12 20]', ...
    'strain_TLU', '[0.01 0.04 0.1]'}];
save_case(folder, 'probe_wall_area1', [flexible, wall('Area'), thermal, {'area_pressure_gain', '2e-6'}], s, time);
save_case(folder, 'probe_wall_area_table1', [flexible, wall('AreaTLU')], low, time);     % 표의 첫 압력 (0.1 MPa) 아래로 내려간다
save_case(folder, 'probe_wall_area_table2', [flexible, wall('AreaTLU'), {'static_pressure_TLU', '[0.05 2 5]', 'area_pressure_gain_TLU', ...
    '[1e-6 5e-6 2e-5]'}], s, time);
save_case(folder, 'probe_wall_area_table3', [flexible, wall('AreaTLU'), thermal], s, time);
save_case(folder, 'probe_wall_diameter1', [flexible, wall('Diameter'), thermal, {'diameter_pressure_gain', '1e-4'}], s, time);
save_case(folder, 'probe_wall_linear1', [flexible, wall('Material'), thermal, soft], s, time);
save_case(folder, 'probe_wall_multilinear1', [flexible, wall('Material'), multilinear], s, time);
save_case(folder, 'probe_wall_multilinear2', [flexible, wall('Material'), multilinear, thermal], s, time);
% 공칭 마찰과 공칭 열전달은 벽이 움직이면 단면적에 따라 바뀐다. 수력 지름은 0.02 m이다.
s = struct('pa', 6e5 + 1e6 * time, 'pb', 2.5e5, 'ta', 330, 'tb', 330, 'th', 350);
save_case(folder, 'probe_wall_nominal1', [flexible, wall('Area'), {'Dh', '0.02', 'p0_vec', '0.4', 'area_pressure_gain', '2e-6', ...
    'wall_time_constant', '0.05', 'heat_transfer_spec', choice('HeatTransferSpec', 'Nominal'), 'pressure_loss_spec', ...
    choice('PressureLossSpec', 'Nominal'), 'mdot_nominal', '[0.05 0.3]', 'p_diff_nominal', '[0.004 0.05]'}], s, time);
end

function probe_inertia(folder)
time = (0:0.005:1)';
ramp = @(t, v) interp1(t, v, time);
s = struct('pa', ramp([0 0.5 1], [2.6e5 8e6 3e5]), 'pb', ramp([0 0.5 1], [2.5e5 6e6 2.2e5]), 'ta', 330, 'tb', 310, 'th', ramp([0 1], [350 300]));
inertia = [base_pipe(), {'inertia', 'true', 'mdot0', '0.05'}];
flexible = {'wall_spec', choice('wall_spec', 'flexible')};
save_case(folder, 'probe_inertia1', [inertia, {'elevation_gain', '3'}], s, time);
save_case(folder, 'probe_inertia2', [inertia, flexible, {'vol_expansion_spec', choice('VolumeExpansionSpec', 'Area'), ...
    'area_pressure_gain', '5e-6'}], s, time);
save_case(folder, 'probe_inertia3', [inertia, flexible, {'vol_expansion_spec', choice('VolumeExpansionSpec', 'Diameter'), ...
    'diameter_pressure_gain', '2e-4', 'elevation_gain', '3', 'num_segments', '2'}], s, time);
end

function probe_incompressible(folder)
time = (0:0.005:1)';
wave = 2 * pi * time;
incompressible = [base_pipe(), {'dynamic_compressibility', 'false'}];
s = struct('pa', 2e6 + 1e6 * sin(wave), 'pb', 1.8e6 + 9.5e5 * sin(wave), 'ta', 310, 'tb', 330 + 10 * sin(wave), 'th', 340 + 20 * cos(wave));
save_case(folder, 'probe_incompressible1', [incompressible, {'elevation_gain', '300'}], s, time);      % 정수압의 밀도
s = struct('pa', 2e6, 'pb', 1.9e6, 'ta', 350, 'tb', 350, 'th', 350);
save_case(folder, 'probe_incompressible2', [incompressible, {'T0_vec', '300', 'p0_vec', '3'}], s, time);   % 시작 온도
save_case(folder, 'probe_incompressible3', [incompressible, {'p_nominal', '5', 'T_nominal', '350'}], s, time);   % 공칭 밀도
% 분할 3개, 관성, 유연한 벽을 켜도 결과가 바뀌지 않는지 본다.
save_case(folder, 'probe_incompressible4', [incompressible, {'num_segments', '3', 'inertia', 'true', 'mdot0', '0.05', ...
    'wall_spec', choice('wall_spec', 'flexible'), 'T0_vec', '300'}], s, time);
end

function probe_shapes(folder)
% 단면 모양별 층류 마찰 상수와 층류 Nusselt 수. 한 줄이 한 회로의 끝 시각 값이다.
% 치수 [m] (삼각형의 둘째 값은 꼭지각 [deg]): 1 환형 (안, 밖), 2 직사각형 (폭, 높이), 3 타원 (긴 축, 짧은 축), 4 삼각형 (빗변, 각).
time = (0:0.05:1)';
s = struct('pa', 2.5e5, 'pb', 2.5e5, 'ta', 330, 'tb', 330, 'th', 350);
ratios = [0.01 0.0625 0.1 0.125 1/6 0.2 0.25 0.3 1/3 0.4 0.5 0.6 0.75 0.9 1];
angles = [5 10 20 30 45 60 75 90 105 120 150];
h = 0.004;
cases = zeros(0, 3);
for ratio = ratios
    if ratio < 1
        cases = [cases; 1, h * ratio / (1 - ratio), h / (1 - ratio)]; %#ok<AGROW>
        cases = [cases; 3, h / ratio, h]; %#ok<AGROW>
    end
    cases = [cases; 2, h / ratio, h]; %#ok<AGROW>
end
for angle = angles
    cases = [cases; 4, 0.01, angle]; %#ok<AGROW>
end
names = {'Annular', 'pipe_inner_diameter', 'pipe_outer_diameter'; 'Rectangular', 'pipe_width', 'pipe_height'; ...
    'Elliptical', 'pipe_major_axis', 'pipe_minor_axis'; 'Triangular', 'pipe_side', 'pipe_angle'};
columns = {'mdot_A[kg/s]', 'mdot_B[kg/s]', 'A.T[K]', 'B.T[K]', 'H.T[K]', 'T_I[K]', 'p_I[Pa]', 'pressure_loss_A[Pa]', 'Q_H[W]'};
result = zeros(size(cases, 1), 3 + numel(columns));
for k = 1:size(cases, 1)
    item = names(cases(k, 1), :);
    parameters = {'pipe_length', '4', 'cross_section_geometry', choice('CrossSectionGeometry', item{1}), ...
        item{2}, num2str(cases(k, 2), 17), item{3}, num2str(cases(k, 3), 17), 'p0_vec', '0.25', 'T0_vec', '320'};
    % 압력 차는 Re가 700-1700이 되게 준다 (마찰 상수 80, 수력 지름은 어림값).
    if cases(k, 1) == 4
        diameter = 0.01 * sind(angles(k - size(cases, 1) + numel(angles))) / (1 + sind(angles(k - size(cases, 1) + numel(angles)) / 2));
    elseif cases(k, 1) == 1
        diameter = h;
    else
        diameter = 2 * h * cases(k, 2) / (h + cases(k, 2));
    end
    s.pa = 2.5e5 + 80 * 5.6e-4^2 * 5 * 800 * (1 + (cases(k, 1) == 1)) / (2 * 988 * diameter^3);
    [record, header] = run_pipe(parameters, s, time, struct('local', true));
    result(k, 1:3) = cases(k, :);
    for n = 1:numel(columns)
        result(k, 3 + n) = record(end, strcmp(header, ['segment.' columns{n}]));
    end
end
write_csv(folder, 'probe_shapes', [{'shape', 'size_1', 'size_2'}, columns], result);
end

function save_case(folder, name, parameters, signals, time, options)
if nargin < 6
    options = struct();
end
[record, header] = run_pipe(parameters, signals, time, options);
% 포트 A, B, H의 값은 분할 기록에 다시 나오고, 나머지 뺀 변수는 다른 열에서 바로 나온다.
keep = strcmp(header, 't_s') | startsWith(header, 'segment');
for part = {'.EL[', '.G[', '.q_A[', '.q_B[', '.rho_A[', '.rho_B[', '.rho_I[', '.u_I[', '.h_I['}
    keep = keep & ~contains(header, part{1});
end
write_csv(folder, name, header(keep), record(:, keep));
end

function write_csv(folder, name, header, record)
file_id = fopen(fullfile(folder, ['simscape_lib_fluid_systems_tl_pipe_501k_' name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(header, ','));
fprintf(file_id, [strjoin(repmat({'%.15g'}, 1, size(record, 2)), ',') '\n'], record');
fclose(file_id);
fprintf('%s: %d줄, %d열\n', name, size(record, 1), size(record, 2));
end
function [record, header] = run_pipe(parameters, signals, time, options)
% 회로: 저장조 A (압력 pa, 온도 ta) - Pipe (TL) - 저장조 B (pb, tb), 열 포트 H에 온도 원천 (th). 모두 신호 값이다.
% options.local이 참이면 Simscape 국소 풀이기 (후진 오일러)를 쓴다.
if nargin < 4
    options = struct();
end
TL = 'fl_lib/Thermal Liquid/';
model = 'lib_fluid_systems_tl_pipe_501k';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
cleanup = onCleanup(@() close_system(model, 0));
at = @(name) [model '/' name];
ports = @(name) get_param(at(name), 'PortHandles');
wire = @(from, to) add_line(model, from, to, 'autorouting', 'on');
add_block([TL 'Utilities/Thermal Liquid Settings (TL)'], at('fluid'));
apply(at('fluid'), water_settings(0));
for side = {'tank_a', 'tank_b'}
    add_block([TL 'Elements/Reservoir (TL)'], at(side{1}));
    apply(at(side{1}), {'pressure_input', 'true', 'temperature_input', 'true', 'area', '1e-4', 'area_unit', 'm^2'});
end
add_block('SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Pipe (TL)', at('pipe'));
apply(at('pipe'), parameters);
add_block('fl_lib/Thermal/Thermal Sources/Controlled Temperature Source', at('wall'));
add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', at('ground'));
add_block('nesl_utility/Solver Configuration', at('solver'));
if isfield(options, 'local') && options.local
    apply(at('solver'), {'UseLocalSolver', 'on', 'LocalSolverSampleTime', num2str(time(2) - time(1), 17), 'ResidualTolerance', '1e-12'});
end
fluid = ports('fluid');
solver = ports('solver');
connect = @(a, pa, b, pb) simscape.addConnection(at(a), pa, at(b), pb);
tank_a = ports('tank_a');
wire(fluid.RConn(1), tank_a.LConn(1));
wire(solver.RConn(1), tank_a.LConn(1));
connect('tank_a', 'A', 'pipe', 'A');
connect('tank_b', 'A', 'pipe', 'B');
connect('wall', 'B', 'pipe', 'H');
connect('wall', 'A', 'ground', 'H');
targets = {'pa', 'Pa', 'tank_a', 'P'; 'pb', 'Pa', 'tank_b', 'P'; 'ta', 'K', 'tank_a', 'T'; 'tb', 'K', 'tank_b', 'T'; ...
    'th', 'K', 'wall', 'S'};
workspace = get_param(model, 'ModelWorkspace');
for k = 1:size(targets, 1)
    name = targets{k, 1};
    if ~isfield(signals, name)
        continue
    end
    values = signals.(name);
    assignin(workspace, name, [time, values(:) + 0 * time]);
    add_block('simulink/Sources/From Workspace', at(name), 'VariableName', name, 'SampleTime', '0', 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', at([name '_ps']), 'Unit', targets{k, 2});
    source = ports(name);
    converter = ports([name '_ps']);
    wire(source.Outport(1), converter.Inport(1));
    simscape.addConnection(at([name '_ps']), 'output', at(targets{k, 3}), targets{k, 4});
end
set_param(model, 'StopTime', num2str(time(end), 17), 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-12', 'MaxStep', '1e-3', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(time, 17), 'ReturnWorkspaceOutputs', 'on', ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
out = sim(model, 'TimeOut', 300);
[record, header] = collect(out.simlog.pipe, '', time, {'t_s'});
if size(record, 2) == 1
    error('풀이가 끝까지 가지 못했다.');
end
end

function apply(block, parameters)
for k = 1:2:numel(parameters)
    set_param(block, parameters{k}, parameters{k + 1});
end
end

function [record, header] = collect(node, prefix, record, header)
% 기록 나무의 모든 변수를 SI 단위 열로 모은다. 배열 부품은 이름 뒤에 번호를 붙인다.
units = {'MPa', 'Pa'; 'kW', 'W'; 'kJ/kg', 'J/kg'; 'kJ', 'J'; 'GPa', 'Pa'};
ids = node.childIds;
for k = 1:numel(ids)
    child = node.(ids{k});
    for n = 1:numel(child)
        item = child(n);
        name = [prefix ids{k}];
        if numel(child) > 1
            name = sprintf('%s%d', name, n);
        end
        if ~isempty(item.childIds)
            [record, header] = collect(item, [name '.'], record, header);
            continue
        end
        unit = item.series.unit;
        match = find(strcmp(units(:, 1), unit));
        if ~isempty(match)
            unit = units{match, 2};
        end
        values = item.series.values(unit);
        if size(values, 1) ~= size(record, 1)
            continue
        end
        for m = 1:size(values, 2)
            suffix = '';
            if size(values, 2) > 1
                suffix = sprintf('_%d', m);
            end
            record = [record, values(:, m)]; %#ok<AGROW>
            header{end + 1} = [name suffix '[' char(unit) ']']; %#ok<AGROW>
        end
    end
end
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
