function probe_509_junctions(steps, output_folder)
% 작업 509: 접합부 (T, Y, Cross의 IL, TL, MA)를 밖에서 잰다. 원본이 .sscp라서 식을 볼 수 없다.
% 사용: probe_509_junctions()            -> 모든 단계 1–5
%       probe_509_junctions([2 3])       -> 고른 단계만
% 출력: benchmarks/data/probe_509_*.csv. 열 이름에 단위를 적는다.
% 회로: 유량을 주는 포트마다 저장조 -> Flow Rate Source -> 접합부 포트. 남은 한 포트는 저장조에 바로 붙인다.
%   유량원 출력 ṁ > 0은 접합부 안으로 들어가는 유량이다.
% 정상 스윕: 점마다 유량을 0.1 s 동안 일정하게 두고 (tau 1e-4 s의 1000배) 구간 끝 값을 읽는다.
%   점 사이는 1e-3 s 직선으로 잇는다. 한 시뮬레이션에 여러 점을 넣어 컴파일 횟수를 줄인다.
% 풀이기: ode23t, RelTol 1e-9, AbsTol 1e-12, MaxStep 1e-3 s (계단 기록은 1e-6 s).

if nargin < 1 || isempty(steps)
    steps = 1:5;
end
if nargin < 2 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
if any(steps == 1)
    step1_simlog_names(output_folder);
end
if any(steps == 2)
    step2_t_junction_sweep(output_folder);
end
if any(steps == 3)
    step3_transitions(output_folder);
end
if any(steps == 4)
    step4_tl_ma(output_folder);
end
if any(steps == 5)
    step5_y_cross(output_folder);
end
end

% ---------------------------------------------------------------- 단계 1
function step1_simlog_names(output_folder)
% 블록 아래 simlog 변수 이름과 단위를 모은다.
rows = {};
cases = {
    'IL', 'T', {'A', 'B'}, 'C'
    'IL', 'Y', {'A', 'B'}, 'C'
    'IL', 'Cross', {'A', 'B', 'D'}, 'C'
    'TL', 'T', {'A', 'B'}, 'C'
    'MA', 'T', {'A', 'B'}, 'C'
    };
for k = 1:size(cases, 1)
    domain = cases{k, 1};
    kind = cases{k, 2};
    flows = struct();
    for j = 1:numel(cases{k, 3})
        flows.(cases{k, 3}{j}) = [0 0.3; 1 0.3];
    end
    flows.(cases{k, 3}{1}) = [0 0.6; 1 0.6];
    [model, junction] = build_model(domain, kind, {}, flows, cases{k, 4}, 0.1);
    out = sim(model, 'TimeOut', 300);
    node = out.simlog.(junction);
    names = leaf_names(node, '');
    for j = 1:numel(names)
        series = get_series(node, names{j});
        rows(end + 1, :) = {sprintf('%s-%s', kind, domain), names{j}, series.unit, series.values(end)}; %#ok<AGROW>
    end
    close_system(model, 0);
end
file_id = fopen(fullfile(output_folder, 'probe_509_simlog_names.csv'), 'w');
fprintf(file_id, 'block,variable,unit,final_value_in_unit\n');
for k = 1:size(rows, 1)
    fprintf(file_id, '%s,%s,%s,%.17g\n', rows{k, :});
end
fclose(file_id);
end

% ---------------------------------------------------------------- 단계 2
function step2_t_junction_sweep(output_folder)
% T-Junction (IL) 손실 모델 4개 × 흐름 모드 6개 × 흐름 비 5개 × 전체 유량 2개.
models = {
    'Crane', {'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Crane'}
    'Rennels', {'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Rennels', ...
        'radius', '0.002', 'radius_unit', 'm'}
    'Custom', [{'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Custom'}, custom_t()]
    'Constant', {'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Constant', ...
        'loss_coeff_A', '0.4', 'loss_coeff_B', '0.8', 'loss_coeff_C', '1.6'}
    };
base = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2'};
modes = {'DivergingFromA', 'DivergingFromB', 'DivergingFromC', 'ConvergingToA', 'ConvergingToB', 'ConvergingToC'};
ratios = [0.1 0.3 0.5 0.7 0.9];
totals = [1 0.01];
for m = 1:size(models, 1)
    % 모델마다 simlog 변수가 다를 수 있어 파일을 나눈다.
    rows = [];
    labels = {};
    for total = totals
        points = [];
        names = {};
        for mode = modes
            for r = ratios
                [mA, mB] = t_flows(mode{1}, r, total);
                points(end + 1, :) = [mA, mB]; %#ok<AGROW>
                names{end + 1} = mode{1}; %#ok<AGROW>
            end
        end
        [values, var_names] = sweep('IL', 'T', [base, models{m, 2}], {'A', 'B'}, 'C', points);
        for k = 1:size(points, 1)
            rows(end + 1, :) = [total, ratios(mod(k - 1, 5) + 1), points(k, :), values(k, :)]; %#ok<AGROW>
            labels(end + 1, :) = {models{m, 1}, names{k}}; %#ok<AGROW>
        end
    end
    write_table(fullfile(output_folder, sprintf('probe_509_t_il_%s.csv', lower(models{m, 1}))), ...
        [{'model', 'mode', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], labels, rows);
end
end

function [mA, mB] = t_flows(mode, r, total)
% 포트 A, B로 들어가는 유량 (C는 저장조). 옆 가지는 C다. C 모드의 비는 ṁ_A / ṁ_total이다.
switch mode
    case 'DivergingFromA'
        mA = total;
        mB = -(1 - r) * total;
    case 'DivergingFromB'
        mB = total;
        mA = -(1 - r) * total;
    case 'DivergingFromC'
        mA = -r * total;
        mB = -(1 - r) * total;
    case 'ConvergingToA'
        mA = -total;
        mB = (1 - r) * total;
    case 'ConvergingToB'
        mB = -total;
        mA = (1 - r) * total;
    case 'ConvergingToC'
        mA = r * total;
        mB = (1 - r) * total;
end
end

function params = custom_t()
params = {'k_main_converge', '0.5', 'k_main_diverge', '0.7', 'k_branch_converge', '1.3', 'k_branch_diverge', '1.9'};
end

% ---------------------------------------------------------------- 단계 3
function step3_transitions(output_folder)
% Custom T-Junction (IL): A 유량 계단 0.5 -> -0.5 kg/s (t = 0.5 s), B 유량은 -0.25 kg/s 고정.
base = [{'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
    'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Custom'}, custom_t()];
flows.A = [0 0.5; 0.5 0.5; 0.5 -0.5; 1 -0.5];
flows.B = [0 -0.25; 1 -0.25];
[model, junction] = build_model('IL', 'T', base, flows, 'C', 1e-6);
set_param(model, 'StopTime', '0.52');
out = sim(model, 'TimeOut', 600);
times = (0.49:1e-5:0.52)';
[values, var_names] = sample(out.simlog.(junction), times);
write_table(fullfile(output_folder, 'probe_509_t_il_step.csv'), [{'t_s'}, var_names], {}, [times, values]);
close_system(model, 0);
% 느린 증가: A 0 -> 1 kg/s (1 s), B = -0.5·A (DivergingFromA, 비 0.5).
flows = struct();
flows.A = [0 0; 1 1];
flows.B = [0 0; 1 -0.5];
[model, junction] = build_model('IL', 'T', base, flows, 'C', 1e-4);
out = sim(model, 'TimeOut', 600);
times = (0:1e-3:1)';
[values, var_names] = sample(out.simlog.(junction), times);
write_table(fullfile(output_folder, 'probe_509_t_il_ramp.csv'), [{'t_s', 'mdot_A_in_kg_s'}, var_names], {}, [times, times, values]);
close_system(model, 0);
end

% ---------------------------------------------------------------- 단계 4
function step4_tl_ma(output_folder)
% 같은 Custom T-Junction을 TL (물 300 K)과 MA (공기 300 K, RH 0.5)로. 압력 0.2 MPa 근처. 저장조 면적 100 m².
modes = {'DivergingFromA', 'DivergingFromB', 'DivergingFromC', 'ConvergingToA', 'ConvergingToB', 'ConvergingToC'};
ratios = [0.1 0.3 0.5 0.7 0.9];
for domain = {'TL', 'MA'}
    enum = sprintf('fluids.%s.pipes_fittings.enum.TLossCoefficientModel.Custom', domain_package(domain{1}));
    params = [{'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'junction_spec', enum}, custom_t()];
    if strcmp(domain{1}, 'TL')
        totals = 1;
    else
        % MA는 B_lam 층류 구간 ((1 - B_lam)·p ≈ 200 Pa)보다 큰 Δp도 보려고 1 kg/s를 더한다.
        totals = [0.02 1];
    end
    for total = totals
        points = [];
        labels = {};
        for mode = modes
            for r = ratios
                [mA, mB] = t_flows(mode{1}, r, total);
                points(end + 1, :) = [mA, mB]; %#ok<AGROW>
                labels(end + 1, :) = {'Custom', mode{1}}; %#ok<AGROW>
            end
        end
        [values, var_names] = sweep(domain{1}, 'T', params, {'A', 'B'}, 'C', points);
        ratio_column = repmat(ratios', numel(modes), 1);
        file = sprintf('probe_509_t_%s_custom.csv', lower(domain{1}));
        if total == 1 && strcmp(domain{1}, 'MA')
            file = 'probe_509_t_ma_custom_1kgs.csv';
        end
        write_table(fullfile(output_folder, file), ...
            [{'model', 'mode', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], labels, ...
            [repmat(total, size(points, 1), 1), ratio_column, points, values]);
    end
end
end

% ---------------------------------------------------------------- 단계 5
function step5_y_cross(output_folder)
ratios = [0.1 0.3 0.5 0.7 0.9];
% Y-Junction (IL), Idelchik. B가 공통 포트다. A는 주관, C는 가지 (옆). 비 = ṁ_C / ṁ_total.
rows = [];
labels = {};
var_names = {};
for angle = [45 60]
    params = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'angle', num2str(angle), 'angle_unit', 'deg'};
    points = [];
    names = {};
    for mode = {'DivergingFromB', 'ConvergingToB'}
        for r = ratios
            if strcmp(mode{1}, 'DivergingFromB')
                points(end + 1, :) = [-(1 - r), 1]; %#ok<AGROW>
            else
                points(end + 1, :) = [(1 - r), -1]; %#ok<AGROW>
            end
            names{end + 1} = mode{1}; %#ok<AGROW>
        end
    end
    [values, var_names] = sweep('IL', 'Y', params, {'A', 'B'}, 'C', points);
    for k = 1:size(points, 1)
        rows(end + 1, :) = [angle, ratios(mod(k - 1, 5) + 1), points(k, :), values(k, :)]; %#ok<AGROW>
        labels(end + 1, :) = {'Idelchik', names{k}}; %#ok<AGROW>
    end
end
write_table(fullfile(output_folder, 'probe_509_y_il_sweep.csv'), ...
    [{'model', 'mode', 'angle_deg', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], labels, rows);
% Cross-Junction (IL), Idelchik 기본. B, D는 같은 옆 유량, C는 직진 (저장조). 비 = (ṁ_B + ṁ_D) / ṁ_total.
points = [];
labels = {};
for mode = {'DivergingFromA', 'ConvergingToA'}
    for r = ratios
        side = r / 2;
        if strcmp(mode{1}, 'DivergingFromA')
            points(end + 1, :) = [1, -side, -side]; %#ok<AGROW>
        else
            points(end + 1, :) = [-1, side, side]; %#ok<AGROW>
        end
        labels(end + 1, :) = {'Idelchik', mode{1}}; %#ok<AGROW>
    end
end
params = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_side', '0.004', 'area_side_unit', 'm^2'};
[values, var_names] = sweep('IL', 'Cross', params, {'A', 'B', 'D'}, 'C', points);
write_table(fullfile(output_folder, 'probe_509_cross_il_sweep.csv'), ...
    [{'model', 'mode', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s', 'mdot_D_in_kg_s'}, var_names], labels, ...
    [repmat(ratios', 2, 1), points, values]);
end

% ---------------------------------------------------------------- 공통 도구
function [values, var_names] = sweep(domain, kind, params, source_ports, reservoir_port, points)
% points의 행마다 0.1 s 동안 유량을 두고 구간 끝 (구간 시작 + 0.099 s) 값을 읽는다.
hold_s = 0.1;
ramp_s = 1e-3;
n = size(points, 1);
flows = struct();
for j = 1:numel(source_ports)
    table = zeros(2 * n, 2);
    for k = 1:n
        table(2 * k - 1, :) = [(k - 1) * hold_s + (k > 1) * ramp_s, points(k, j)];
        table(2 * k, :) = [k * hold_s, points(k, j)];
    end
    flows.(source_ports{j}) = table;
end
[model, junction] = build_model(domain, kind, params, flows, reservoir_port, 1e-3);
set_param(model, 'StopTime', num2str(n * hold_s, 17));
out = sim(model, 'TimeOut', 1200);
times = ((1:n)' - 1) * hold_s + 0.099;
[values, var_names] = sample(out.simlog.(junction), times);
close_system(model, 0);
end

function [model, junction] = build_model(domain, kind, params, flows, reservoir_port, max_step)
model = 'probe_509_model';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
junction = 'junction';
path = sprintf('SimscapeFluids_lib/%s/Pipes & Fittings/%s-Junction (%s)', domain_folder(domain), kind, domain);
add_block(path, [model '/' junction]);
if ~isempty(params)
    set_param([model '/' junction], params{:});
end
ports = port_map([model '/' junction]);
source_ports = fieldnames(flows);
for j = 1:numel(source_ports)
    name = source_ports{j};
    reservoir = add_reservoir(model, domain, ['res_' name]);
    source = [model '/src_' name];
    add_block(sprintf('fl_lib/%s/Sources/Flow Rate Source (%s)', domain_folder(domain), domain), source);
    if ~strcmp(domain, 'IL')
        area_name = 'area';
        if strcmp(domain, 'MA')
            set_param(source, 'area_A', '100', 'area_A_unit', 'm^2', 'area_B', '0.01', 'area_B_unit', 'm^2');
        else
            set_param(source, area_name, '0.01', [area_name '_unit'], 'm^2');
        end
    end
    s = get_param(source, 'PortHandles');
    r = get_param(reservoir, 'PortHandles');
    add_line(model, r.LConn(1), s.LConn(1), 'autorouting', 'on');
    add_line(model, s.RConn(1), ports.(name), 'autorouting', 'on');
    % 유량 입력: From Workspace (직선 보간) -> Simulink-PS 변환기 (kg/s)
    variable = ['flow_' name];
    assignin('base', variable, flows.(name));
    add_block('simulink/Sources/From Workspace', [model '/in_' name], 'VariableName', variable, ...
        'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
    add_block('nesl_utility/Simulink-PS Converter', [model '/ps_' name], 'Unit', 'kg/s');
    w = get_param([model '/in_' name], 'PortHandles');
    c = get_param([model '/ps_' name], 'PortHandles');
    add_line(model, w.Outport(1), c.Inport(1), 'autorouting', 'on');
    add_line(model, c.RConn(1), s.LConn(2), 'autorouting', 'on');
end
reservoir = add_reservoir(model, domain, ['res_' reservoir_port]);
r = get_param(reservoir, 'PortHandles');
add_line(model, r.LConn(1), ports.(reservoir_port), 'autorouting', 'on');
add_block('nesl_utility/Solver Configuration', [model '/solver']);
v = get_param([model '/solver'], 'PortHandles');
add_line(model, v.RConn(1), ports.(reservoir_port), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'Solver', 'ode23t', 'RelTol', '1e-9', 'AbsTol', '1e-12', ...
    'MaxStep', num2str(max_step, 17), 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off', ...
    'ReturnWorkspaceOutputs', 'on');
end

function reservoir = add_reservoir(model, domain, name)
% 저장조: IL 0.101325 MPa. TL 0.2 MPa, 300 K. MA 0.2 MPa, 300 K, RH 0.5. TL과 MA는 면적 100 m².
reservoir = [model '/' name];
add_block(sprintf('fl_lib/%s/Elements/Reservoir (%s)', domain_folder(domain), domain), reservoir);
switch domain
    case 'IL'
        % 기본값이 대기압이다.
    case 'TL'
        set_param(reservoir, 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure', '0.2', 'reservoir_pressure_unit', 'MPa', ...
            'reservoir_temperature', '300', 'reservoir_temperature_unit', 'K', 'area', '100', 'area_unit', 'm^2');
    case 'MA'
        set_param(reservoir, 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure', '0.2', 'reservoir_pressure_unit', 'MPa', ...
            'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', '300', 'reservoir_temperature_unit', 'K', ...
            'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', '0.5', ...
            'area_A', '100', 'area_A_unit', 'm^2');
end
end

function ports = port_map(block)
% 보존 포트 핸들을 이름 (A, B, C, D)에 잇는다. 핸들 위치를 블록 사각형의 변과 비교한다.
schema = physmod.schema.internal.blockComponentSchema(block).info();
connection = schema.Members.ConnectionPorts;
handles = get_param(block, 'PortHandles');
handles = [handles.LConn, handles.RConn];
rect = get_param(block, 'Position');
ports = struct();
for h = handles
    if ~strcmp(get_param(h, 'PortType'), 'connection')
        continue
    end
    position = get_param(h, 'Position');
    distances = [abs(position(1) - rect(1)), abs(position(2) - rect(2)), abs(position(1) - rect(3)), abs(position(2) - rect(4))];
    [~, side_index] = min(distances);
    sides = {'left', 'top', 'right', 'bottom'};
    side = sides{side_index};
    candidates = connection(strcmp({connection.Side}, side));
    name = '';
    for c = 1:numel(candidates)
        if ~isfield(ports, candidates(c).ID)
            name = candidates(c).ID;
            break
        end
    end
    if isempty(name)
        error('포트를 찾지 못했다: %s 변 %s', block, side);
    end
    ports.(name) = h;
end
end

function [values, var_names] = sample(node, times)
% 블록 아래 모든 잎 변수를 times에서 선형 보간해 읽는다. 열 이름은 "경로_단위"다.
names = leaf_names(node, '');
values = zeros(numel(times), numel(names));
var_names = cell(1, numel(names));
for j = 1:numel(names)
    series = get_series(node, names{j});
    values(:, j) = interp1(series.time, series.values, times, 'linear');
    unit = regexprep(series.unit, '[^A-Za-z0-9]', '_');
    if isempty(unit)
        unit = '1';
    end
    var_names{j} = [strrep(names{j}, '.', '__') '_' unit];
end
end

function names = leaf_names(node, prefix)
names = {};
children = childIds(node);
if isempty(children)
    names = {prefix};
    return
end
for k = 1:numel(children)
    if isempty(prefix)
        path = children{k};
    else
        path = [prefix '.' children{k}];
    end
    names = [names, leaf_names(node.(children{k}), path)]; %#ok<AGROW>
end
end

function series = get_series(node, path)
parts = strsplit(path, '.');
for k = 1:numel(parts)
    node = node.(parts{k});
end
series.time = node.series.time;
series.values = node.series.values;
series.unit = node.series.unit;
end

function write_table(file, header, labels, data)
file_id = fopen(file, 'w');
fprintf(file_id, '%s\n', strjoin(header, ','));
for k = 1:size(data, 1)
    if ~isempty(labels)
        fprintf(file_id, '%s,%s,', labels{k, 1}, labels{k, 2});
    end
    fprintf(file_id, [strjoin(repmat({'%.17g'}, 1, size(data, 2)), ',') '\n'], data(k, :));
end
fclose(file_id);
end

function folder = domain_folder(domain)
switch domain
    case 'IL'
        folder = 'Isothermal Liquid';
    case 'TL'
        folder = 'Thermal Liquid';
    case 'MA'
        folder = 'Moist Air';
end
end

function package = domain_package(domain)
switch domain
    case 'IL'
        package = 'isothermal_liquid';
    case 'TL'
        package = 'thermal_liquid';
    case 'MA'
        package = 'moist_air';
end
end
