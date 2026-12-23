function probe_509b_junctions(steps, output_folder)
% 작업 509b: T-Junction 탐침 추가분. 원본이 .sscp라서 밖에서 잰다.
% 사용: probe_509b_junctions()        -> 단계 1–3
%       probe_509b_junctions([2 3])   -> 고른 단계만
% 출력: benchmarks/data/probe_509b_*.csv. 열 이름에 단위를 적는다.
% 단계 1: Custom T-Junction (TL, MA)을 Nuri 물성 표로. 포트마다 저장조 온도 (MA는 x_w도)가 다르다.
%   TL은 Nuri 물 표 (thermal_liquid_water_iapws.csv, 공기 0)를 Thermal Liquid Settings (TL)에 넣는다.
%   MA는 Nuri 습공기 표 (moist_air_basic_models('P0')의 매개변수)를 Moist Air Properties (MA)에 넣는다.
% 단계 2: Rennels T-Junction (IL)의 흐름 비 0.05–0.95 스윕. radius와 smoothing_factor를 바꾼다.
% 단계 3: Rennels T-Junction (IL), inertia 켬. A 유량 1 -> 1.5 kg/s 계단.
% 단계 5 (509c): Y-Junction (IL) Idelchik 45°, 비 0.10–0.90 (0.02 간격), smoothing_factor 변경. Y, Cross 대화 상자 목록.
% 단계 6 (509c): Cross-Junction (IL). Idelchik C 공통 모드, Custom 14 모드 (모든 모드 켬).
% 단계 7: Rennels T-Junction (IL) 매끄럽게 하기 꼴 찾기. smoothing_factor 0, 0.05, 0.2, 0.5, 나뉨 A, 비 0.02 간격.
% 단계 4: Custom T-Junction (MA) 밀도 진단. simlog와 운전점 변수 목록, 같은 저장조와 다른 저장조, 1과 0.2 kg/s.
% 회로와 정상 스윕 방법은 probe_509_junctions.m과 같다.
%   유량을 주는 포트마다 저장조 -> Flow Rate Source -> 접합부 포트. 남은 C 포트는 저장조에 바로 붙인다.
%   유량원 ṁ > 0은 접합부 안으로 들어가는 유량이다. 점마다 0.1 s 동안 유량을 두고 구간 끝 값을 읽는다.
% 풀이기: ode23t, RelTol 1e-9, AbsTol 1e-12, MaxStep 1e-3 s (계단 기록은 1e-6 s).

if nargin < 1 || isempty(steps)
    steps = 1:3;
end
if nargin < 2 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
if any(steps == 1)
    step1_tl_ma_nuri_properties(output_folder);
end
if any(steps == 2)
    step2_rennels_sweep(output_folder);
end
if any(steps == 3)
    step3_rennels_inertia(output_folder);
end
if any(steps == 4)
    step4_ma_diagnosis(output_folder);
end
if any(steps == 5)
    step5_y_fine(output_folder);
end
if any(steps == 6)
    step6_cross(output_folder);
end
if any(steps == 7)
    step7_rennels_smoothing(output_folder);
end
end

% ---------------------------------------------------------------- 단계 7
function step7_rennels_smoothing(output_folder)
% Rennels T-Junction (IL), radius 0.002 m, 1 kg/s, 나뉨 A와 모임 A, 옆관 비 0.02–0.98 (0.02 간격).
% smoothing_factor를 0, 0.05, 0.2, 0.5로 바꾼다. 식에 넣는 흐름 비 R′ = g_f(R)의 꼴을 찾는 탐침이다.
smoothings = [0 0.05 0.2 0.5];
modes = {'DivergingFromA', 'ConvergingToA'};
ratios = 0.02:0.02:0.98;
total = 1;
rows = [];
labels = {};
for smoothing = smoothings
    params = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Rennels', ...
        'radius', '0.002', 'radius_unit', 'm', 'smoothing_factor', num2str(smoothing, 17)};
    points = [];
    names = {};
    for mode = modes
        for r = ratios
            [mA, mB] = t_flows(mode{1}, r, total);
            points(end + 1, :) = [mA, mB]; %#ok<AGROW>
            names{end + 1} = mode{1}; %#ok<AGROW>
        end
    end
    try
        [values, var_names] = sweep('IL', 'T', params, {'A', 'B'}, 'C', points, struct());
    catch failure
        fprintf('smoothing_factor %g 실패: %s\n', smoothing, failure.message);
        continue
    end
    ratio_column = repmat(ratios', numel(modes), 1);
    for k = 1:size(points, 1)
        rows(end + 1, :) = [0.002, smoothing, total, ratio_column(k), points(k, :), values(k, :)]; %#ok<AGROW>
        labels(end + 1, :) = {'Rennels', names{k}}; %#ok<AGROW>
    end
end
write_table(fullfile(output_folder, 'probe_509d_t_il_rennels_smoothing.csv'), ...
    [{'model', 'mode', 'radius_m', 'smoothing_factor_1', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], ...
    labels, rows);
end

% ---------------------------------------------------------------- 단계 1
function step1_tl_ma_nuri_properties(output_folder)
% 같은 Custom T-Junction, 6 모드 × 비 0.1–0.9, 전체 유량 1 kg/s. 저장조 압력 0.2 MPa, 면적 100 m².
% 저장조 상태: TL은 A 320 K, B 300 K, C 310 K. MA는 A (320 K, x_w 0.01), B (300 K, 0.005), C (310 K, 0.008).
modes = {'DivergingFromA', 'DivergingFromB', 'DivergingFromC', 'ConvergingToA', 'ConvergingToB', 'ConvergingToC'};
ratios = [0.1 0.3 0.5 0.7 0.9];
total = 1;
for domain = {'TL', 'MA'}
    enum = sprintf('fluids.%s.pipes_fittings.enum.TLossCoefficientModel.Custom', domain_package(domain{1}));
    params = [{'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'junction_spec', enum}, custom_t()];
    options = struct();
    options.states.A = [320 0.01];
    options.states.B = [300 0.005];
    options.states.C = [310 0.008];
    options.nuri_properties = true;
    points = [];
    labels = {};
    for mode = modes
        for r = ratios
            [mA, mB] = t_flows(mode{1}, r, total);
            points(end + 1, :) = [mA, mB]; %#ok<AGROW>
            labels(end + 1, :) = {'Custom', mode{1}}; %#ok<AGROW>
        end
    end
    [values, var_names] = sweep(domain{1}, 'T', params, {'A', 'B'}, 'C', points, options);
    ratio_column = repmat(ratios', numel(modes), 1);
    write_table(fullfile(output_folder, sprintf('probe_509b_t_%s_custom_nuri.csv', lower(domain{1}))), ...
        [{'model', 'mode', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], labels, ...
        [repmat(total, size(points, 1), 1), ratio_column, points, values]);
end
end

% ---------------------------------------------------------------- 단계 2
function step2_rennels_sweep(output_folder)
% Rennels T-Junction (IL), 1 kg/s, 흐름 비 0.05–0.95 (0.05 간격), 모드 4개.
% 설정 3개: (radius 0.002 m, smoothing 0.01), (0.005 m, 0.01), (0.002 m, 0.1). saturation_ratio는 기본 0.2다.
configs = [0.002 0.01; 0.005 0.01; 0.002 0.1];
modes = {'DivergingFromA', 'ConvergingToA', 'DivergingFromC', 'ConvergingToC'};
ratios = 0.05:0.05:0.95;
total = 1;
rows = [];
labels = {};
for c = 1:size(configs, 1)
    params = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Rennels', ...
        'radius', num2str(configs(c, 1), 17), 'radius_unit', 'm', 'smoothing_factor', num2str(configs(c, 2), 17)};
    points = [];
    names = {};
    for mode = modes
        for r = ratios
            [mA, mB] = t_flows(mode{1}, r, total);
            points(end + 1, :) = [mA, mB]; %#ok<AGROW>
            names{end + 1} = mode{1}; %#ok<AGROW>
        end
    end
    [values, var_names] = sweep('IL', 'T', params, {'A', 'B'}, 'C', points, struct());
    ratio_column = repmat(ratios', numel(modes), 1);
    for k = 1:size(points, 1)
        rows(end + 1, :) = [configs(c, :), total, ratio_column(k), points(k, :), values(k, :)]; %#ok<AGROW>
        labels(end + 1, :) = {'Rennels', names{k}}; %#ok<AGROW>
    end
end
write_table(fullfile(output_folder, 'probe_509b_t_il_rennels_fine.csv'), ...
    [{'model', 'mode', 'radius_m', 'smoothing_factor_1', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], ...
    labels, rows);
end

% ---------------------------------------------------------------- 단계 3
function step3_rennels_inertia(output_folder)
% Rennels T-Junction (IL, radius 0.002 m), DivergingFromA, 비 0.5 (B = -0.5·A).
% A 유량이 t = 0.1 s에 1 -> 1.5 kg/s로 뛴다. inertia를 켠 경우와 끈 경우를 같은 시각에서 읽는다.
% 기록: t = 0.099–0.105 s, 1e-5 s 간격 (계단 뒤 0–5 ms를 덮는다).
% inertia는 유량 미분이 필요해서 유량 입력에 1차 필터 (시간 상수 1e-5 s)를 건다. 두 경우 모두 같은 필터다.
step_time = 0.1;
flows.A = [0 1; step_time 1; step_time 1.5; 1 1.5];
flows.B = [0 -0.5; step_time -0.5; step_time -0.75; 1 -0.75];
times = (0.099:1e-5:0.105)';
all_values = [];
all_names = {};
for inertia = {'true', 'false'}
    params = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
        'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.TLossCoefficientModel.Rennels', ...
        'radius', '0.002', 'radius_unit', 'm', 'inertia', inertia{1}};
    [model, junction] = build_model('IL', 'T', params, flows, 'C', 1e-6, struct('filter_tau', 1e-5));
    set_param(model, 'StopTime', '0.105');
    out = sim(model, 'TimeOut', 1200);
    [values, var_names] = sample(out.simlog.(junction), times);
    close_system(model, 0);
    prefix = 'inertia_on__';
    if strcmp(inertia{1}, 'false')
        prefix = 'inertia_off__';
    end
    all_values = [all_values, values]; %#ok<AGROW>
    all_names = [all_names, strcat(prefix, var_names)]; %#ok<AGROW>
end
write_table(fullfile(output_folder, 'probe_509b_t_il_rennels_inertia_step.csv'), ...
    [{'t_s', 't_after_step_s'}, all_names], {}, [times, times - step_time, all_values]);
end

% ---------------------------------------------------------------- 단계 6 (509c)
function step6_cross(output_folder)
% Cross-Junction (IL). 포트: A = LConn 1 (왼쪽), B = LConn 2 (위), C = RConn 1 (오른쪽), D = RConn 2 (아래).
% area_main 0.01 m² (A, C), area_side 0.004 m² (B, D). 유량원 값 > 0은 접합부로 들어가는 유량이다.
base = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_side', '0.004', 'area_side_unit', 'm^2'};
% 1. Idelchik, C가 공통 포트. C는 저장조, A, B, D는 유량원.
%    가지 합 비 r = (ṁ_B + ṁ_D) / 1 kg/s, q = ṁ_B / ṁ_D.
%    DivergingFromC: A = -(1 - r), B = -r·q/(1 + q), D = -r/(1 + q). ConvergingToC는 부호가 반대다.
cases = [];
for r = 0.1:0.05:0.9
    cases(end + 1, :) = [r, 1]; %#ok<AGROW>
end
for q = [0.25 0.5 2 4]
    cases(end + 1, :) = [0.5, q]; %#ok<AGROW>
end
points = [];
labels = {};
descriptions = [];
for mode = {'DivergingFromC', 'ConvergingToC'}
    direction = -1;
    if strcmp(mode{1}, 'ConvergingToC')
        direction = 1;
    end
    for k = 1:size(cases, 1)
        r = cases(k, 1);
        q = cases(k, 2);
        points(end + 1, :) = direction * [1 - r, r * q / (1 + q), r / (1 + q)]; %#ok<AGROW>
        labels(end + 1, :) = {'Idelchik', mode{1}}; %#ok<AGROW>
        descriptions(end + 1, :) = [r, q]; %#ok<AGROW>
    end
end
[values, var_names] = sweep('IL', 'Cross', base, {'A', 'B', 'D'}, 'C', points, struct());
write_table(fullfile(output_folder, 'probe_509c_cross_il_idelchik.csv'), ...
    [{'model', 'mode', 'side_ratio_1', 'B_to_D_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s', 'mdot_D_in_kg_s'}, var_names], ...
    labels, [descriptions, points, values]);
% 2. Custom, 모든 모드 켬, 계수 벡터를 서로 다르게. D는 저장조, A, B, C는 유량원.
%    14 모드마다 한 점. 들어오는 유량 합은 1 kg/s다. 크기를 서로 다르게 둔다.
custom = [base, {'junction_spec', 'fluids.isothermal_liquid.pipes_fittings.enum.CrossLossCoefficientModel.Custom', ...
    'enable_diverging', 'true', 'enable_converging', 'true', 'enable_perpendicular', 'true', 'enable_colliding', 'true', ...
    'k_diverging_straight', '[0.11 0.12]', 'k_diverging_turning', '[0.21 0.22]', ...
    'k_converging_straight', '[0.31 0.32]', 'k_converging_turning', '[0.41 0.42]', ...
    'k_perpendicular_straight', '[0.51 0.52]', 'k_perpendicular_turning_in', '[0.61 0.62]', ...
    'k_perpendicular_turning_out', '[0.71 0.72]', 'k_colliding_straight', '[0.81 0.82]', ...
    'k_colliding_turning', '[0.91 0.92]'}];
% 열: 부호 꼴 이름, 포트 A, B, C, D로 들어가는 유량 [kg/s]. D 값은 저장조가 맞춘다 (검산용).
patterns = {
    'DivergingFromA', [1, -0.6, -0.3, -0.1]
    'DivergingFromB', [-0.1, 1, -0.6, -0.3]
    'DivergingFromC', [-0.3, -0.1, 1, -0.6]
    'DivergingFromD', [-0.6, -0.3, -0.1, 1]
    'ConvergingToA', [-1, 0.6, 0.3, 0.1]
    'ConvergingToB', [0.1, -1, 0.6, 0.3]
    'ConvergingToC', [0.3, 0.1, -1, 0.6]
    'ConvergingToD', [0.6, 0.3, 0.1, -1]
    'in_A_B_out_C_D', [0.7, 0.3, -0.6, -0.4]
    'in_B_C_out_D_A', [-0.4, 0.7, 0.3, -0.6]
    'in_C_D_out_A_B', [-0.6, -0.4, 0.7, 0.3]
    'in_D_A_out_B_C', [0.3, -0.6, -0.4, 0.7]
    'in_A_C_out_B_D', [0.7, -0.6, 0.3, -0.4]
    'in_B_D_out_A_C', [-0.6, 0.7, -0.4, 0.3]
    % 계수 벡터의 두 번째 값을 찾으려고 같은 모드를 다른 크기로 더 잰다.
    'DivergingFromA', [1, -0.45, -0.1, -0.45]
    'DivergingFromA', [1, -0.05, -0.9, -0.05]
    'DivergingFromA', [1, -0.1, -0.3, -0.6]
    'ConvergingToA', [-1, 0.1, 0.3, 0.6]
    'in_A_B_out_C_D', [0.3, 0.7, -0.4, -0.6]
    'in_A_B_out_C_D', [0.7, 0.3, -0.4, -0.6]
    'in_A_C_out_B_D', [0.3, -0.4, 0.7, -0.6]
    'in_B_D_out_A_C', [-0.4, 0.3, -0.6, 0.7]
    };
points = cell2mat(patterns(:, 2));
labels = [repmat({'Custom'}, size(patterns, 1), 1), patterns(:, 1)];
[values, var_names] = sweep('IL', 'Cross', custom, {'A', 'B', 'C'}, 'D', points(:, 1:3), struct());
write_table(fullfile(output_folder, 'probe_509c_cross_il_custom.csv'), ...
    [{'model', 'sign_pattern', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s', 'mdot_C_in_kg_s', 'mdot_D_in_expected_kg_s'}, var_names], ...
    labels, [points, values]);
end

% ---------------------------------------------------------------- 단계 5 (509c)
function step5_y_fine(output_folder)
% Y-Junction (IL), Idelchik, 45°. B가 공통 포트, A는 주관, C는 가지. 비 = ṁ_C / ṁ_B, 총유량 1 kg/s.
% DivergingFromB: A = -(1 - r), B = 1. ConvergingToB: A = 1 - r, B = -1. C는 저장조다.
base = {'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
    'angle', '45', 'angle_unit', 'deg'};
modes = {'DivergingFromB', 'ConvergingToB'};
header = {'model', 'mode', 'angle_deg', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'};
% 촘촘한 스윕 (기본 smoothing_factor 0.01, saturation_ratio 0.2)
ratios = 0.10:0.02:0.90;
[rows, labels, var_names] = y_points(base, modes, ratios);
write_table(fullfile(output_folder, 'probe_509c_y_il_fine.csv'), [header, var_names], labels, rows);
% smoothing_factor 0, 0.01, 0.1에서 비 0.3, 0.5, 0.7
all_rows = [];
all_labels = {};
for smoothing = [0 0.01 0.1]
    try
        [rows, labels, var_names] = y_points([base, {'smoothing_factor', num2str(smoothing, 17)}], modes, [0.3 0.5 0.7]);
    catch failure
        fprintf('smoothing_factor %g 실패: %s\n', smoothing, failure.message);
        continue
    end
    all_rows = [all_rows; [rows(:, 1:2), repmat(smoothing, size(rows, 1), 1), rows(:, 3:end)]]; %#ok<AGROW>
    all_labels = [all_labels; labels]; %#ok<AGROW>
end
write_table(fullfile(output_folder, 'probe_509c_y_il_smoothing.csv'), ...
    [header(1:4), {'smoothing_factor_1'}, header(5:6), var_names], all_labels, all_rows);
% 대화 상자 매개변수와 기본값 (Y, Cross)
model = 'probe_509c_dialog';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
file_id = fopen(fullfile(output_folder, 'probe_509c_dialog_parameters.csv'), 'w');
fprintf(file_id, 'block,parameter,default\n');
for kind = {'Y', 'Cross'}
    block = [model '/' kind{1}];
    add_block(sprintf('SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/%s-Junction (IL)', kind{1}), block);
    names = fieldnames(get_param(block, 'DialogParameters'));
    for k = 1:numel(names)
        if endsWith(names{k}, '_conf')
            continue
        end
        fprintf(file_id, '%s-Junction (IL),%s,"%s"\n', kind{1}, names{k}, get_param(block, names{k}));
    end
end
fclose(file_id);
close_system(model, 0);
end

function [rows, labels, var_names] = y_points(params, modes, ratios)
% 비마다 0.1 s 동안 유량을 둔 정상 점. 열: 각도, 비, A 유량, B 유량, 변수들.
points = [];
labels = {};
ratio_column = [];
for mode = modes
    for r = ratios
        if strcmp(mode{1}, 'DivergingFromB')
            points(end + 1, :) = [-(1 - r), 1]; %#ok<AGROW>
        else
            points(end + 1, :) = [(1 - r), -1]; %#ok<AGROW>
        end
        labels(end + 1, :) = {'Idelchik', mode{1}}; %#ok<AGROW>
        ratio_column(end + 1, 1) = r; %#ok<AGROW>
    end
end
[values, var_names] = sweep('IL', 'Y', params, {'A', 'B'}, 'C', points, struct());
rows = [repmat(45, size(points, 1), 1), ratio_column, points, values];
end

% ---------------------------------------------------------------- 단계 4
function step4_ma_diagnosis(output_folder)
% Custom T-Junction (MA), Nuri 습공기 표. 모드 DivergingFromA, ConvergingToC, 비 0.1/0.5/0.9.
% 경우: same (세 저장조 310 K, x_w 0.008) × 총유량 1과 0.2 kg/s, mixed (A 320 K 0.01, B 300 K 0.005, C 310 K 0.008) × 0.2 kg/s.
params = [{'area_main', '0.01', 'area_main_unit', 'm^2', 'area_branch', '0.004', 'area_branch_unit', 'm^2', ...
    'junction_spec', 'fluids.moist_air.pipes_fittings.enum.TLossCoefficientModel.Custom'}, custom_t()];
same = struct('A', [310 0.008], 'B', [310 0.008], 'C', [310 0.008]);
mixed = struct('A', [320 0.01], 'B', [300 0.005], 'C', [310 0.008]);
cases = {'same', same, 1; 'same', same, 0.2; 'mixed', mixed, 0.2};
modes = {'DivergingFromA', 'ConvergingToC'};
ratios = [0.1 0.5 0.9];
rows = [];
labels = {};
var_names = {};
for c = 1:size(cases, 1)
    options = struct('states', cases{c, 2}, 'nuri_properties', true);
    total = cases{c, 3};
    points = [];
    names = {};
    for mode = modes
        for r = ratios
            [mA, mB] = t_flows(mode{1}, r, total);
            points(end + 1, :) = [mA, mB]; %#ok<AGROW>
            names{end + 1} = mode{1}; %#ok<AGROW>
        end
    end
    [values, var_names] = sweep('MA', 'T', params, {'A', 'B'}, 'C', points, options);
    ratio_column = repmat(ratios', numel(modes), 1);
    for k = 1:size(points, 1)
        rows(end + 1, :) = [total, ratio_column(k), points(k, :), values(k, :)]; %#ok<AGROW>
        labels(end + 1, :) = {cases{c, 1}, names{k}}; %#ok<AGROW>
    end
end
write_table(fullfile(output_folder, 'probe_509b_t_ma_diag.csv'), ...
    [{'reservoirs', 'mode', 'mdot_total_kg_s', 'side_ratio_1', 'mdot_A_in_kg_s', 'mdot_B_in_kg_s'}, var_names], labels, rows);
% 변수 목록: simlog 잎 변수와 운전점 (simscape.op.create) 변수. 운전점에는 내부 변수가 보일 수 있다.
flows = struct('A', [0 1; 1 1], 'B', [0 -0.5; 1 -0.5]);
[model, junction] = build_model('MA', 'T', params, flows, 'C', 1e-3, struct('states', mixed, 'nuri_properties', true));
set_param(model, 'StopTime', '0.1');
out = sim(model, 'TimeOut', 600);
file_id = fopen(fullfile(output_folder, 'probe_509b_t_ma_variables.csv'), 'w');
fprintf(file_id, 'source,variable,unit,final_value_in_unit\n');
node = out.simlog.(junction);
leaves = leaf_names(node, '');
for j = 1:numel(leaves)
    series = get_series(node, leaves{j});
    fprintf(file_id, 'simlog,%s,%s,%.17g\n', leaves{j}, series.unit, series.values(end));
end
try
    op = simscape.op.create(out.simlog, 0.1);
    write_op_items(file_id, op.get(junction), '');
catch failure
    fprintf(file_id, 'op_error,%s,,\n', strrep(failure.message, ',', ';'));
end
fclose(file_id);
close_system(model, 0);
end

function write_op_items(file_id, op, prefix)
% 운전점 트리의 모든 변수를 쓴다.
ids = op.ChildIds;
for k = 1:numel(ids)
    item = op.get(ids{k});
    path = ids{k};
    if ~isempty(prefix)
        path = [prefix '.' ids{k}];
    end
    if isa(item, 'simscape.op.Target')
        fprintf(file_id, 'op,%s,%s,%.17g\n', path, char(unit(item.Value)), double(value(item.Value)));
    else
        write_op_items(file_id, item, path);
    end
end
end

% ---------------------------------------------------------------- 단계 1, 2의 유량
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

% ---------------------------------------------------------------- 공통 도구
function [values, var_names] = sweep(domain, kind, params, source_ports, reservoir_port, points, options)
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
[model, junction] = build_model(domain, kind, params, flows, reservoir_port, 1e-3, options);
set_param(model, 'StopTime', num2str(n * hold_s, 17));
out = sim(model, 'TimeOut', 1200);
times = ((1:n)' - 1) * hold_s + 0.099;
[values, var_names] = sample(out.simlog.(junction), times);
close_system(model, 0);
end

function [model, junction] = build_model(domain, kind, params, flows, reservoir_port, max_step, options)
% options.states.(포트) = [T_K, x_w]: 그 포트 쪽 저장조 상태 (TL, MA). 없으면 300 K, RH 0.5.
% options.nuri_properties = true: Nuri 물성 표 블록을 C 포트 회로에 붙인다.
% options.filter_tau: 유량 입력 1차 필터의 시간 상수 [s]. 없으면 필터 없이 입력을 그대로 쓴다.
model = 'probe_509b_model';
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
    reservoir = add_reservoir(model, domain, ['res_' name], port_state(options, name));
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
    if isfield(options, 'filter_tau')
        % inertia는 유량의 시간 미분이 필요하다. 1차 입력 필터로 미분을 만든다.
        set_param([model '/ps_' name], 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '1', ...
            'InputFilterTimeConstant', num2str(options.filter_tau, 17));
    end
    w = get_param([model '/in_' name], 'PortHandles');
    c = get_param([model '/ps_' name], 'PortHandles');
    add_line(model, w.Outport(1), c.Inport(1), 'autorouting', 'on');
    add_line(model, c.RConn(1), s.LConn(2), 'autorouting', 'on');
end
reservoir = add_reservoir(model, domain, ['res_' reservoir_port], port_state(options, reservoir_port));
r = get_param(reservoir, 'PortHandles');
add_line(model, r.LConn(1), ports.(reservoir_port), 'autorouting', 'on');
add_block('nesl_utility/Solver Configuration', [model '/solver']);
v = get_param([model '/solver'], 'PortHandles');
add_line(model, v.RConn(1), ports.(reservoir_port), 'autorouting', 'on');
if isfield(options, 'nuri_properties') && options.nuri_properties
    add_nuri_properties(model, domain, ports.(reservoir_port));
end
set_param(model, 'StopTime', '1', 'Solver', 'ode23t', 'RelTol', '1e-9', 'AbsTol', '1e-12', ...
    'MaxStep', num2str(max_step, 17), 'SimscapeLogType', 'all', 'SimscapeLogLimitData', 'off', ...
    'ReturnWorkspaceOutputs', 'on');
end

function state = port_state(options, port)
% 저장조 상태 [T_K, x_w]. x_w가 NaN이면 MA는 RH 0.5를 쓴다.
state = [300 NaN];
if isfield(options, 'states') && isfield(options.states, port)
    state = options.states.(port);
end
end

function reservoir = add_reservoir(model, domain, name, state)
% 저장조: IL 0.101325 MPa. TL 0.2 MPa, T = state(1). MA 0.2 MPa, T = state(1), x_w = state(2) (NaN이면 RH 0.5).
% TL과 MA는 면적 100 m².
reservoir = [model '/' name];
add_block(sprintf('fl_lib/%s/Elements/Reservoir (%s)', domain_folder(domain), domain), reservoir);
temperature = num2str(state(1), 17);
switch domain
    case 'IL'
        % 기본값이 대기압이다.
    case 'TL'
        set_param(reservoir, 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure', '0.2', 'reservoir_pressure_unit', 'MPa', ...
            'reservoir_temperature', temperature, 'reservoir_temperature_unit', 'K', 'area', '100', 'area_unit', 'm^2');
    case 'MA'
        set_param(reservoir, 'pressure_spec', 'foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure', '0.2', 'reservoir_pressure_unit', 'MPa', ...
            'temperature_spec', 'foundation.enum.temperature_spec.specified', ...
            'reservoir_temperature', temperature, 'reservoir_temperature_unit', 'K', 'area_A', '100', 'area_A_unit', 'm^2');
        if isnan(state(2))
            set_param(reservoir, 'humidity_spec', 'foundation.enum.HumiditySpec.RelativeHumidity', 'reservoir_RH', '0.5');
        else
            set_param(reservoir, 'humidity_spec', 'foundation.enum.HumiditySpec.SpecificHumidity', ...
                'reservoir_x_w', num2str(state(2), 17));
        end
end
end

function add_nuri_properties(model, domain, port_handle)
% Nuri 물성 표를 물성 블록에 넣고 회로에 잇는다.
switch domain
    case 'TL'
        block = [model '/nuri_water'];
        add_block(sprintf('fl_lib/Thermal Liquid/Utilities/Thermal Liquid\nSettings (TL)'), block);
        params = water_settings();
    case 'MA'
        block = [model '/nuri_moist_air'];
        add_block(sprintf('fl_lib/Moist Air/Utilities/Moist Air Properties\n(MA)'), block);
        reference_model = moist_air_basic_models('P0');
        params = reference_model.blocks{1}.params;
    otherwise
        return
end
for k = 1:2:numel(params)
    set_param(block, params{k}, params{k + 1});
end
h = get_param(block, 'PortHandles');
add_line(model, h.RConn(1), port_handle, 'autorouting', 'on');
end

function params = water_settings()
% Nuri 물 표 (IF97, 행: 온도, 열: 압력). 507과 같이 공기 비율은 0이다.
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
    'k_TLU', m(shape(9)), 'k_TLU_unit', 'W/(m*K)', 'air_fraction', '0', ...
    'R_air', m(287), 'R_air_unit', 'J/kg/K', 'air_dissolution_model', 'false', 'p_crit', m(3e6), 'p_crit_unit', 'Pa'};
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
