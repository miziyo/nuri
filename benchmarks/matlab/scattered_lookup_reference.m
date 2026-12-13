function scattered_lookup_reference(output_folder)
% 작업 056b: 시험 모델 S1~S5의 기준해를 MATLAB 들로네 삼각분할로 계산해 CSV로 쓴다 (Nuri 코드와 독립).
% 사용: scattered_lookup_reference()               -> benchmarks/data/scattered_lookup_reference_Sk.csv,
%                                                     scattered_lookup_events_Sk.csv
% 방법:
% 1. 모드 m(t): 껍질 안이면 단체 번호, 밖이면 −(가장 가까운 껍질 꼭짓점 번호).
%    껍질 꼭짓점은 convhull(..., 'Simplify', true)의 점이다 (변이나 면 위에 놓인 점은 뺀다).
% 2. 시각 20만 등분에서 m을 구하고 (t = 0은 1e-12로 바꿔 시작 방향을 따른다), m이 바뀌는 칸마다
%    m에 대한 이분법 70번으로 바뀌는 시각을 찾는다 (정확도 약 1e-16 s).
%    40만 등분과 바뀌는 횟수가 같은지 확인한다.
% 3. 각 모드에서 y = c₀ + Σ c_d u_d(t)는 입력의 1차식이다.
%    안: 단체 꼭짓점의 값을 지나는 평면. 밖 nearest: c = 0, c₀ = f(v).
%    밖 linear: f(v) + g·(u − v), g는 v에 붙은 단체 기울기의 부피 가중 평균 (S1, S4는 단체가 하나).
%    적분은 사인의 원시함수로 구간마다 정확히 더한다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'S1', 'S2', 'S3', 'S4', 'S5'};
for k = 1:numel(names)
    spec = scattered_lookup_models(names{k});
    model = prepare(spec);
    switch_times = find_switches(model, spec, 200000);
    check_times = find_switches(model, spec, 400000);
    if numel(check_times) ~= numel(switch_times) || max(abs(check_times - switch_times)) > 1e-13
        error('%s: switch times depend on the sampling grid', names{k});
    end
    records = linspace(0, 1, 101)';
    y = zeros(101, 1);
    integral = zeros(101, 1);
    for r = 1:101
        y(r) = output_value(model, spec, records(r), switch_times);
        integral(r) = integrate_output(model, spec, records(r), switch_times);
    end
    file_id = fopen(fullfile(output_folder, ['scattered_lookup_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s,y,integral\n');
    fprintf(file_id, '%.17e,%.17e,%.17e\n', [records, y, integral]');
    fclose(file_id);
    file_id = fopen(fullfile(output_folder, ['scattered_lookup_events_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s\n');
    fprintf(file_id, '%.17e\n', switch_times);
    fclose(file_id);
    fprintf('%s: %d switches\n', names{k}, numel(switch_times));
end
end

function model = prepare(spec)
P = spec.points;
D = size(P, 2);
model.D = D;
model.tri = delaunayTriangulation(P);
if D == 2
    hull = convhull(P(:, 1), P(:, 2), 'Simplify', true);
else
    hull = convhull(P, 'Simplify', true);
end
model.hull_vertices = unique(hull(:));
connectivity = model.tri.ConnectivityList;
% 단체마다 평면 계수 [g; c₀]: [P 1] [g; c₀] = f.
model.planes = zeros(size(connectivity, 1), D + 1);
volumes = zeros(size(connectivity, 1), 1);
for s = 1:size(connectivity, 1)
    vertices = connectivity(s, :);
    matrix = [P(vertices, :), ones(D + 1, 1)];
    model.planes(s, :) = (matrix \ spec.values(vertices))';
    volumes(s) = abs(det(matrix)) / factorial(D);
end
% 껍질 꼭짓점마다 linear 외삽 기울기: 붙은 단체 기울기의 부피 가중 평균.
model.vertex_gradients = zeros(numel(model.hull_vertices), D);
attachments = vertexAttachments(model.tri, model.hull_vertices);
for j = 1:numel(model.hull_vertices)
    simplices = attachments{j};
    weights = volumes(simplices) / sum(volumes(simplices));
    model.vertex_gradients(j, :) = weights' * model.planes(simplices, 1:D);
end
end

function u = inputs_at(spec, t)
A = spec.inputs(:, 1)';
b = spec.inputs(:, 2)';
nu = spec.inputs(:, 3)';
phi = spec.inputs(:, 4)';
u = A .* sin(2 * pi * nu .* t(:) + phi) + b;
end

function m = mode_at(model, spec, t)
u = inputs_at(spec, t);
simplex = pointLocation(model.tri, u);
m = simplex;
outside = find(isnan(simplex));
for k = outside'
    [~, j] = min(vecnorm(spec.points(model.hull_vertices, :) - u(k, :), 2, 2));
    m(k) = -j;
end
end

function times = find_switches(model, spec, n)
t = linspace(0, 1, n + 1)';
t(1) = 1e-12;
m = mode_at(model, spec, t);
changes = find(m(2:end) ~= m(1:end - 1));
times = zeros(numel(changes), 1);
for c = 1:numel(changes)
    left = t(changes(c));
    right = t(changes(c) + 1);
    left_mode = m(changes(c));
    for iteration = 1:70
        middle = (left + right) / 2;
        if mode_at(model, spec, middle) == left_mode
            left = middle;
        else
            right = middle;
        end
    end
    times(c) = (left + right) / 2;
end
end

function [c0, c] = mode_coefficients(model, spec, m)
if m > 0
    c = model.planes(m, 1:end - 1);
    c0 = model.planes(m, end);
    return
end
v = model.hull_vertices(-m);
if strcmp(spec.extrap, 'nearest')
    c = zeros(1, model.D);
    c0 = spec.values(v);
else
    c = model.vertex_gradients(-m, :);
    c0 = spec.values(v) - c * spec.points(v, :)';
end
end

function m = segment_mode(model, spec, t_start, t_end)
% 구간 가운데의 모드 (구간 안에서 모드는 바뀌지 않는다).
m = mode_at(model, spec, (t_start + t_end) / 2);
end

function y = output_value(model, spec, t, switch_times)
% 기록 시각에서는 그 시각이 속한 구간의 모드를 쓴다 (t = 0은 시작 방향).
edges = [0; switch_times(:); 1];
segment = find(edges(1:end - 1) <= t, 1, 'last');
m = segment_mode(model, spec, edges(segment), edges(segment + 1));
[c0, c] = mode_coefficients(model, spec, m);
y = c0 + c * inputs_at(spec, t)';
end

function value = integrate_output(model, spec, t, switch_times)
edges = [0; switch_times(switch_times < t); t];
value = 0;
A = spec.inputs(:, 1);
b = spec.inputs(:, 2);
nu = spec.inputs(:, 3);
phi = spec.inputs(:, 4);
for s = 1:numel(edges) - 1
    t_start = edges(s);
    t_end = edges(s + 1);
    if t_end <= t_start
        continue
    end
    m = segment_mode(model, spec, t_start, t_end);
    [c0, c] = mode_coefficients(model, spec, m);
    % ∫ u_d dt = b_d Δt − A_d/(2πν_d) [cos(2πν_d t_end + φ_d) − cos(2πν_d t_start + φ_d)]
    input_integrals = b * (t_end - t_start) - A ./ (2 * pi * nu) .* ...
        (cos(2 * pi * nu * t_end + phi) - cos(2 * pi * nu * t_start + phi));
    value = value + c0 * (t_end - t_start) + c * input_integrals;
end
end
