function ab_pb_actuator_reference(output_folder)
% 작업 057d: 시험 모델 R1, R2, L1, L2의 독립 기준해. Simscape를 쓰지 않는다.
% 상태 z = [s c 1 f f' q1 q2]: s = sin(ω t), c = cos(ω t) (입력 진동자), 1 (상수),
%   f, f' (입력 2차 필터 1/(τ s + 1)^2의 출력과 미분), q1 = 위치 (각), q2 = 속도 (각속도).
% 입력 S(t) = A sin(ω t + φ) + b = A cos φ s + A sin φ c + b.
% 필터: τ² f'' + 2 τ f' + f = S, f(0) = S(0), f'(0) = 0 (입력의 정상 상태에서 시작).
% 구동기: 상대 각 (길이) = f. 부호 규칙: 각 블록의 힘 (토크)은 B에서 F로 흐른다 (F 절점이 받고 B 절점이 잃는다).
% 자율 선형계 z' = M z를 z(t) = expm(M t) z(0)로 정확히 푼다.
% 출력: benchmarks/data/ab_pb_actuator_reference_R1.csv ... L2.csv (열 이름은 ab_pb_actuator_models.m의 output_names).

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'R1', 'R2', 'L1', 'L2'};
for k = 1:numel(names)
    spec = ab_pb_actuator_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    [system_matrix, z0, output] = equations(spec);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        z = expm(system_matrix * times(i)) * z0;
        outputs(i, :) = output(z);
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['ab_pb_actuator_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [M, z0, output] = equations(spec)
amplitude = spec.inputs(1, 1);
bias = spec.inputs(1, 2);
omega = 2 * pi * spec.inputs(1, 3);
phase = spec.inputs(1, 4);
tau = spec.tau;
p = spec.p;
% 상태 번호
is = 1; ic = 2; i1 = 3; f = 4; df = 5; q = 6; dq = 7;
M = zeros(7);
M(is, ic) = omega;
M(ic, is) = -omega;
% 필터: f'' = (S - f - 2 τ f') / τ²
M(f, df) = 1;
M(df, is) = amplitude * cos(phase) / tau^2;
M(df, ic) = amplitude * sin(phase) / tau^2;
M(df, i1) = bias / tau^2;
M(df, f) = -1 / tau^2;
M(df, df) = -2 / tau;
M(q, dq) = 1;
initial_input = amplitude * sin(phase) + bias;
z0 = zeros(7, 1);
z0(ic) = 1;
z0(i1) = 1;
z0(f) = initial_input;
switch spec.name
    case 'R1'
        % J ω2' = −k (θ2 − f) − b ω2. 스프링 시작 상대 각 0이므로 θ2(0) = f(0).
        M(dq, q) = -p.k / p.J;
        M(dq, f) = p.k / p.J;
        M(dq, dq) = -p.b / p.J;
        z0(q) = initial_input;
        % 토크 센서 (World -> 구동기 B): 구동기 토크 = 스프링 토크 = −k (θ2 − f).
        output = @(z) [z(dq), z(q), -p.k * (z(q) - z(f))];
    case 'R2'
        % J ω2' = −b (ω2 − f') − k θ2. 스프링 시작 각 0.
        M(dq, dq) = -p.b / p.J;
        M(dq, df) = p.b / p.J;
        M(dq, q) = -p.k / p.J;
        output = @(z) [z(dq), z(q), z(f)];
    case 'L1'
        % m v2' = −k (x2 − f − r) − b v2 − m g sin β. 스프링 시작 길이 r이므로 x2(0) = f(0) + r.
        gravity_force = p.m * p.g * sind(p.beta_deg);
        M(dq, q) = -p.k / p.m;
        M(dq, f) = p.k / p.m;
        M(dq, i1) = (p.k * p.r - gravity_force) / p.m;
        M(dq, dq) = -p.b / p.m;
        z0(q) = initial_input + p.r;
        output = @(z) [z(dq), z(q), -p.k * (z(q) - z(f) - p.r)];
    case 'L2'
        % m v2' = −b (v2 − f') − k x2. 스프링 시작 길이 l.
        M(dq, dq) = -p.b / p.m;
        M(dq, df) = p.b / p.m;
        M(dq, q) = -p.k / p.m;
        z0(q) = p.l;
        output = @(z) [z(dq), z(q), z(f)];
end
end
