function ab_rotational_reference(output_folder)
% 작업 057a: 시험 모델 A1~A3의 독립 기준해. Simscape를 쓰지 않는다.
% 운동 방정식은 손으로 유도한 선형 상미분 방정식 x' = A x + B u + c다.
% 입력 S_k(t) = A_k sin(2π f_k t + φ_k) + b_k를 진동자 상태 (sin, cos)와 상수 상태 1로 붙여
% 자율 선형계 z' = M z를 만들고 z(t) = expm(M t) z(0)로 정확히 푼다.
% 부호 규칙: 각 블록의 토크 t는 B에서 F로 흐른다 (F 절점이 t를 받고 B 절점이 t를 잃는다).
% 출력: benchmarks/data/ab_rotational_reference_A1.csv ... A3.csv (열 이름은 ab_rotational_models.m의 output_names).

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'A1', 'A2', 'A3'};
for k = 1:numel(names)
    spec = ab_rotational_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    [system_matrix, input_matrix, constant, x0, output] = equations(spec);
    states = solve_linear(system_matrix, input_matrix, constant, x0, spec.inputs, times);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        u = input_values(spec.inputs, times(i));
        outputs(i, :) = output(states(i, :)', u);
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['ab_rotational_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [A, B, c, x0, output] = equations(spec)
p = spec.p;
switch spec.name
    case 'A1'
        % x = [θ1; ω1; θ5; ω5]. 절점 1~4는 강체 (관성 J1의 B-F, 간격 블록, 토크 센서). θ4 = θ1 + spacer.
        % 스프링 1 (B = World, F = 1): t1 = −k1 (θ1 − u1), 절점 1이 받는다.
        % 감쇠기 1 (B = 4, F = World): t = −b1 (0 − ω1) = b1 ω1, 강체가 잃는다.
        % 스프링 2 (B = 4, F = 5): t2 = −k2 (θ5 − θ1 − spacer − u2), 강체가 잃고 절점 5가 받는다.
        % 외부 토크 S1은 절점 3이 받는다. 토크 구동기 (B = 1, F = 5): t = S2.
        % 감쇠기 2 (B = 5, F = World): 절점 5가 b2 ω5를 잃는다.
        A = [0, 1, 0, 0;
             (-p.k1 - p.k2) / p.J1, -p.b1 / p.J1, p.k2 / p.J1, 0;
             0, 0, 0, 1;
             p.k2 / p.J3, 0, -p.k2 / p.J3, -p.b2 / p.J3];
        B = [0, 0;
             1 / p.J1, -1 / p.J1;
             0, 0;
             0, 1 / p.J3];
        % 상수 항: t1의 k1 u1, t2의 −k2 (spacer + u2)가 강체에서는 +k2 (spacer + u2)의 반대 부호로 들어간다.
        offset2 = p.spacer + p.u2;
        c = [0;
             (p.k1 * p.u1 - p.k2 * offset2) / p.J1;
             0;
             p.k2 * offset2 / p.J3];
        x0 = [p.phi1; 0; p.phi1 + p.spacer + p.phi2; p.w3];
        output = @(x, u) [x(4), x(3), p.b1 * x(2) - p.k2 * (x(3) - x(1) - offset2), x(3) - x(1)];
    case 'A2'
        % x = [φ3; φ4; ω2; θ1]. φ3 = θ2 − θ1 (스프링 3), φ4 = θ3 − θ2 (스프링 4).
        % 절점 1은 각속도 구동기로 ω1 = S1, 절점 3과 4는 토크 센서로 강체이고 외부 각속도원으로 ω4 = S2.
        % 절점 2에서 관성기 (B = 2, F = World)와 기존 관성은 같은 ω2를 저장한다:
        % (J + Bin) ω2' = −k3 φ3 + k4 φ4 − b_old ω2. Initial Relative Angle은 토크 0.
        A = [0, 0, 1, 0;
             0, 0, -1, 0;
             -p.k3 / (p.J + p.Bin), p.k4 / (p.J + p.Bin), -p.b_old / (p.J + p.Bin), 0;
             0, 0, 0, 0];
        B = [-1, 0;
             0, 1;
             0, 0;
             1, 0];
        c = zeros(4, 1);
        x0 = [p.ira; p.phi4; 0; 0];
        output = @(x, u) [u(2) - u(1), x(1) + x(2), -p.k4 * x(2), x(4) + x(1)];
    case 'A3'
        % x = [θ1; ω1]. J ω1' = S1 − b ω1. 출력 θ는 [X, X + 2π)로 감싼다.
        A = [0, 1;
             0, -p.b / p.J];
        B = [0; 1 / p.J];
        c = zeros(2, 1);
        x0 = [0; p.w0];
        wrap = @(theta) mod(theta - p.wrap, 2 * pi) + p.wrap;
        output = @(x, u) [x(2), wrap(x(1))];
end
end

function states = solve_linear(A, B, c, x0, inputs, times)
% z = [x; sin_1; cos_1; ...; 1]. u_k = A_k sin_k + b_k.
n = numel(x0);
m = size(inputs, 1);
size_z = n + 2 * m + 1;
M = zeros(size_z);
M(1:n, 1:n) = A;
M(1:n, end) = c;
z0 = zeros(size_z, 1);
z0(1:n) = x0;
z0(end) = 1;
for k = 1:m
    amplitude = inputs(k, 1);
    bias = inputs(k, 2);
    omega = 2 * pi * inputs(k, 3);
    phase = inputs(k, 4);
    s = n + 2 * k - 1;
    M(1:n, s) = M(1:n, s) + amplitude * B(:, k);
    M(1:n, end) = M(1:n, end) + bias * B(:, k);
    M(s, s + 1) = omega;
    M(s + 1, s) = -omega;
    z0(s) = sin(phase);
    z0(s + 1) = cos(phase);
end
states = zeros(numel(times), n);
for i = 1:numel(times)
    z = expm(M * times(i)) * z0;
    states(i, :) = z(1:n)';
end
end

function u = input_values(inputs, t)
u = inputs(:, 1) .* sin(2 * pi * inputs(:, 3) * t + inputs(:, 4)) + inputs(:, 2);
end
