function pb_translational_reference(output_folder)
% 작업 057b: 시험 모델 P1~P3의 독립 기준해. Simscape를 쓰지 않는다.
% 운동 방정식은 손으로 유도한 선형 상미분 방정식 x' = A x + B u + c다.
% 입력 S_k(t) = A_k sin(2π f_k t + φ_k) + b_k를 진동자 상태 (sin, cos)와 상수 상태 1로 붙여
% 자율 선형계 z' = M z를 만들고 z(t) = expm(M t) z(0)로 정확히 푼다.
% 부호 규칙: 각 블록의 힘 f는 B에서 F로 흐른다 (F 절점이 f를 받고 B 절점이 f를 잃는다).
% 질량의 중력 항: 질량 m은 −m g sin β의 힘을 받는다. g와 β는 Properties 블록에서 퍼진 값이다.
% 출력: benchmarks/data/pb_translational_reference_P1.csv ... P3.csv (열 이름은 pb_translational_models.m의 output_names).

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'P1', 'P2', 'P3'};
for k = 1:numel(names)
    spec = pb_translational_models(names{k});
    times = linspace(0, spec.t_end, spec.n_out)';
    [system_matrix, input_matrix, constant, x0, output] = equations(spec);
    states = solve_linear(system_matrix, input_matrix, constant, x0, spec.inputs, times);
    outputs = zeros(numel(times), numel(spec.output_names));
    for i = 1:numel(times)
        u = input_values(spec.inputs, times(i));
        outputs(i, :) = output(states(i, :)', u);
    end
    data = [times, outputs];
    file_id = fopen(fullfile(output_folder, ['pb_translational_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function [A, B, c, x0, output] = equations(spec)
p = spec.p;
switch spec.name
    case 'P1'
        % x = [x1; vA; x4; v4]. 절점 1~3은 강체 (Mass With Length의 B-F, 힘 센서). x3 = x1 + L.
        % 경사 중력 G = g sin β는 두 질량 모두에 걸린다 (Properties는 절점 4, 스프링으로 퍼진다).
        % 스프링 1 (B = World, F = 1): f1 = −k1 (x1 − r1), 강체가 받는다.
        % 감쇠기 1 (B = 3, F = World): 강체가 b1 vA를 잃는다.
        % 스프링 2 (B = 3, F = 4): f2 = −k2 (x4 − x1 − L − r2), 강체가 잃고 절점 4가 받는다.
        % 외부 힘 S1은 절점 2가 받는다. 힘 구동기 (B = 1, F = 4): f = S2.
        % 감쇠기 2 (B = 4, F = World): 절점 4가 b2 v4를 잃는다.
        G = p.g * sind(p.beta_deg);
        offset2 = p.L + p.r2;
        A = [0, 1, 0, 0;
             (-p.k1 - p.k2) / p.m1, -p.b1 / p.m1, p.k2 / p.m1, 0;
             0, 0, 0, 1;
             p.k2 / p.m3, 0, -p.k2 / p.m3, -p.b2 / p.m3];
        B = [0, 0;
             1 / p.m1, -1 / p.m1;
             0, 0;
             0, 1 / p.m3];
        c = [0;
             (p.k1 * p.r1 - p.k2 * offset2) / p.m1 - G;
             0;
             p.k2 * offset2 / p.m3 - G];
        x0 = [p.l1; 0; p.l1 + p.L + p.l2; p.v3];
        output = @(x, u) [x(4), x(3), p.b1 * x(2) - p.k2 * (x(3) - x(1) - offset2), x(3) - x(1)];
    case 'P2'
        % x = [x1; x2; v2; x4]. 절점 1은 속도 구동기로 v1 = S1, 절점 3과 4는 힘 센서로 강체이고
        % 외부 속도원으로 v4 = S2. 절점 2의 PB 질량과 기존 질량은 Interface로 같은 v2를 가진다:
        % (m2 + M) v2' = −k3 (x2 − x1) + k4 (x4 − x2 − r4) − b_old v2. Initial Length는 힘 0.
        % Properties 블록이 없으므로 β = 0이고 중력 항은 0이다.
        A = [0, 0, 0, 0;
             0, 0, 1, 0;
             p.k3 / (p.m2 + p.M), (-p.k3 - p.k4) / (p.m2 + p.M), -p.b_old / (p.m2 + p.M), p.k4 / (p.m2 + p.M);
             0, 0, 0, 0];
        B = [1, 0;
             0, 0;
             0, 0;
             0, 1];
        c = [0; 0; -p.k4 * p.r4 / (p.m2 + p.M); 0];
        x0 = [0; p.l3; 0; p.l3 + p.l4];
        output = @(x, u) [u(2) - u(1), x(4) - x(1), -p.k4 * (x(4) - x(2) - p.r4), x(2)];
    case 'P3'
        % x = [x1; v1; x3; v3; s; v2]. g와 β는 Properties (절점 1)에서 퍼진다.
        % 절점 3은 World를 거쳐 같은 g, β를 받는다. 절점 2는 Interface 너머에 있어 중력 항이 0이다.
        % 기존 영역 스프링과 감쇠기 (R = m1, C = m2)는 Interface로 v_m1 = v1, v_m2 = v2:
        % 변형 s' = v1 − v2, 절점 1이 k_old s + b_old (v1 − v2)를 잃고 절점 2가 받는다.
        G = p.g * sind(p.beta_deg);
        A = [0, 1, 0, 0, 0, 0;
             -p.ka / p.ma, -p.b_old / p.ma, 0, 0, -p.k_old / p.ma, p.b_old / p.ma;
             0, 0, 0, 1, 0, 0;
             0, 0, -p.kc / p.mc, 0, 0, 0;
             0, 1, 0, 0, 0, -1;
             0, p.b_old / p.mb, 0, 0, p.k_old / p.mb, -p.b_old / p.mb];
        B = [0; 0; 0; 0; 0; 1 / p.mb];
        c = [0; -G; 0; -G; 0; 0];
        x0 = [p.la; 0; p.lc; 0; 0; 0];
        output = @(x, u) [x(1), x(3), x(6)];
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
