function wheel_axle_ab_pb_reference(output_folder)
% 작업 057e: Wheel and Axle (AB-PB) 시험 모델 W1, W2의 독립 기준해를 행렬 지수로 구해 CSV로 쓴다.
% 사용: wheel_axle_ab_pb_reference()              -> benchmarks/data/wheel_axle_ab_pb_reference_W1.csv, W2.csv
%       wheel_axle_ab_pb_reference(output_folder) -> 그 폴더에 같은 이름으로
% 바퀴 식: 축의 각속도 ω와 Rt의 속도 v는 v = o R ω (o = ±1), Br 토크는 τ_w = −o R q (q는 Rt에서 바퀴로 들어가는 힘).
% 관성과 질량이 바퀴로 묶이므로 일반 좌표 θ 하나로 쓴다: (J + m R²) θ'' = 일반화 힘.
% 입력 τ(t) = A sin(Ω t + φ) + b, Ω = 2π f. 보조 상태 s = sin(Ω t + φ), c = cos(Ω t + φ), 상수 1을 더한
% 선형 상미분 방정식 z' = M z를 z(t) = expm(M t) z(0)으로 푼다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'W1', 'W2'};
for k = 1:numel(names)
    spec = wheel_axle_ab_pb_models(names{k});
    p = spec.p;
    A = spec.inputs(1, 1);
    b = spec.inputs(1, 2);
    Omega = 2 * pi * spec.inputs(1, 3);
    phi = spec.inputs(1, 4);
    effective_inertia = p.J + p.m * p.R^2;
    ratio = p.orientation * p.R;
    % z = [θ, ω, s, c, 1]
    M = zeros(5);
    M(1, 2) = 1;
    M(3, 4) = Omega;
    M(4, 3) = -Omega;
    switch names{k}
        case 'W1'
            % J ω' = τ − b_r ω + τ_w, m v' = −q − b_t v − m g sinβ, v = R ω, θ(0) = 0.
            gravity_force = p.m * p.g * sind(p.beta_deg);
            M(2, 2) = -(p.b_r + p.b_t * ratio^2) / effective_inertia;
            M(2, 3) = A / effective_inertia;
            M(2, 5) = (b - ratio * gravity_force) / effective_inertia;
            z0 = [0; 0; sin(phi); cos(phi); 1];
        case 'W2'
            % x = x0 + o R (θ − θ0), J ω' = τ − k_r θ + τ_w, m v' = −q − k_t (x − rest) − b_t v.
            M(2, 1) = -(p.k_r + p.k_t * ratio^2) / effective_inertia;
            M(2, 2) = -p.b_t * ratio^2 / effective_inertia;
            M(2, 3) = A / effective_inertia;
            M(2, 5) = (b - p.k_t * ratio * (p.x0 - ratio * p.theta0 - p.rest)) / effective_inertia;
            z0 = [p.theta0; 0; sin(phi); cos(phi); 1];
    end
    times = linspace(0, spec.t_end, spec.n_out)';
    data = zeros(numel(times), 1 + numel(spec.output_names));
    for i = 1:numel(times)
        z = expm(M * times(i)) * z0;
        dz = M * z;
        theta = z(1);
        omega = z(2);
        switch names{k}
            case 'W1'
                % 힘 센서는 Rt에서 질량으로 전달되는 힘 m v' + b_t v + m g sinβ를 잰다.
                force = p.m * ratio * dz(2) + p.b_t * ratio * omega + gravity_force;
                data(i, :) = [times(i), omega, theta, force, ratio * omega];
            case 'W2'
                x = p.x0 + ratio * (theta - p.theta0);
                data(i, :) = [times(i), theta, ratio * omega, x];
        end
    end
    file_id = fopen(fullfile(output_folder, ['wheel_axle_ab_pb_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end
