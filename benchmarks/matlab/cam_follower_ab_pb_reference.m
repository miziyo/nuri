function cam_follower_ab_pb_reference(output_folder)
% 작업 057f: Cam and Follower (AB-PB) 시험 모델 C1, C2의 독립 기준해를 ode89로 구해 CSV로 쓴다.
% 사용: cam_follower_ab_pb_reference()              -> benchmarks/data/cam_follower_ab_pb_reference_C1.csv, C2.csv
%       cam_follower_ab_pb_reference(output_folder) -> 그 폴더에 같은 이름으로
% 캠 식: v_Ft − v_Bt = D(θ) ω. D는 길이 표의 가중 중심 차분 (양쪽에 3점을 감아 붙임)을 makima로 보간한 값,
%   θ는 mod 2π로 감는다. 길이 표 L은 양쪽에 2점을 감아 붙여 makima로 보간하고 시작 위치 x_Ft(0) − x_Bt(0) = L(θ(0))에 쓴다.
% 축 각 θ(t) = θ0 + b t + (A/Ω)(cos φ − cos(Ω t + φ)) (입력 ω = A sin(Ω t + φ) + b의 적분).
% 풀이기: ode89, RelTol 1e-13, AbsTol 1e-15.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
names = {'C1', 'C2'};
for k = 1:numel(names)
    spec = cam_follower_ab_pb_models(names{k});
    p = spec.p;
    tables = cam_tables(spec.angles, spec.lengths);
    A = spec.inputs(1, 1);
    b = spec.inputs(1, 2);
    Omega = 2 * pi * spec.inputs(1, 3);
    phi = spec.inputs(1, 4);
    omega = @(t) A * sin(Omega * t + phi) + b;
    angle = @(t) p.theta0 + b * t + A / Omega * (cos(phi) - cos(Omega * t + phi));
    rate = @(t) cam_rate(tables, angle(t)) * omega(t);
    times = linspace(0, spec.t_end, spec.n_out)';
    options = odeset('RelTol', 1e-13, 'AbsTol', 1e-15);
    x1_start = cam_length(tables, p.theta0);
    switch names{k}
        case 'C1'
            % z = [x1, x2, v2]. 질량 m: m v2' = −k1 (x2 − x1 − rest1) − k2 (x2 − rest2) − b v2.
            ode = @(t, z) [rate(t); z(3); (-p.k1 * (z(2) - z(1) - p.rest1) - p.k2 * (z(2) - p.rest2) - p.b * z(3)) / p.m];
            z0 = [x1_start; x1_start + p.rest1; 0];
            [~, z] = ode89(ode, times, z0, options);
            data = [times, z(:, 1), z(:, 3), z(:, 2)];
        case 'C2'
            % z = [x1]. 힘 센서 (Ft → 스프링·감쇠기)는 k (x1 − rest) + b v1를 잰다 (센서는 B에서 F로 흐르는 힘을 잰다).
            ode = @(t, z) rate(t);
            [~, z] = ode89(ode, times, x1_start, options);
            velocity = arrayfun(rate, times);
            force = p.k * (z(:, 1) - p.rest) + p.b * velocity;
            data = [times, z(:, 1), force, velocity, arrayfun(angle, times)];
    end
    file_id = fopen(fullfile(output_folder, ['cam_follower_ab_pb_reference_' names{k} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
end
end

function tables = cam_tables(angles, lengths)
% 감아 붙인 각 표, 길이 표, 길이의 가중 중심 차분 표.
full_period = 2 * pi;
tables.angles = [angles(end - 1:end) - full_period, angles, angles(1:2) + full_period];
tables.lengths = [lengths(end - 1:end), lengths, lengths(1:2)];
wide_angles = [angles(end - 2:end) - full_period, angles, angles(1:3) + full_period];
wide_lengths = [lengths(end - 2:end), lengths, lengths(1:3)];
step_before = wide_angles(2:end - 1) - wide_angles(1:end - 2);
step_after = wide_angles(3:end) - wide_angles(2:end - 1);
difference_before = wide_lengths(2:end - 1) - wide_lengths(1:end - 2);
difference_after = wide_lengths(3:end) - wide_lengths(2:end - 1);
tables.rates = step_before ./ (step_before + step_after) .* difference_after ./ step_after + ...
    step_after ./ (step_before + step_after) .* difference_before ./ step_before;
end

function value = cam_length(tables, angle)
value = makima(tables.angles, tables.lengths, mod(angle, 2 * pi));
end

function value = cam_rate(tables, angle)
value = makima(tables.angles, tables.rates, mod(angle, 2 * pi));
end
