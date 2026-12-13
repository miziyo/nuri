function spec = scattered_lookup_models(name)
% 작업 056b: PS Scattered Lookup Table (2D), (3D) 시험 모델 S1~S5의 정의.
% docs/tasks/056b-scattered-lookup-tables.md의 표, benchmarks/scattered_lookup_fixtures.jl과 같다.
% spec.points: 점 좌표 (행 = 점), spec.values: 점의 값 (열), spec.extrap: 'linear' 또는 'nearest'.
% spec.inputs: 행 d = [A, b, ν (Hz), φ (rad)], 입력 u_d(t) = A sin(2πνt + φ) + b.
% 값: 2D f = sin(x) + 0.5 y² − 0.3 x y, 3D f = sin(x) + y z − 0.4 x².
% S1, S4: 뾰족한 껍질 꼭짓점 하나 (붙은 단체가 하나), 경로가 바깥에서 늘 그 꼭짓점에 가장 가깝다.
% S2, S3: 무작위 점 (일반 위치), nearest 외삽, 경로가 바깥에서 꼭짓점을 여러 번 바꾼다.
% S5: S1의 점과 같고, 입력이 t = 0에 점 (2.4, 1.9)에서 시작한다.
spike2 = [6 2; 3.5 1.3; 3.5 2.7; 2.0 0.95; 2.0 3.05; 0.0 0.6; 0.1 3.4; -1 0.5; -1.05 3.5; ...
    0.3 1.4; 1.2 2.6; 2.4 1.9; 0.8 2.1; 1.6 1.4; -0.4 2.4; 2.7 2.5];
random2 = [0.31 1.15; 3.12 3.64; 1.75 0.85; 2.89 1.81; 3.91 3.72; 2.15 0.1; 2 2.4; 0.29 3.8; ...
    1.07 0.92; 2 2.19; 2.72 3.64; 3.21 0.53; 1.52 2.09; 0.26 3; 0 0; 4 0; 4 4; 0 4.2; 2 -0.5];
random3 = [0.36 0.04 1.44; 0.04 0.23 1.2; 0.93 0.63 1.1; 1.45 0.32 1.9; 0.84 1.52 1.97; ...
    0.97 1.64 0.68; 0.03 0.69 0.48; 0.97 0.64 1.59; 1.88 0.22 0.13; 1.7 0.17 0.73; 1.46 1.43 0.14; ...
    0.22 1.2 0.64; 1.79 0.11 0.14; 1.71 0.96 0.58; 0.33 0.8 1.58; 1.26 1.7 1.81; ...
    0 0 0; 2 0 0; 0 2 0; 0 0 2; 1.98 2 2.03];
spike3 = [6 2 2; 3.5 1.3 1.5; 3.5 2.7 1.6; 3.5 2.05 2.8; -1 0.241 0.731; -1 3.807 0.962; ...
    -1 2.129 3.96; 1.2 0.912 1.174; 1.3 3.059 1.386; 1.1 2.087 3.29; 0.2 1.6 1.7; 0.6 2.3 2.4; ...
    1.9 1.7 1.8; 0.9 2 1.5; 2.6 2.1 2; -0.3 2.5 1.8; 1.2 1.5 2.4];
value2 = @(p) sin(p(:, 1)) + 0.5 * p(:, 2).^2 - 0.3 * p(:, 1) .* p(:, 2);
value3 = @(p) sin(p(:, 1)) + p(:, 2) .* p(:, 3) - 0.4 * p(:, 1).^2;
switch name
    case 'S1'
        spec = struct('points', spike2, 'values', value2(spike2), 'extrap', 'linear', ...
            'inputs', [3.3 3 1.0 0; 0.3 2 1.5 0.7]);
    case 'S2'
        spec = struct('points', random2, 'values', value2(random2), 'extrap', 'nearest', ...
            'inputs', [3.5 2 0.6 0; 3.2 2 0.85 0.4]);
    case 'S3'
        spec = struct('points', random3, 'values', value3(random3), 'extrap', 'nearest', ...
            'inputs', [1.6 1 0.5 0; 1.5 1 0.7 0.3; 1.4 1 0.9 0.6]);
    case 'S4'
        spec = struct('points', spike3, 'values', value3(spike3), 'extrap', 'linear', ...
            'inputs', [3.3 3 1.0 0; 0.12 2.01 1.5 0.7; 0.12 1.97 1.2 0.2]);
    case 'S5'
        spec = struct('points', spike2, 'values', value2(spike2), 'extrap', 'linear', ...
            'inputs', [3.4 2.4 1.0 0; 0.2 1.9 1.5 0]);
    otherwise
        error('unknown model %s', name);
end
end
