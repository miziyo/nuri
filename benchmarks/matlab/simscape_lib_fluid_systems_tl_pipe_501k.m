function simscape_lib_fluid_systems_tl_pipe_501k(folder)
% 작업 501k (lib_fluid_systems): Fluids Pipe (TL)의 남은 선택지를 섞은 동적 시험 모델 4개.
% 사용: simscape_lib_fluid_systems_tl_pipe_501k()  -> benchmarks/data/simscape_lib_fluid_systems_tl_pipe_501k_K*.csv
% 회로와 저장 함수는 simscape_lib_fluid_systems_tl_pipe_501k_probe('save', ...)이다.
%   저장조 A (압력 pa, 온도 ta) - Pipe (TL) - 저장조 B (pb, tb), 열 포트에 온도 원천 (th). 입력은 꺾은선이다.
% 관: 사용자 지정 단면 1e-4 m^2, 수력 지름 0.0113 m, 시작 0.25 MPa, 320 K. 물성은 Nuri 물 표, 섞인 공기 0.
% 출력 간격은 0.005 s, 풀이는 ode15s (RelTol 1e-9, 최대 걸음 1e-3 s)다.
if nargin < 1
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
warning('off', 'all');
time = (0:0.005:2)';
ramp = @(t, v) interp1(t, v, time);
choice = @(kind, name) ['fluids.thermal_liquid.pipes_fittings.enum.' kind '.' name];
heat = @(name) {'heat_transfer_spec', choice('HeatTransferSpec', name)};
friction = @(name) {'pressure_loss_spec', choice('PressureLossSpec', name)};
flexible = @(name) {'wall_spec', choice('wall_spec', 'flexible'), 'vol_expansion_spec', choice('VolumeExpansionSpec', name)};
base = {'pipe_length', '4', 'cross_section_geometry', choice('CrossSectionGeometry', 'Custom'), 'area', '1e-4', 'Dh', '0.0113', ...
    'p0_vec', '0.25', 'T0_vec', '320'};
save_case = @(name, parameters, signals) simscape_lib_fluid_systems_tl_pipe_501k_probe('save', folder, name, parameters, signals, time);
supply = struct('pa', ramp([0 0.5 1 1.5 2], [2.8e5 1.2e6 1.2e6 4e5 6e5]), 'pb', ramp([0 1 1.5 2], [2.5e5 2.5e5 1.5e5 2e5]), ...
    'ta', ramp([0 0.5 1 2], [330 330 345 335]), 'tb', 310, 'th', ramp([0 1 2], [350 350 300]));

% K1: 분할 2, 유체 관성, 탄성 벽 (두께 1 mm, 0.5 GPa), Dittus-Boelter, 높이 +2 m.
save_case('K1', [base, {'num_segments', '2', 'inertia', 'true', 'mdot0', '0.05', 'elevation_gain', '2', 'wall_thickness', '0.001', ...
    'elastic_modulus', '0.5'}, flexible('Material'), heat('DittusBoelter')], supply);
% K2: 분할 2, 공칭 마찰, 공칭 열전달, 면적 이득 벽과 열팽창 (2e-4 1/K, 0.05 s). 공칭 마찰은
%     시작 유량이 0이면 풀이가 멈추므로 시작 압력을 분할마다 0.49, 0.37 MPa로 둔다.
start = supply;
start.pa = ramp([0 0.5 1 1.5 2], [6e5 1.2e6 1.2e6 6e5 8e5]);
save_case('K2', [base, {'num_segments', '2', 'area_pressure_gain', '2e-6', 'thermal_expansion', 'true', 'alpha_L_wall', '200', ...
    'wall_time_constant', '0.05', 'mdot_nominal', '[0.05 0.3]', 'p_diff_nominal', '[0.004 0.05]', 'T_in_nominal', '[300 320]', ...
    'T_out_nominal', '[318 330]', 'T_wall_nominal', '[320 360]', 'p0_vec', '[0.49 0.37]', 'T0_vec', '[320 320]'}, friction('Nominal'), flexible('Area'), heat('Nominal')], start);
% K3: 압축성 없음, Colburn 표, 높이 -3 m.
save_case('K3', [base, {'dynamic_compressibility', 'false', 'elevation_gain', '-3'}, heat('TabulatedColburn')], supply);
% K4: 분할 3, 표 마찰, Nu(Re, Pr) 표, 지름 이득 벽.
save_case('K4', [base, {'num_segments', '3', 'diameter_pressure_gain', '1e-3', 'Re_Nu_TLU', '[100 1000 20000]', 'Pr_Nu_TLU', '[2.5 3.0 3.4]', ...
    'Nu_TLU', '[4 5 6; 8 10 13; 100 130 150]'}, friction('Tabulated'), flexible('Diameter'), heat('TabulatedNusselt')], supply);
end
