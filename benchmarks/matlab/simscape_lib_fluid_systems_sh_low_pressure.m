function simscape_lib_fluid_systems_sh_low_pressure(folder)
% 작업 505k (lib_fluid_systems): Hydraulics (SH) 저압 블록과 관로의 동적 시험 모델 8개 (블록 11개).
% 사용: simscape_lib_fluid_systems_sh_low_pressure()  -> benchmarks/data/simscape_lib_fluid_systems_sh_low_pressure_*.csv
% 저장 함수는 simscape_lib_fluid_systems_sh_low_pressure_probe('save', ...)이다.
% 입력은 모두 꺾은선이다. 유체는 Custom Hydraulic Fluid 기본값, 압력은 계기 압력이다. 저항은 Linear Hydraulic Resistance다.
% 출력 간격은 0.005 s, 풀이는 ode15s (RelTol 1e-9, 최대 걸음 1e-3 s)다.
if nargin < 1
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
warning('off', 'all');
time = (0:0.005:2)';
ramp = @(t, v) interp1(t, v, time);
options = {'MaxStep', '1e-3'};
save_case = @(name, elements, signals, columns) simscape_lib_fluid_systems_sh_low_pressure_probe('save', folder, name, elements, ...
    signals, time, columns, options);
resistance = @(name, value, from, to) {name, 'fl_lib', 'Linear Hydraulic Resistance', {'resistance', value}, {'A', from, 'B', to}};
chamber = @(node) {'volume', 'fl_lib', 'Constant Volume Hydraulic Chamber', {'ch_volume', '1e-3'}, {'A', node}};
start = @(volume) {'volume_specify', 'on', 'volume_priority', 'High', 'volume_unit', 'm^3', 'volume', volume};
supply = {'pa', 'p', ramp([0 0.3 1 1.3 2], [0 2e6 2e6 -5e4 5e5])};
low_supply = {'pa', 'p', ramp([0 0.3 1 1.3 2], [0 2e5 2e5 0 1e5])};
return_line = {'pt', 'p', 0 * time};
heights = {'za', 'm', ramp([0 0.5 1.5 2], [0 3 -2 0]); 'zb', 'm', ramp([0 1 2], [0 2 1])};
flexible = 'foundation.enum.chamber_spec.flexible';

% 1. Hydraulic Pipe LP: 일정 수위 탱크 (높이 6 m)에서 단면적 0.01 m^2 탱크로 흐른다. 저항 1e8.
save_case('pipe_lp', [{'x', 'sh_lib', 'Hydraulic Pipe LP', {'d_in', '0.02', 'elevation_A', '2'}, {'A', 'a', 'B', 'b'}}; ...
    {'head', 'sh_lib', 'Constant Head Tank', {'fluid_level', '6'}, {'T', 'a'}}; ...
    {'tank', 'sh_lib', 'Tank', [{'tank_area', '0.01'}, start('2e-3')], {'T', 'c'}}; resistance('rb', '1e7', 'b', 'c'); ...
    resistance('rp', '1e8', 'pa', 'b')], low_supply, ...
    {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'chamber.pressure', 'Pa', 'p_chamber_Pa'; 'pipe_A.flow_rate', 'm^3/s', 'q_A_m3_s'; ...
    'pipe_B.flow_rate', 'm^3/s', 'q_B_m3_s'; 'head:V', 'm^3', 'head_volume_m3'; 'tank:V', 'm^3', 'tank_volume_m3'; 'tank:level', 'm', 'tank_level_m'});

% 2. Hydraulic Pipe LP with Variable Elevation: 압력 원천, 저항 1e9, 관, 저항 1e9, 기준.
save_case('pipe_lp_variable', [{'x', 'sh_lib', 'Hydraulic Pipe LP with Variable Elevation', {'wall_type', '2', 'pr_r_coef', '2e-10'}, ...
    {'A', 'a', 'B', 'b', 'el_A', 'za', 'el_B', 'zb'}}; resistance('ra', '1e9', 'pa', 'a'); resistance('rb', '1e9', 'b', 'pt')], ...
    [supply; return_line; heights], {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'chamber.pressure', 'Pa', 'p_chamber_Pa'; ...
    'chamber.diameter_incr', 'm', 'diameter_increase_m'; 'pipe_A.flow_rate', 'm^3/s', 'q_A_m3_s'; 'pipe_B.flow_rate', 'm^3/s', 'q_B_m3_s'});

% 3. Resistive Pipe LP와 높이가 바뀌는 관이 체적 1e-3 m^3의 체적실 양쪽에 있다.
save_case('resistive_pipes', [{'x', 'sh_lib', 'Resistive Pipe LP', {'elevation_B', '3'}, {'A', 'pa', 'B', 'b'}}; ...
    {'second', 'sh_lib', 'Resistive Pipe LP with Variable Elevation', {'length', '2'}, {'A', 'b', 'B', 'pt', 'el_A', 'za', 'el_B', 'zb'}}; ...
    chamber('b')], [supply; return_line; heights], ...
    {'B.p', 'Pa', 'p_B_Pa'; 'flow_rate', 'm^3/s', 'q_1_m3_s'; 'second:flow_rate', 'm^3/s', 'q_2_m3_s'});

% 4. Segmented Pipe LP: 구간 3개, 단단한 벽. 압력 원천, 저항 1e9, 관, 저항 1e9, 기준.
line = @(block, parameters) [{'x', 'sh_lib', block, parameters, {'A', 'a', 'B', 'b'}}; resistance('ra', '1e9', 'pa', 'a'); resistance('rb', '1e9', 'b', 'pt')];
save_case('segmented_pipe_lp', line('Segmented Pipe LP', {'segm_num', '3', 'elevation_A', '4'}), [supply; return_line], segments(3, 'flow_rate', false));

% 5. Hydraulic Pipeline: 단단한 벽.
save_case('pipeline', line('Hydraulic Pipeline', {}), [supply; return_line], {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; ...
    'chamber.pressure', 'Pa', 'p_chamber_Pa'; 'tube_A.q', 'm^3/s', 'q_A_m3_s'; 'tube_B.q', 'm^3/s', 'q_B_m3_s'});

% 6. Segmented Pipeline: 구간 3개, 유연한 벽, 구간마다 다른 시작 압력.
save_case('segmented_pipeline', line('Segmented Pipeline', {'segm_num', '3', 'wall_type', flexible, 'init_pr_option', ...
    'sh.pipelines.enum.pipelinePresSpec.custom', 'initial_pressure_vector', '[1e5 2e5 1e5]'}), [supply; return_line], segments(3, 'q', true));

% 7. Rotating Pipe: 회전하는 관이 체적실을 채우고 저항 1e9로 빠진다.
save_case('rotating_pipe', [{'x', 'sh_lib', 'Rotating Pipe', {'area', '2e-6'}, {'A', 'pa', 'B', 'b', 'W', 'w'}}; chamber('b'); ...
    resistance('rb', '1e9', 'b', 'pt')], [{'pa', 'p', ramp([0 0.5 1 2], [0 5e5 5e5 0])}; return_line; ...
    {'w', 'rad/s', ramp([0 0.5 1 1.5 2], [0 0 1000 1000 0])}], ...
    {'B.p', 'Pa', 'p_B_Pa'; 'or.q', 'm^3/s', 'q_m3_s'; 'centrifugal_pr.P', 'Pa', 'p_centrifugal_Pa'});

% 8. Partially Filled Vertical Pipe LP: B쪽 압력으로 비우고 다시 채워 넘친다.
save_case('vertical_pipe', [{'x', 'sh_lib', 'Partially Filled Vertical Pipe LP', {'length', '3', 'length_ad', '1', 'elevation_A', '3', 'd_in', '0.05'}, ...
    {'A', 'pt', 'B', 'b', 'V', 'volume'}}; resistance('rb', '1e6', 'pa', 'b')], ...
    [{'pa', 'p', ramp([0 0.2 0.9 1.2 2], [2.6e4 1e4 1e4 5e4 5e4])}; return_line; {'volume', 'm^3', ramp([0 1.6 1.7 2], [0 0 1e-2 1e-2])}], ...
    {'B.p', 'Pa', 'p_B_Pa'; 'L', 'm', 'level_m'; 'flow_rate_A', 'm^3/s', 'q_A_m3_s'; 'flow_rate_B', 'm^3/s', 'q_B_m3_s'; ...
    'V', 'm^3', 'tank_volume_m3'});
end

function columns = segments(count, flow, compliant)
columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'};
for k = 1:count
    columns = [columns; {sprintf('chamber(%d).pressure', k), 'Pa', sprintf('p_chamber_%d_Pa', k)}]; %#ok<AGROW>
    if compliant
        columns = [columns; {sprintf('chamber(%d).diameter_incr', k), 'm', sprintf('diameter_increase_%d_m', k)}]; %#ok<AGROW>
    end
end
for k = 1:count + 1
    columns = [columns; {sprintf('tube(%d).%s', k, flow), 'm^3/s', sprintf('q_%d_m3_s', k)}]; %#ok<AGROW>
end
end
