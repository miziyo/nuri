function simscape_lib_fluid_systems_sh_low_pressure_probe(varargin)
% 작업 505k (lib_fluid_systems): Hydraulics (SH) 저압 블록 8개와 관로 3개의 탐침.
% 사용: simscape_lib_fluid_systems_sh_low_pressure_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_sh_low_pressure_probe_*.csv
%       simscape_lib_fluid_systems_sh_low_pressure_probe('save', 폴더, 이름, elements, signals, time, columns, options)
%         -> 회로를 풀고 columns의 기록을 csv로 쓴다 (동적 시험 스크립트가 쓴다)
%       simscape_lib_fluid_systems_sh_low_pressure_probe('fluids', 폴더)
%         -> Hydraulic Fluid 블록의 24가지 유체 물성을 sh_fluid_properties.csv로 쓴다.
%            MathWorks 자료이므로 저장소에 넣지 않는다. git이 무시하는 local/ 아래 폴더를 준다.
% 회로를 만드는 함수는 simscape_lib_fluid_systems_sh_pumps_motors_probe('run', ...)이다.
% 압력, 유량, 높이, 각속도를 강제한다. 압력은 계기 압력, 유량은 부피 유량이다. 유체는 Custom Hydraulic Fluid 기본값이다.
% 정적 탐침은 시각 k부터 k + 0.9까지 k번째 점을 유지하고, 시각 k + 0.9의 값을 쓴다.
% 파일 이름 끝의 번호가 변형 번호다. 매개변수는 아래 각 탐침 함수에 있다.
if nargin > 0 && strcmp(varargin{1}, 'save')
    save_case(varargin{2:end});
    return
end
if nargin > 0 && strcmp(varargin{1}, 'fluids')
    save_fluids(varargin{2});
    return
end
folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if nargin > 0
    folder = varargin{1};
end
warning('off', 'all');
rng(3);
probe_resistive_pipes(folder);
probe_rotating_pipe(folder);
probe_tanks(folder);
probe_pipes(folder);
probe_vertical_pipe(folder);
end

function probe_resistive_pipes(folder)
count = 250;
drop = sign(rand(count, 1) - 0.5) .* 10.^(1 + 5.5 * rand(count, 1));
pa = 1e5 + max(drop, 0);
pb = 1e5 + max(-drop, 0);
ports = {'A', 'pa', 'B', 'pb'};
pressures = {'pa', 'p', pa; 'pb', 'p', pb};
columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'flow_rate', 'm^3/s', 'q_m3_s'};
variants = {{'elevation_A', '3', 'elevation_B', '-2'}, [noncircular(), {'elevation_A', '-1', 'elevation_B', '4', 'g', '9.7'}]};
for n = 1:2
    hold_case(folder, sprintf('resistive_pipe%d', n), {'x', 'sh_lib', 'Resistive Pipe LP', variants{n}, ports}, pressures, columns);
end
height = 10 * (rand(count, 2) - 0.5);
hold_case(folder, 'resistive_pipe_variable1', {'x', 'sh_lib', 'Resistive Pipe LP with Variable Elevation', {}, ...
    [ports, {'el_A', 'za', 'el_B', 'zb'}]}, [pressures; {'za', 'm', height(:, 1); 'zb', 'm', height(:, 2)}], ...
    [columns; {'el_A', 'm', 'z_A_m'; 'el_B', 'm', 'z_B_m'}]);
end

function parameters = noncircular()
parameters = {'cs_type', '2', 'area', '2e-4', 'D_h', '8e-3', 's_factor', '50', 'length', '3', 'length_ad', '0.5', ...
    'roughness', '5e-5', 'Re_lam', '1500', 'Re_turb', '5000'};
end

function probe_rotating_pipe(folder)
count = 250;
drop = sign(rand(count, 1) - 0.5) .* 10.^(6 * rand(count, 1));
spin = 400 * (rand(count, 1) - 0.5);
variants = {{}, {'area', '3e-5', 'r_B', '0.05', 'C_d', '0.7', 'Re_cr', '200'}};
for n = 1:2
    hold_case(folder, sprintf('rotating_pipe%d', n), {'x', 'sh_lib', 'Rotating Pipe', variants{n}, {'A', 'pa', 'B', 'pb', 'W', 'w'}}, ...
        {'pa', 'p', max(drop, 0); 'pb', 'p', max(-drop, 0); 'w', 'rad/s', spin}, ...
        {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'W', 'rad/s', 'w_rad_s'; 'or.q', 'm^3/s', 'q_m3_s'; ...
        'centrifugal_pr.P', 'Pa', 'p_centrifugal_Pa'});
end
end

function probe_tanks(folder)
count = 250;
flow = {'q', 'q', sign(rand(count, 1) - 0.5) .* 10.^(-9 + 7 * rand(count, 1))};
start = @(volume) {'volume_specify', 'on', 'volume_priority', 'High', 'volume_unit', 'm^3', 'volume', volume};
variants = {{}, {'press', '1e4', 'fluid_level', '2.5', 'pipe_diam', '0.012', 'loss_coeff', '2.5', 'g', '9.7'}};
for n = 1:2
    hold_case(folder, sprintf('constant_head_tank%d', n), {'x', 'sh_lib', 'Constant Head Tank', [variants{n}, start('100')], {'T', 'q'}}, ...
        flow, {'T.p', 'Pa', 'p_T_Pa'; 'q_tank', 'm^3/s', 'q_m3_s'; 'V', 'm^3', 'volume_m3'});
end
columns = {'T.p', 'Pa', 'p_T_Pa'; 'flow_rate', 'm^3/s', 'q_m3_s'; 'V', 'm^3', 'volume_m3'; 'level', 'm', 'level_m'};
variants = {{}, {'press', '1e4', 'tank_area', '50', 'pipe_diam', '0.012', 'loss_coeff', '2.5', 'g', '9.7', 'min_level', '0.5'}};
for n = 1:2
    hold_case(folder, sprintf('tank%d', n), {'x', 'sh_lib', 'Tank', [variants{n}, start('100')], {'T', 'q'}}, flow, columns);
end
% 표 방식: 액체를 일정하게 넣어 표 전체와 바깥을 지난다. 변형 1-4는 보간 (1, 2)과 외삽 (1, 2)의 조합이다.
time = (0:0.01:2)';
for n = 1:4
    save_case(folder, sprintf('probe_tank_level%d', n), {'x', 'sh_lib', 'Tank', [{'level_spec', '2', 'interp_method', ...
        num2str(1 + (n > 2)), 'extrap_method', num2str(2 - mod(n, 2))}, start('1e-3')], {'T', 'q'}}, {'q', 'q', 0.04 + 0 * time}, ...
        time, columns, {'MaxStep', '1e-3'});
end
% 빈 탱크: 액체가 0 아래로 내려간 뒤 다시 들어온다.
save_case(folder, 'probe_tank_empty1', {'x', 'sh_lib', 'Tank', [{'tank_area', '0.1', 'min_level', '2e-3'}, start('4e-4')], {'T', 'q'}}, ...
    {'q', 'q', interp1([0 0.5 1 1.5 2], [0 0 -1e-3 -1e-3 2e-3], time)}, time, columns, {'MaxStep', '1e-3'});
end

function probe_pipes(folder)
time = (0:0.005:2)';
ramp = @(t, v) interp1(t, v, time);
ports = {'A', 'pa', 'B', 'pb'};
pressures = {'pa', 'p', ramp([0 0.5 1 1.5 2], [0 2e6 2e6 -5e4 1e5]); 'pb', 'p', ramp([0 0.5 1 1.5 2], [0 0 1e6 1e6 0])};
options = {'MaxStep', '1e-3'};
elevation = {'elevation_A', '3', 'elevation_B', '-2'};
flexible = 'foundation.enum.chamber_spec.flexible';
run = @(name, block, parameters, tube, count) save_case(folder, ['probe_' name], {'x', 'sh_lib', block, parameters, ports}, pressures, ...
    time, pipe_columns(tube, count, any(strcmp(parameters, 'wall_type'))), options);
run('pipe_lp1', 'Hydraulic Pipe LP', elevation, 'pipe', 0);
run('pipe_lp2', 'Hydraulic Pipe LP', [elevation, {'wall_type', '2', 'pr_r_coef', '2e-10', 'time_const', '0.05', 'p0', '2e5'}], 'pipe', 0);
run('pipe_lp3', 'Hydraulic Pipe LP', [noncircular(), {'elevation_A', '-1', 'elevation_B', '4', 'k_sh', '1.2'}], 'pipe', 0);
run('pipeline1', 'Hydraulic Pipeline', {}, 'tube', 0);
run('pipeline2', 'Hydraulic Pipeline', {'wall_type', flexible, 'pr_r_coef', '2e-10', 'time_const', '0.05', 'initial_pressure', '2e5'}, 'tube', 0);
run('pipeline3', 'Hydraulic Pipeline', [noncircular(), {'k_sh', '1.2'}], 'tube', 0);
run('segmented_pipe_lp1', 'Segmented Pipe LP', elevation, 'drop', 1);
run('segmented_pipe_lp2', 'Segmented Pipe LP', [elevation, {'segm_num', '2', 'wall_type', flexible, 'p0_vec', '[1e5 2e5]', 'q0', '1e-4'}], 'drop', 2);
run('segmented_pipeline1', 'Segmented Pipeline', {}, 'q', 1);
run('segmented_pipeline2', 'Segmented Pipeline', {'segm_num', '2', 'wall_type', flexible, 'init_pr_option', ...
    'sh.pipelines.enum.pipelinePresSpec.custom', 'initial_pressure_vector', '[1e5 2e5]', 'initial_flow_rate', '1e-4'}, 'q', 2);
heights = {'za', 'm', ramp([0 1 2], [0 3 -1]); 'zb', 'm', ramp([0 1 2], [0 0 2])};
save_case(folder, 'probe_pipe_lp_variable1', {'x', 'sh_lib', 'Hydraulic Pipe LP with Variable Elevation', {}, ...
    [ports, {'el_A', 'za', 'el_B', 'zb'}]}, [pressures; heights], time, ...
    [pipe_columns('pipe', 0, false); {'el_A', 'm', 'z_A_m'; 'el_B', 'm', 'z_B_m'}], options);
end

function columns = pipe_columns(tube, count, compliant)
% 관의 기록 목록. count = 0이면 관 2개와 체적실 1개, 그 밖에는 구간 수다 (저항 관과 관성은 count + 1개).
columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'};
if count == 0
    flow = struct('pipe', 'flow_rate', 'tube', 'q');
    columns = [columns; {[tube '_A.' flow.(tube)], 'm^3/s', 'q_A_m3_s'; [tube '_B.' flow.(tube)], 'm^3/s', 'q_B_m3_s'}];
    chambers = {'chamber'};
else
    flow = struct('drop', 'flow_rate', 'q', 'q');
    chambers = cell(1, count);
    for k = 1:count
        chambers{k} = sprintf('chamber(%d)', k);
    end
    for k = 1:count + 1
        columns = [columns; {sprintf('tube(%d).%s', k, flow.(tube)), 'm^3/s', sprintf('q_%d_m3_s', k)}]; %#ok<AGROW>
    end
end
for k = 1:numel(chambers)
    columns = [columns; {[chambers{k} '.pressure'], 'Pa', sprintf('p_chamber_%d_Pa', k)}]; %#ok<AGROW>
    if compliant
        columns = [columns; {[chambers{k} '.diameter_incr'], 'm', sprintf('diameter_increase_%d_m', k)}]; %#ok<AGROW>
    end
end
end

function probe_vertical_pipe(folder)
% 관 1: 지름 0.05 m, 길이 6 + 2 m, 높이 5와 2 m. 최소 체적은 기본값 1e-4 m^3 (변형 4는 1e-3).
time = (0:0.05:40)';
ramp = @(t, v) interp1(t, v, time);
small = {'length', '6', 'length_ad', '2', 'elevation_A', '5', 'elevation_B', '2', 'd_in', '0.05'};
other = [small, {'cs_type', '2', 'area', '2e-3', 'D_h', '0.03', 's_factor', '50', 'Re_lam', '1500', 'Re_turb', '5000', ...
    'roughness', '2e-4', 'minimum_volume', '1e-3'}];
wires = {'A', 'pa', 'B', 'b', 'V', 'volume'};
run = @(name, parameters, pressure, kind, value, volume) save_case(folder, ['probe_vertical_pipe' name], ...
    {'x', 'sh_lib', 'Partially Filled Vertical Pipe LP', parameters, wires}, ...
    {'pa', 'p', pressure + 0 * time; 'b', kind, value; 'volume', 'm^3', volume}, time, vertical_columns(), {'MaxStep', '1e-2'});
% 1: 탱크가 비어 있다. B의 압력으로 비우고, 빈 채로 두고, 다시 채워 넘친다.
run('1', small, 0, 'p', ramp([0 10 25 40], [2.5e4 0 0 4e4]), 0 * time);
% 2: 관이 차 있고 탱크에 액체가 있다. B의 유량을 양쪽으로 바꾼다 (층류, 전이, 난류).
run('2', other, 1e4, 'q', ramp([0 40], [-6e-3 6e-3]), 5e-3 + 0 * time);
% 3: 비우는 동안 탱크 액체 체적이 최소 체적을 지난다.
run('3', small, 2e3, 'p', ramp([0 40], [2.4e4 1.2e4]), ramp([0 5 15 25 40], [0 0 2e-4 0 0]));
% 4: 최소 체적 1e-3 m^3이고 빈 관에 압력을 천천히 건다.
run('4', other, 0, 'p', ramp([0 8 15 40], [2.5e4 0 0 1e4]), 0 * time);
end

function columns = vertical_columns()
columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'V', 'm^3', 'tank_volume_m3'; 'L', 'm', 'level_m'; ...
    'flow_rate_A', 'm^3/s', 'q_A_m3_s'; 'flow_rate_B', 'm^3/s', 'q_B_m3_s'; 'pressure_diff', 'Pa', 'pressure_diff_Pa'; ...
    'fr_coefficient', '1', 'friction_factor'};
end

function save_fluids(folder)
% 온도 5 K 간격으로 동점성 계수, 밀도, 체적 탄성 계수를 쓴다. 범위 밖 온도는 건너뛴다.
fluids = sh_stockfluidproperties;
names = fieldnames(fluids);
file_id = fopen(fullfile(folder, 'sh_fluid_properties.csv'), 'w');
fprintf(file_id, 'index,fluid,temperature_degC,viscosity_m2_s,density_kg_m3,bulk_modulus_Pa\n');
for k = 1:numel(names)
    for temperature = -60:5:250
        try
            [viscosity, density, bulk_modulus] = fluids.(names{k}).prop(temperature);
        catch
            continue
        end
        fprintf(file_id, '%d,%s,%g,%.15g,%.15g,%.15g\n', k, names{k}, temperature, viscosity, density, bulk_modulus);
    end
end
fclose(file_id);
end

function hold_case(folder, name, elements, signals, columns)
count = numel(signals{1, 3});
time = reshape([(0:count - 1); (0:count - 1) + 0.9], [], 1);
for k = 1:size(signals, 1)
    signals{k, 3} = repelem(signals{k, 3}(:), 2);
end
save_case(folder, ['probe_' name], elements, signals, time, columns, {'ZeroCrossControl', 'DisableAll'}, 2);
end

function save_case(folder, name, elements, signals, time, columns, options, every)
% every = 2이면 짝수 번째 줄 (유지 구간의 끝)만 쓰고 시각은 쓰지 않는다. 'block:path' 꼴은 x가 아닌 블록의 기록이다.
% 경로의 'tube(2)'는 배열 부품의 두 번째다.
if nargin < 8
    every = 1;
end
log = simscape_lib_fluid_systems_sh_pumps_motors_probe('run', elements, signals, time, options);
record = time;
header = {'t_s'};
for k = 1:size(columns, 1)
    node = log.x;
    path = columns{k, 1};
    if contains(path, ':')
        parts = strsplit(path, ':');
        node = log.(parts{1});
        path = parts{2};
    end
    for part = strsplit(path, '.')
        item = split(part{1}, {'(', ')'});
        node = node.(item{1});
        if numel(item) > 1
            node = node(str2double(item{2}));
        end
    end
    record = [record, node.series.values(columns{k, 2})]; %#ok<AGROW>
    header{end + 1} = columns{k, 3}; %#ok<AGROW>
end
if every == 2
    record = record(2:2:end, 2:end);
    header = header(2:end);
end
file_id = fopen(fullfile(folder, ['simscape_lib_fluid_systems_sh_low_pressure_' name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(header, ','));
fprintf(file_id, [strjoin(repmat({'%.15g'}, 1, size(record, 2)), ',') '\n'], record');
fclose(file_id);
fprintf('%s: %d줄, %d열\n', name, size(record, 1), size(record, 2));
end
