function simscape_lib_fluid_systems_sh_cylinders_probe(varargin)
% 작업 505j (lib_fluid_systems): Hydraulics (SH) 실린더 10개, 축압기 2개, 저장조의 탐침.
% 사용: simscape_lib_fluid_systems_sh_cylinders_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_sh_cylinders_probe_*.csv
%       simscape_lib_fluid_systems_sh_cylinders_probe('save', 폴더, 이름, elements, signals, time, columns, options)
%         -> 회로를 풀고 columns의 기록을 csv로 쓴다 (동적 시험 스크립트가 쓴다)
% 회로를 만드는 함수는 simscape_lib_fluid_systems_sh_pumps_motors_probe('run', ...)이다.
% 압력, 속도, 유량을 강제한다. 압력은 계기 압력, 유량은 부피 유량이다. 유체는 Custom Hydraulic Fluid 기본값이다.
% 정적 탐침은 시각 k부터 k + 0.9까지 k번째 점을 유지하고, 시각 k + 0.9의 값을 쓴다.
% 압축성이 있는 블록에는 압력 원천과 포트 사이에 Linear Hydraulic Resistance (1e9 Pa s/m^3)를 둔다.
% 파일 이름 끝의 번호가 변형 번호다. 매개변수는 아래 각 탐침 함수에 있다.
if nargin > 0 && strcmp(varargin{1}, 'save')
    save_case(varargin{2:end});
    return
end
folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if nargin > 0
    folder = varargin{1};
end
warning('off', 'all');
rng(2);
probe_static(folder);
probe_cushion_motion(folder);
probe_accumulators(folder);
probe_simple(folder);
probe_cylinders(folder);
probe_rotary(folder);
probe_hydraulic_gas(folder);
end

function probe_static(folder)
count = 250;
pa = 3e6 * (rand(count, 1) - 0.2);
pb = 3e6 * (rand(count, 1) - 0.2);
speed = sign(rand(count, 1) - 0.5) .* 10.^(-6 + 6 * rand(count, 1));
speed(1) = 0;
piston = {'A', 'pa', 'B', 'pb', 'C', 'tg', 'R', 'v'};
other = {'frc_preload', '30', 'fr_coef', '3e-6', 'frc_brkwy_coef', '1.8', 'visc_coef', '40', 'trans_coef', '25', 'vel_thr', '2e-3'};
variants = {{}, other};
for n = 1:2
    hold_case(folder, sprintf('friction%d', n), {'x', 'sh_lib', 'Cylinder Friction', variants{n}, piston}, ...
        {'pa', 'p', pa; 'pb', 'p', pb; 'v', 'v', speed}, ...
        {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'R.v', 'm/s', 'v_m_s'; 'friction_force', 'N', 'force_N'});
end

flow = sign(rand(count, 1) - 0.5) .* 10.^(-8 + 6 * rand(count, 1));
variants = {{}, {'press', '1e5', 'init_volume', '100', 'ret_diam', '0.012', 'loss_coeff', '2.5'}};
variants{1} = {'init_volume', '100'};
for n = 1:2
    hold_case(folder, sprintf('reservoir%d', n), {'x', 'sh_lib', 'Reservoir', variants{n}, {'P', 'qp', 'R', 'qr'}}, ...
        {'qp', 'q', 0 * flow - 1e-3; 'qr', 'q', flow}, ...
        {'P.p', 'Pa', 'p_P_Pa'; 'R.p', 'Pa', 'p_R_Pa'; 'flow_rate_ret', 'm^3/s', 'q_R_m3_s'});
end

spin = 400 * (rand(60, 1) - 0.5);
variants = {{}, {'r_o', '0.12', 'r_i', '0.03', 'r_p', '0.05', 'density', '800', 'or', '2'}};
for n = 1:2
    hold_case(folder, sprintf('centrifugal_force%d', n), {'x', 'sh_lib', 'Centrifugal Force in Rotating Cylinder', variants{n}, ...
        {'W', 'w', 'C', 'tg', 'R', 'v'}}, {'w', 'rad/s', spin; 'v', 'v', 0 * spin}, ...
        {'W', 'rad/s', 'w_rad_s'; 'centrifugal_force', 'N', 'force_N'});
end

% 쿠션: 피스톤을 세우고 압력만 바꾼다. 시작 위치는 가변 오리피스 표의 가운데다.
level = 1e6 * rand(count, 1);
drop = [linspace(-3e5, 3e5, 125)'; sign(rand(125, 1) - 0.5) .* 10.^(1 + 5.5 * rand(125, 1))];
other = {'piston_init_pos', '0.03', 'piston_area', '3e-4', 'orifice_area', '2e-6', 'orifice_C_d', '0.65', 'orifice_Re', '40', ...
    'opening', '[-2 5 20 60 80]', 'area', '[.01 .05 2 5 6]', 'var_orif_C_d', '0.6', 'var_orif_Re', '25', 'var_orif_leak', '1e-7', ...
    'check_area', '5e-5', 'check_cr_pr', '0.4e5', 'check_op_pr', '2e5', 'check_C_d', '0.75', 'check_Re', '60', 'check_leak_area', '2e-8'};
variants = {{'piston_init_pos', '10.5e-3'}, other};
for n = 1:2
    hold_case(folder, sprintf('cushion%d', n), {'x', 'sh_lib', 'Cylinder Cushion', variants{n}, piston}, ...
        {'pa', 'p', level + max(drop, 0); 'pb', 'p', level + max(-drop, 0); 'v', 'v', 0 * drop}, ...
        [cushion_columns(); {'plunger.chosen_converter.f', 'N', 'force_N'}]);
end
end

function columns = cushion_columns()
columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'sensor.x', 'm', 'x_m'; ...
    'fx_orifice.q', 'm^3/s', 'q_fixed_m3_s'; 'var_orifice.flow_rate', 'm^3/s', 'q_variable_m3_s'; ...
    'check_vlv.flow_rate', 'm^3/s', 'q_check_m3_s'};
end

function probe_cushion_motion(folder)
% 쿠션의 가변 오리피스 표: 보간 (1 선형, 2 수정 Akima), 외삽 (1 직선, 2 끝값), 방향. p_A = 1e6, p_B = 5e5 Pa.
time = (0:0.01:2)';
speed = interp1([0 0.1 0.9 1 2], [-0.05 -0.1 -0.1 0.15 0.15], time);
settings = [1 1 1; 1 2 1; 2 1 1; 2 2 1; 1 1 2];
for n = 1:size(settings, 1)
    sign_x = 3 - 2 * settings(n, 3);
    parameters = {'var_orif_interp', num2str(settings(n, 1)), 'var_orif_extrap', num2str(settings(n, 2)), ...
        'orient', num2str(settings(n, 3)), 'piston_init_pos', num2str(sign_x * 0.05)};
    save_case(folder, sprintf('probe_cushion_motion%d', n), {'x', 'sh_lib', 'Cylinder Cushion', parameters, ...
        {'A', 'pa', 'B', 'pb', 'C', 'tg', 'R', 'v'}}, {'pa', 'p', 1e6 + 0 * time; 'pb', 'p', 5e5 + 0 * time; 'v', 'v', sign_x * speed}, ...
        time, [cushion_columns(); {'plunger.chosen_converter.f', 'N', 'force_N'; 'plunger.chosen_converter.q', 'm^3/s', 'q_plunger_m3_s'}], ...
        {'MaxStep', '1e-3'});
end
end

function probe_accumulators(folder)
% 1: 가득 참까지, 2: 다른 매개변수, 3: 빈 상태 아래까지 (체적이 음).
time = (0:0.01:2)';
fill = interp1([0 0.1 0.7 0.8 1.9 2], [0 4.257e-3 4.257e-3 -4e-3 -5e-3 0], time);
drain = interp1([0 0.2 1 1.2 2], [0 -1e-4 -1e-4 1e-4 1e-4], time);
empty = @(name) {[name '_specify'], 'on', [name '_priority'], 'High', name, '5e-5'};
gas = {{}, {'capacity', '9e-3', 'dead_volume', '1.5e-3', 'pr_preload', '5e5', 'k_sh', '1.2', 'stiff_coeff', '2e10', ...
    'penetr_coeff', '3e10'}, empty('liquid_volume')};
spring = {{'capacity', '6e-3'}, {'capacity', '7e-3', 'pr_preload', '5e5', 'pr_max', '2e6', 'stiff_coeff', '2e10', ...
    'penetr_coeff', '3e10'}, empty('fluid_volume')};
flows = {fill, fill, drain};
for n = 1:3
    save_case(folder, sprintf('probe_gas_accumulator%d', n), {'x', 'sh_lib', 'Gas-Charged Accumulator', gas{n}, {'A', 'q'}}, ...
        {'q', 'q', flows{n}}, time, {'flow_rate', 'm^3/s', 'q_m3_s'; 'liquid_volume', 'm^3', 'volume_m3'; ...
        'liquid_pressure', 'Pa', 'p_Pa'}, {'MaxStep', '1e-3'});
    save_case(folder, sprintf('probe_spring_accumulator%d', n), {'x', 'sh_lib', 'Spring-Loaded Accumulator', spring{n}, {'A', 'q'}}, ...
        {'q', 'q', flows{n}}, time, {'flow_rate', 'm^3/s', 'q_m3_s'; 'fluid_volume', 'm^3', 'volume_m3'; ...
        'fluid_pressure', 'Pa', 'p_Pa'}, {'MaxStep', '1e-3'});
end
end

function [time, pa, pb, speed] = motion()
% 행정 0.1 m 밖까지 갔다가 돌아온다.
time = (0:0.01:2)';
pa = interp1([0 0.5 1 2], [1e5 2e6 2e6 5e5], time);
pb = interp1([0 0.5 1 2], [2e5 2e5 1e6 1e6], time);
speed = interp1([0 0.4 0.8 1.2 1.6 2], [0 0.2 0.2 -0.25 -0.25 0], time);
end

function item = resistance(name, from, to)
item = {name, 'fl_lib', 'Linear Hydraulic Resistance', {'resistance', '1e9'}, {'A', from, 'B', to}};
end

function probe_simple(folder)
% 단순 실린더 2개. 변형 2는 방향이 반대이고 정지 계수가 1e10이다.
[time, pa, pb, speed] = motion();
other = {'stroke', '0.08', 'init_pos', '0.03', 'penetr_coeff', '1e10', 'or', '2'};
double = {{}, [other {'area_A', '2e-3', 'area_B', '7e-4'}]};
single = {{}, other};
signs = [1 -1];
for n = 1:2
    v = {'v', 'v', signs(n) * speed};
    save_case(folder, sprintf('probe_double_acting_simple%d', n), {'x', 'sh_lib', 'Double-Acting Hydraulic Cylinder (Simple)', ...
        double{n}, {'A', 'pa', 'B', 'pb', 'C', 'tg', 'R', 'v'}}, [{'pa', 'p', pa; 'pb', 'p', pb}; v], time, ...
        {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'velocity', 'm/s', 'v_m_s'; 'piston_pos', 'm', 'x_m'; ...
        'flow_rate_A', 'm^3/s', 'q_A_m3_s'; 'flow_rate_B', 'm^3/s', 'q_B_m3_s'; 'force', 'N', 'force_N'}, {'MaxStep', '1e-3'});
    save_case(folder, sprintf('probe_single_acting_simple%d', n), {'x', 'sh_lib', 'Single-Acting Hydraulic Cylinder (Simple)', ...
        single{n}, {'A', 'pa', 'C', 'tg', 'R', 'v'}}, [{'pa', 'p', pa}; v], time, ...
        {'A.p', 'Pa', 'p_A_Pa'; 'velocity', 'm/s', 'v_m_s'; 'piston_pos', 'm', 'x_m'; 'P', 'm', 'output_m'; ...
        'flow_rate', 'm^3/s', 'q_m3_s'; 'force', 'N', 'force_N'}, {'MaxStep', '1e-3'});
end
end

function probe_cylinders(folder)
% 완전한 실린더 2개. 변형 1-3은 정지 장치 방식 1-3이고, 4는 피스톤 위치를 신호로 받는다.
[time, pa, pb, speed] = motion();
negative = {'or', 'sh.cylinders.enum.MechOrientationTranslational.Negative'};
slow = interp1([0 0.4 0.8 1.2 1.6 2], [0 0.12 0.12 -0.12 -0.12 0], time);
moved = [0; cumsum((slow(1:end - 1) + slow(2:end)) / 2 * 0.01)];
given = {'displacement_spec', 'foundation.enum.DisplacementSpec.InputSignal'};
for n = 1:4
    common = {'transition', '2'};
    v = {'v', 'v', speed};
    single = [common {'hardstop_model', num2str(min(n, 3)), 'init_pos', '0.02', 'init_pressure', '3e5'}];
    double = [common negative {'hardstop_model', num2str(min(n, 3)), 'init_pos', '0.04', 'init_pressure_A', '3e5', ...
        'init_pressure_B', '5e5', 'k_sh', '1.3'}];
    wires = {'C', 'tg', 'R', 'v'};
    s = v;
    d = {'v', 'v', -speed};
    position = {'hs.x', 'm', 'x_m'};
    if n == 4
        single = [common given {'hardstop_model', '1'}];
        double = [single negative];
        wires = [wires {'p_in', 'x'}];
        s = {'v', 'v', slow; 'x', 'm', 0.02 + moved};
        d = {'v', 'v', -slow; 'x', 'm', -0.02 - moved};
        position = {'p_in', 'm', 'x_m'};
    end
    save_case(folder, sprintf('probe_single_acting%d', n), [{'x', 'sh_lib', 'Single-Acting Hydraulic Cylinder', single, ...
        [{'A', 'a'} wires]}; resistance('ra', 'pa', 'a')], [{'pa', 'p', pa}; s], time, ...
        [{'A.p', 'Pa', 'p_A_Pa'}; position; chamber('conv', 'A', 'position', 'f', 'N', 'm'); ...
        {'hs.v', 'm/s', 'v_m_s'; 'hs.f', 'N', 'stop_force_N'}], {'MaxStep', '1e-3'});
    save_case(folder, sprintf('probe_double_acting%d', n), [{'x', 'sh_lib', 'Double-Acting Hydraulic Cylinder', double, ...
        [{'A', 'a', 'B', 'b'} wires]}; resistance('ra', 'pa', 'a'); resistance('rb', 'pb', 'b')], ...
        [{'pa', 'p', pa; 'pb', 'p', pb}; d], time, ...
        [{'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'}; position; chamber('conv_A', 'A', 'position', 'f', 'N', 'm'); ...
        chamber('conv_B', 'B', 'position', 'f', 'N', 'm'); {'hs.v', 'm/s', 'v_m_s'; 'hs.f', 'N', 'stop_force_N'}], {'MaxStep', '1e-3'});
end
end

function columns = chamber(block, name, position, force, force_unit, unit)
label = strrep(force_unit, 'N*m', 'N_m');
kind = 'force';
if strcmp(force_unit, 'N*m')
    kind = 'torque';
end
columns = {[block '.chosen_converter.' position], unit, ['position_' name '_' unit]; ...
    [block '.chosen_converter.volume'], 'm^3', ['volume_' name '_m3']; ...
    [block '.chosen_converter.q'], 'm^3/s', ['q_' name '_m3_s']; ...
    [block '.chosen_converter.' force], force_unit, [kind '_' name '_' label]};
end

function probe_rotary(folder)
% 회전 작동기 2개. 변형 1-3은 정지 장치 방식 1-3이고, 2는 방향이 반대다. 누설 계수 1e-10 m^3/(Pa s).
[time, pa, pb] = motion();
speed = interp1([0 0.4 0.8 1.2 1.6 2], [0 8 8 -9 -9 0], time);
for n = 1:3
    parameters = {'hardstop_model', num2str(n), 'init_ang', '1', 'leak_coeff', '1e-10', 'transition', '0.05', 'stiff', '1e4', ...
        'or', num2str(1 + (n == 2))};
    stop = {'r_stop.phi', 'rad', 'angle_rad'; 'r_stop.w', 'rad/s', 'w_rad_s'; 'r_stop.t', 'N*m', 'stop_torque_N_m'; ...
        'hres.q', 'm^3/s', 'q_leak_m3_s'};
    save_case(folder, sprintf('probe_single_acting_rotary%d', n), [{'x', 'sh_lib', 'Single-Acting Rotary Actuator', parameters, ...
        {'A', 'a', 'S', 'w'}}; resistance('ra', 'pa', 'a')], {'pa', 'p', pa; 'w', 'w', speed}, time, ...
        [{'A.p', 'Pa', 'p_A_Pa'}; chamber('conv', 'A', 'angle', 't_s', 'N*m', 'rad'); stop], {'MaxStep', '1e-3'});
    save_case(folder, sprintf('probe_double_acting_rotary%d', n), [{'x', 'sh_lib', 'Double-Acting Rotary Actuator', parameters, ...
        {'A', 'a', 'B', 'b', 'S', 'w'}}; resistance('ra', 'pa', 'a'); resistance('rb', 'pb', 'b')], ...
        {'pa', 'p', pa; 'pb', 'p', pb; 'w', 'w', speed}, time, ...
        [{'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'}; chamber('conv_A', 'A', 'angle', 't_s', 'N*m', 'rad'); ...
        chamber('conv_B', 'B', 'angle', 't_s', 'N*m', 'rad'); stop], {'MaxStep', '1e-3'});
end
end

function probe_hydraulic_gas(folder)
% H-G 작동기. 기체 쪽은 국부 제한 (1e-5 m^2)을 지나 저장조로 간다. 피스톤은 0.01 -> 0.104 -> -0.004 m로 움직인다.
% 변형 1 비압축, 2 압축, 3 방향 반대와 다른 면적, 위치 표시 FromZero, 환경 압력 지정.
time = (0:0.01:2)';
pa = interp1([0 0.5 1 2], [1e5 2e6 2e6 5e5], time);
speed = interp1([0 0.2 0.8 1.2 1.8 2], [0 0.11875 0.11875 -0.13375 -0.13375 0], time);
negative = {'compressibility', 'true', 'mech_orientation', 'foundation.enum.MechOrientationTranslational.Negative', ...
    'piston_measurement', 'sh.cylinders.enum.PistonMeasurementSpec.FromZero', 'p0_A', '2e5', 'piston_area_B', '0.008', ...
    'environment_spec', 'foundation.enum.pressure_spec.specified', 'p_environment', '0.09'};
variants = {{'compressibility', 'false'}, {'compressibility', 'true'}, negative};
signs = [1 1 -1];
for n = 1:3
    columns = {'A.p', 'Pa', 'p_A_Pa'; 'B.p', 'Pa', 'p_B_Pa'; 'chamber_B.p_I', 'Pa', 'p_gas_Pa'; 'chamber_B.T_I', 'K', 'T_gas_K'; ...
        'chamber_B.volume', 'm^3', 'volume_B_m3'; 'chamber_B.mdot_A', 'kg/s', 'mdot_B_kg_s'; ...
        'chamber_B.interface_force', 'N', 'force_B_N'; 'chamber_A.chosen_converter.q', 'm^3/s', 'q_A_m3_s'; ...
        'chamber_A.chosen_converter.f', 'N', 'force_A_N'; 'hard_stop.x', 'm', 'x_m'; 'hard_stop.v', 'm/s', 'v_m_s'; ...
        'hard_stop.f', 'N', 'stop_force_N'; 'p_out', 'm', 'output_m'};
    save_case(folder, sprintf('probe_hydraulic_gas%d', n), [{'x', 'sh_lib', 'Double-Acting Actuator (H-G)', ...
        [{'x0', '0.01'} variants{n}], {'A', 'a', 'B', 'gas', 'H', 'heat', 'C', 'tg', 'R', 'v'}}; resistance('ra', 'pa', 'a'); gas_side()], ...
        {'pa', 'p', pa; 'v', 'v', signs(n) * speed}, time, columns, {'MaxStep', '1e-3'});
end
end

function elements = gas_side()
elements = {'restriction', 'fl_lib', 'Local Restriction (G)', {'restriction_type', 'foundation.enum.restriction_type.fixed', 'restriction_area', '1e-5'}, {'A', 'gas', 'B', 'room'}; ...
    'room', 'fl_lib', 'Reservoir (G)', {}, {'A', 'room'}; 'insulator', 'fl_lib', 'Perfect Insulator', {}, {'A', 'heat'}};
end

function hold_case(folder, name, elements, signals, columns)
count = numel(signals{1, 3});
time = reshape([(0:count - 1); (0:count - 1) + 0.9], [], 1);
for k = 1:size(signals, 1)
    signals{k, 3} = repelem(signals{k, 3}(:), 2);
end
% 체크 밸브가 여는 압력 근처에서 영교차가 되풀이되므로 영교차 검출을 끈다.
save_case(folder, ['probe_' name], elements, signals, time, columns, {'ZeroCrossControl', 'DisableAll'}, 2);
end

function save_case(folder, name, elements, signals, time, columns, options, every)
% every = 2이면 짝수 번째 줄 (유지 구간의 끝)만 쓰고 시각은 쓰지 않는다. 'block:path' 꼴은 x가 아닌 블록의 기록이다.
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
        node = node.(part{1});
    end
    record = [record, node.series.values(columns{k, 2})]; %#ok<AGROW>
    header{end + 1} = columns{k, 3}; %#ok<AGROW>
end
if every == 2
    record = record(2:2:end, 2:end);
    header = header(2:end);
end
file_id = fopen(fullfile(folder, ['simscape_lib_fluid_systems_sh_cylinders_' name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(header, ','));
fprintf(file_id, [strjoin(repmat({'%.15g'}, 1, size(record, 2)), ',') '\n'], record');
fclose(file_id);
fprintf('%s: %d줄, %d열\n', name, size(record, 1), size(record, 2));
end